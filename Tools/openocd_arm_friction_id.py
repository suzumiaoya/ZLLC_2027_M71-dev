#!/usr/bin/env python3
"""Automated 6-DOF robotic arm bidirectional friction & gravity identification via OpenOCD + DAPLink.

Workflow:
  1. Put the arm in SWC=DOWN (POSITION hold, no teach pendant) and SWB=UP (empty).
  2. Run `--inspect` to view live joint angles and check safe sweep ranges.
  3. Run `--joint J1` (or J2..J6) with `--range-deg MIN,MAX` (or automatic safe defaults)
     to perform bidirectional constant-velocity sweeps at multiple speeds, record CSV,
     fit Coulomb + viscous friction (tau_c, b_v), and compare (tau+ + tau-)/2 against RNEA.

Safety:
  - Enforces joint limits with margin AND physical coupled constraint |q2 + q3| <= 65 deg.
  - Aborts immediately if remote SWA switches arm out of POSITION or any motor reports an error.
  - Restores original Planner V_Max on exit or Ctrl+C.
"""

import argparse
import collections
import csv
import math
import os
import re
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np


DEFAULT_ELF = "MDK-ARM/output/ZLLC_2027.axf"
DEFAULT_GDB_FALLBACK = r"D:\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin\arm-none-eabi-gdb.exe"
DEFAULT_OPENOCD_FALLBACK = r"C:\msys64\mingw64\bin\openocd.exe"

COUPLED_Q2_Q3_MAX_DEG = 65.0  # Physical stop is 68 deg; keep 3 deg safety margin

JOINT_META = {
    # Ranges verified collision-free via MuJoCo 3D STL meshes at post-init pose [q1, +30, -30, 0, 0, q6]
    "J1": {"idx": 0, "member": "J1_Yaw_4340",   "speeds": [0.20, 0.50, 0.80], "kp_joint": 48.0, "mode": "centered", "half_span_deg": 30.0},
    "J2": {"idx": 1, "member": "J2_Pitch_8009P","speeds": [0.15, 0.35, 0.60], "kp_joint": 30.0, "mode": "fixed",    "fixed_deg": (15.0, 55.0)},
    "J3": {"idx": 2, "member": "J3_Pitch_4340", "speeds": [0.15, 0.35, 0.60], "kp_joint": 45.0, "mode": "fixed",    "fixed_deg": (-70.0, -30.0)},
    "J4": {"idx": 3, "member": "J4_Roll_2325",  "speeds": [0.25, 0.60, 1.00], "kp_joint": 6.0,  "mode": "fixed",    "fixed_deg": (-35.0, 35.0)},
    "J5": {"idx": 4, "member": "J5_Pitch_2325", "speeds": [0.25, 0.60, 1.00], "kp_joint": 20.0, "mode": "fixed",    "fixed_deg": (-35.0, 35.0)},
    "J6": {"idx": 5, "member": None,            "speeds": [0.25, 0.60, 1.00], "kp_joint": 6.0,  "mode": "fixed",    "fixed_deg": (-45.0, 45.0)},
}


def find_tool(preferred: str, fallback: str) -> str:
    found = shutil.which(preferred)
    if found:
        return found
    if Path(fallback).is_file():
        return fallback
    raise FileNotFoundError(f"Could not find `{preferred}` on PATH or at `{fallback}`")


def resolve_symbols(elf_path: Path, exprs: dict, gdb_bin: str) -> dict:
    if not elf_path.is_file():
        raise FileNotFoundError(f"ELF/AXF not found: {elf_path}")
    keys = list(exprs.keys())
    cmd = [gdb_bin, "-batch", "-ex", f"file {elf_path.as_posix()}"]
    for k in keys:
        cmd.extend(["-ex", f"p/x &{exprs[k]}"])
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    addrs = {}
    for line in res.stdout.splitlines():
        m = re.match(r"^\$(\d+)\s*=\s*(0x[0-9a-fA-F]+)", line.strip())
        if m:
            idx = int(m.group(1)) - 1
            if 0 <= idx < len(keys):
                addrs[keys[idx]] = int(m.group(2), 16)
    missing = [k for k in keys if k not in addrs]
    if missing:
        raise RuntimeError(f"Failed to resolve symbols {missing}:\n{res.stdout}\n{res.stderr}")
    return addrs


def _drain_stream(stream, log_buf: collections.deque, tag: str):
    try:
        for line in iter(stream.readline, ""):
            stripped = line.rstrip()
            if stripped:
                log_buf.append(f"[{tag}] {stripped}")
    except Exception:
        pass
    finally:
        try:
            stream.close()
        except Exception:
            pass


def pick_free_port(host: str, preferred: int) -> int:
    for test_host in ("", host):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                s.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            s.bind((test_host, preferred))
        except OSError:
            s.close()
            break
        s.close()
    else:
        return preferred
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        s.bind(("", 0))
        return s.getsockname()[1]
    finally:
        s.close()


class OpenOCDTclClient:
    END_CHAR = b"\x1a"

    def __init__(self, host: str = "127.0.0.1", port: int = 6666, timeout: float = 1.5):
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock = None

    def connect(self):
        self.sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        self.sock.settimeout(self.timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            finally:
                self.sock = None

    def _command(self, cmd: str) -> str:
        self.sock.sendall(cmd.encode("utf-8") + self.END_CHAR)
        chunks = []
        while True:
            data = self.sock.recv(8192)
            if not data:
                raise ConnectionError("OpenOCD TCL connection closed")
            end_idx = data.find(self.END_CHAR)
            if end_idx != -1:
                chunks.append(data[:end_idx])
                break
            chunks.append(data)
        return b"".join(chunks).decode("utf-8", errors="replace").strip()

    def read_words(self, addr: int, count: int) -> bytes:
        resp = self._command(f"read_memory 0x{addr:08x} 32 {count}")
        tokens = re.findall(r"(?:0x)?([0-9a-fA-F]+)", resp)
        if len(tokens) != count:
            raise ValueError(f"Expected {count} words, got {len(tokens)}: {resp[:200]!r}")
        return b"".join(struct.pack("<I", int(tok, 16)) for tok in tokens)

    def write_float(self, addr: int, val: float):
        word = struct.unpack("<I", struct.pack("<f", float(val)))[0]
        self._command(f"write_memory 0x{addr:08x} 32 {{0x{word:08x}}}")


def launch_openocd(probe: str, target: str, speed: int, host: str, port: int, openocd_bin: str, dap_backend: str = "hid"):
    bin_path = Path(find_tool(openocd_bin, DEFAULT_OPENOCD_FALLBACK)).resolve()
    env = os.environ.copy()
    env["PATH"] = str(bin_path.parent) + os.pathsep + env.get("PATH", "")
    cmd = [str(bin_path)]
    scripts_dir = bin_path.parent.parent / "share" / "openocd" / "scripts"
    if scripts_dir.is_dir():
        cmd.extend(["-s", str(scripts_dir)])
    cmd.extend(["-f", f"interface/{probe}.cfg"])
    if probe == "cmsis-dap" and dap_backend and dap_backend != "auto":
        cmd.extend(["-c", f"cmsis_dap_backend {dap_backend}"])
    if probe in ("cmsis-dap", "jlink"):
        cmd.extend(["-c", "transport select swd"])
    cmd.extend([
        "-f", f"target/{target}.cfg",
        "-c", f"adapter speed {speed}",
        "-c", "gdb_port disabled",
        "-c", "telnet_port disabled",
        "-c", f"tcl_port {port}",
        "-c", "init",
    ])
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1, env=env)
    log_buf = collections.deque(maxlen=40)
    threading.Thread(target=_drain_stream, args=(proc.stdout, log_buf, "ocd-out"), daemon=True).start()
    threading.Thread(target=_drain_stream, args=(proc.stderr, log_buf, "ocd-err"), daemon=True).start()

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            time.sleep(0.05)
            raise RuntimeError(f"OpenOCD exited early (code={proc.returncode}).\n" + "\n".join(log_buf))
        try:
            with socket.create_connection((host, port), timeout=0.2):
                return proc, log_buf
        except OSError:
            time.sleep(0.1)

    proc.terminate()
    raise RuntimeError("Timed out waiting for OpenOCD TCL port.\n" + "\n".join(log_buf))


def build_symbol_map(joint_name: str | None) -> dict:
    exprs = {
        "arm_ctrl": "chariot.Test_Arm.RoboticArm_Control_Type",
        "arm_init": "chariot.Test_Arm.RoboticArm_Initialized",
        "tcp_payload": "chariot.Test_Arm.TCP_Payload_Enabled",
        "now_q0": "chariot.Test_Arm.Now_Joint_Radian[0]",
        "now_q5": "chariot.Test_Arm.Now_Joint_Radian[5]",
        "now_qd0": "chariot.Test_Arm.Now_Joint_Omega[0]",
        "now_qd5": "chariot.Test_Arm.Now_Joint_Omega[5]",
        "tgt_q0": "chariot.Test_Arm.Target_Joint_Radian[0]",
        "tgt_q4": "chariot.Test_Arm.Target_Joint_Radian[4]",
        "dyn_t0": "chariot.Test_Arm.Dynamics_Torque[0]",
        "dyn_t4": "chariot.Test_Arm.Dynamics_Torque[4]",
    }
    if joint_name is None:
        return exprs

    meta = JOINT_META[joint_name]
    if meta["member"] is not None:
        m = f"chariot.Test_Arm.{meta['member']}"
        exprs.update({
            "j_q_ref": f"{m}.Planner.Q_Ref",
            "j_qd_ref": f"{m}.Planner.Vel_Slope.Value",
            "j_qdd_ref": f"{m}.Planner.Vel_Slope.Rate",
            "j_v_max": f"{m}.Planner.Vel_Slope.Val_Max",
            "j_tau_m": f"{m}.Data.Now_Torque",
            "j_err": f"{m}.Data.ErrorCode",
            "j_scale": f"{m}.Motor_To_Joint_Scale",
            "j_qmin": f"{m}.Joint_Min_Radian",
            "j_qmax": f"{m}.Joint_Max_Radian",
        })
    else:
        g = "chariot.Test_Arm.Gripper"
        exprs.update({
            "j_tgt": f"{g}.Target_Roll_Radian",
            "j_v_max": f"{g}.Target_Roll_Omega_Radian",
            "j_q_total": f"{g}.Now_Roll_Total_Radian",
            "j_q_ref": f"{g}.Roll_Planner.Q_Ref",
            "j_qd_ref": f"{g}.Roll_Planner.Vel_Slope.Value",
            "j_qdd_ref": f"{g}.Roll_Planner.Vel_Slope.Rate",
            "j_tau_m": f"{g}.DM_Motor_Rotary.Data.Now_Torque",
            "j_err": f"{g}.DM_Motor_Rotary.Data.ErrorCode",
            "j_decouple": f"{g}.Roll_MIT.Now_Clamp_Decouple_Torque",
            "j_gear": f"{g}.Mechanics_Const.Gear_Ratio_DM2ROLL",
            "j_dir": f"{g}.Mechanics_Const.Direction_DM2ROLL",
            "j_clamp_stat": f"{g}.Clamp_FSM.Now_Status_Serial",
        })
    return exprs


class ArmReader:
    """Reads all needed arm/joint variables in at most 2 compact OpenOCD bursts."""

    def __init__(self, client: OpenOCDTclClient, addrs: dict):
        self.client = client
        self.addrs = addrs
        # Split addresses into contiguous clusters with gap <= 256 bytes
        sorted_items = sorted(addrs.items(), key=lambda kv: kv[1])
        self.clusters = []
        cur_start = sorted_items[0][1] & ~0x3
        cur_end = sorted_items[0][1] + 4
        cur_keys = [sorted_items[0][0]]
        for k, a in sorted_items[1:]:
            if a - cur_end <= 256:
                cur_end = max(cur_end, a + 4)
                cur_keys.append(k)
            else:
                self.clusters.append((cur_start, ((cur_end - cur_start + 3) // 4), cur_keys))
                cur_start = a & ~0x3
                cur_end = a + 4
                cur_keys = [k]
        self.clusters.append((cur_start, ((cur_end - cur_start + 3) // 4), cur_keys))

    def read_snapshot(self) -> dict:
        raw_map = {}
        for base, wcnt, keys in self.clusters:
            buf = self.client.read_words(base, wcnt)
            for k in keys:
                raw_map[k] = (buf, self.addrs[k] - base)

        def u8(k):
            b, o = raw_map[k]
            return b[o]

        def f32(k, idx=0):
            b, o = raw_map[k]
            return struct.unpack_from("<f", b, o + 4 * idx)[0]

        snap = {
            "arm_ctrl": u8("arm_ctrl"),
            "arm_init": u8("arm_init"),
            "tcp_payload": u8("tcp_payload"),
            "now_q": [f32("now_q0", i) for i in range(6)],
            "now_qd": [f32("now_qd0", i) for i in range(6)],
            "tgt_q": [f32("tgt_q0", i) for i in range(5)],
            "dyn_t": [f32("dyn_t0", i) for i in range(5)],
        }
        if "j_q_ref" in self.addrs:
            snap["j_q_ref"] = f32("j_q_ref")
            snap["j_qd_ref"] = f32("j_qd_ref")
            snap["j_qdd_ref"] = f32("j_qdd_ref")
            snap["j_v_max"] = f32("j_v_max")
            snap["j_tau_m"] = f32("j_tau_m")
            snap["j_err"] = u8("j_err")
        if "j_scale" in self.addrs:
            snap["j_scale"] = f32("j_scale")
            snap["j_qmin"] = f32("j_qmin")
            snap["j_qmax"] = f32("j_qmax")
        if "j_gear" in self.addrs:
            snap["j_tgt"] = f32("j_tgt")
            snap["j_q_total"] = f32("j_q_total")
            snap["j_decouple"] = f32("j_decouple")
            snap["j_scale"] = f32("j_dir") * f32("j_gear")
            snap["j_clamp_stat"] = u8("j_clamp_stat")
        return snap


def compute_safe_range_deg(joint_name: str, snap: dict, user_range_deg: tuple | None):
    q_deg = [math.degrees(x) for x in snap["now_q"]]
    idx = JOINT_META[joint_name]["idx"]

    if joint_name == "J6":
        # Stay safely inside (-120, +120) deg in Gripper.Target_Roll_Radian to avoid +/-180 deg wrap
        lo_lim, hi_lim = -120.0, 120.0
        cur_deg = math.degrees(snap["j_tgt"])
    else:
        lo_lim = math.degrees(snap["j_qmin"]) + 4.0
        hi_lim = math.degrees(snap["j_qmax"]) - 4.0
        cur_deg = q_deg[idx]

    # Enforce coupled physical constraint |q2 + q3| <= COUPLED_Q2_Q3_MAX_DEG
    if joint_name == "J2":
        q3d = q_deg[2]
        lo_lim = max(lo_lim, -COUPLED_Q2_Q3_MAX_DEG - q3d)
        hi_lim = min(hi_lim, COUPLED_Q2_Q3_MAX_DEG - q3d)
    elif joint_name == "J3":
        q2d = q_deg[1]
        lo_lim = max(lo_lim, -COUPLED_Q2_Q3_MAX_DEG - q2d)
        hi_lim = min(hi_lim, COUPLED_Q2_Q3_MAX_DEG - q2d)

    meta = JOINT_META[joint_name]
    if user_range_deg is not None:
        qa, qb = sorted(user_range_deg)
    elif meta["mode"] == "fixed":
        qa, qb = meta["fixed_deg"]
    else:
        half = meta["half_span_deg"]
        qa = max(lo_lim, cur_deg - half)
        qb = min(hi_lim, cur_deg + half)

    if qa < lo_lim - 1e-3 or qb > hi_lim + 1e-3:
        raise ValueError(
            f"Requested range [{qa:.1f}, {qb:.1f}] deg for {joint_name} exceeds safe bounds "
            f"[{lo_lim:.1f}, {hi_lim:.1f}] deg (current q2={q_deg[1]:.1f}, q3={q_deg[2]:.1f}, |q2+q3|<={COUPLED_Q2_Q3_MAX_DEG})."
        )
    if qb - qa < 15.0:
        raise ValueError(
            f"Safe stroke [{qa:.1f}, {qb:.1f}] deg for {joint_name} is too small (<15 deg). Reposition arm first!"
        )
    return qa, qb, (lo_lim, hi_lim)


def analyze_csv(csv_path: Path, joint_name: str, save_plot: bool = True):
    rows = []
    with csv_path.open("r", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "t_s": float(r["t_s"]),
                "pass_id": int(r["pass_id"]),
                "dir": int(r["dir"]),
                "v_set": float(r["v_set"]),
                "q": float(r["q_rad"]),
                "qd": float(r["qd_rad_s"]),
                "q_ref": float(r["q_ref_rad"]),
                "qd_ref": float(r["qd_ref_rad_s"]),
                "qdd_ref": float(r["qdd_ref_rad_s2"]),
                "tau_fb": float(r["tau_joint_fb_nm"]),
                "tau_rnea": float(r["tau_rnea_nm"]),
            })

    print(f"\n================ IDENTIFICATION REPORT: {joint_name} ({len(rows)} samples) ================")
    if not rows:
        print("[WARN] Empty CSV.")
        return

    speeds = sorted({r["v_set"] for r in rows if r["dir"] != 0})
    v_fit = []
    tf_fit = []
    slowest_grav = None

    for v in speeds:
        pos = [
            r for r in rows
            if abs(r["v_set"] - v) < 1e-4 and r["dir"] == +1
            and abs(r["qdd_ref"]) < 0.08
            and r["qd_ref"] > 0.85 * v
            and abs(r["qd"] - v) < max(0.08, 0.25 * v)
        ]
        neg = [
            r for r in rows
            if abs(r["v_set"] - v) < 1e-4 and r["dir"] == -1
            and abs(r["qdd_ref"]) < 0.08
            and r["qd_ref"] < -0.85 * v
            and abs(r["qd"] + v) < max(0.08, 0.25 * v)
        ]
        if len(pos) < 8 or len(neg) < 8:
            print(f"  [v={v:.2f} rad/s] Insufficient steady-velocity samples (pos={len(pos)}, neg={len(neg)})")
            continue

        qp = np.array([r["q"] for r in pos])
        tp = np.array([r["tau_fb"] for r in pos])
        rp = np.array([r["tau_rnea"] for r in pos])
        qn = np.array([r["q"] for r in neg])
        tn = np.array([r["tau_fb"] for r in neg])
        rn = np.array([r["tau_rnea"] for r in neg])

        # Sort by q and trim outer 10% of overlapping stroke
        ip = np.argsort(qp); qp, tp, rp = qp[ip], tp[ip], rp[ip]
        in_ = np.argsort(qn); qn, tn, rn = qn[in_], tn[in_], rn[in_]

        q_lo = max(qp[0], qn[0])
        q_hi = min(qp[-1], qn[-1])
        margin = 0.10 * (q_hi - q_lo)
        q_lo += margin
        q_hi -= margin
        if q_hi <= q_lo + 0.05:
            print(f"  [v={v:.2f} rad/s] Overlapping constant-velocity stroke too short ({math.degrees(q_hi-q_lo):.1f} deg)")
            continue

        q_grid = np.linspace(q_lo, q_hi, 120)
        tp_g = np.interp(q_grid, qp, tp)
        tn_g = np.interp(q_grid, qn, tn)
        rnea_g = 0.5 * (np.interp(q_grid, qp, rp) + np.interp(q_grid, qn, rn))

        tau_fric = 0.5 * (tp_g - tn_g)
        tau_grav = 0.5 * (tp_g + tn_g)
        tf_med = float(np.median(tau_fric))
        tf_std = float(np.std(tau_fric))
        g_err = tau_grav - rnea_g

        print(
            f"  [v={v:4.2f} rad/s] n(+/-)={len(pos):3d}/{len(neg):3d} | stroke=[{math.degrees(q_lo):+5.1f},{math.degrees(q_hi):+5.1f}]deg | "
            f"tau_fric={tf_med:+.4f} +/- {tf_std:.4f} Nm | (tau++tau-)/2 - RNEA: mean={np.mean(g_err):+.4f}, max={np.max(np.abs(g_err)):.4f} Nm"
        )
        v_fit.append(v)
        tf_fit.append(tf_med)
        if slowest_grav is None:
            slowest_grav = (v, q_grid, tau_grav, rnea_g, tau_fric)

    if len(v_fit) >= 2:
        va = np.array(v_fit)
        ta = np.array(tf_fit)
        A = np.vstack([np.ones_like(va), va]).T
        tau_c, b_v = np.linalg.lstsq(A, ta, rcond=None)[0]
        pred = tau_c + b_v * va
        ss_res = float(np.sum((ta - pred) ** 2))
        ss_tot = float(np.sum((ta - np.mean(ta)) ** 2))
        r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-9 else 1.0
        kp_j = JOINT_META[joint_name]["kp_joint"]
        print("\n--- Friction Fit: tau_fric(v) = tau_c + b_v * |v| ---")
        print(f"  tau_c = {tau_c:.4f} Nm  (equiv PD deadband @ Kp={kp_j:.1f}: +/-{math.degrees(abs(tau_c)/kp_j):.2f} deg)")
        print(f"  b_v   = {b_v:.4f} Nm*s/rad   (R^2 = {r2:.4f})")
        print(f"  Recommended safe 75% FF: k_c = {0.75*max(0.0, tau_c):.4f} Nm,  b_v = {max(0.0, b_v):.4f} Nm*s/rad")
    elif len(v_fit) == 1:
        print(f"\n--- Single-speed Friction Estimate: tau_fric({v_fit[0]:.2f}) = {tf_fit[0]:.4f} Nm ---")

    if slowest_grav is not None:
        v0, q_grid, tau_grav, rnea_g, _ = slowest_grav
        kp_j = JOINT_META[joint_name]["kp_joint"]
        diff = tau_grav - rnea_g
        rms_err = float(np.sqrt(np.mean(diff ** 2)))
        max_err = float(np.max(np.abs(diff)))
        print(f"\n--- Gravity / Static-Bias Health Check (at slowest v={v0:.2f} rad/s) ---")
        print(f"  RNEA range: [{np.min(rnea_g):+.3f}, {np.max(rnea_g):+.3f}] Nm")
        print(f"  Meas range: [{np.min(tau_grav):+.3f}, {np.max(tau_grav):+.3f}] Nm")
        print(f"  Residual (Meas - RNEA): mean={np.mean(diff):+.4f} Nm, RMS={rms_err:.4f} Nm, max={max_err:.4f} Nm "
              f"(equiv {math.degrees(max_err/kp_j):.2f} deg @ Kp={kp_j:.1f})")
        if np.max(np.abs(rnea_g)) > 0.5:
            # Fit tau_grav = alpha * rnea_g + beta
            A = np.vstack([rnea_g, np.ones_like(rnea_g)]).T
            alpha, beta = np.linalg.lstsq(A, tau_grav, rcond=None)[0]
            alpha_only = float(np.dot(rnea_g, tau_grav) / np.dot(rnea_g, rnea_g))
            resid_a = tau_grav - alpha_only * rnea_g
            print(f"  Pure scale fit:  Gravity_Comp_Gain ~= {alpha_only:.4f}  (RMS drops {rms_err:.4f} -> {np.sqrt(np.mean(resid_a**2)):.4f} Nm)")
            print(f"  Scale+bias fit:  alpha = {alpha:.4f}, beta = {beta:+.4f} Nm")

        if save_plot:
            try:
                import matplotlib
                matplotlib.use("Agg")
                import matplotlib.pyplot as plt

                fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
                q_deg = np.rad2deg(q_grid)
                axes[0].plot(q_deg, rnea_g, label="RNEA Model", lw=2)
                axes[0].plot(q_deg, tau_grav, "--", label="Measured (tau+ + tau-)/2", lw=2)
                axes[0].set_title(f"{joint_name} Gravity Check (v={v0:.2f} rad/s)")
                axes[0].set_xlabel("Joint Angle (deg)")
                axes[0].set_ylabel("Joint Torque (Nm)")
                axes[0].grid(True, alpha=0.3)
                axes[0].legend()

                if v_fit:
                    axes[1].plot(v_fit, tf_fit, "o", label="Measured (tau+ - tau-)/2", ms=7)
                    if len(v_fit) >= 2:
                        vx = np.linspace(0, max(v_fit) * 1.1, 50)
                        axes[1].plot(vx, tau_c + b_v * vx, "-", label=f"Fit: {tau_c:.3f} + {b_v:.3f}|v|")
                    axes[1].set_title(f"{joint_name} Friction Curve")
                    axes[1].set_xlabel("|Velocity| (rad/s)")
                    axes[1].set_ylabel("Friction Torque (Nm)")
                    axes[1].grid(True, alpha=0.3)
                    axes[1].legend()

                png_path = csv_path.with_suffix(".png")
                fig.tight_layout()
                fig.savefig(png_path, dpi=140)
                plt.close(fig)
                print(f"  [PLOT] Saved diagnostic plot to {png_path}")
            except Exception as e:
                print(f"  [PLOT] Skipped plotting ({e})")


def run_inspect(args):
    gdb_bin = find_tool(args.gdb_bin, DEFAULT_GDB_FALLBACK)
    addrs = resolve_symbols(Path(args.elf), build_symbol_map(None), gdb_bin)
    port = pick_free_port(args.host, args.port)
    proc = client = None
    try:
        proc, _ = launch_openocd(args.probe, args.target, args.speed, args.host, port, args.openocd_bin, args.dap_backend)
        client = OpenOCDTclClient(args.host, port)
        client.connect()
        reader = ArmReader(client, addrs)
        snap = reader.read_snapshot()
        ctrl_names = {0: "DISABLE", 1: "FREEDRIVE", 2: "POSITION"}
        q_deg = [math.degrees(x) for x in snap["now_q"]]
        t_deg = [math.degrees(x) for x in snap["tgt_q"]]
        print(f"Arm Mode: {ctrl_names.get(snap['arm_ctrl'], snap['arm_ctrl'])} | Initialized: {snap['arm_init']} | TCP_Payload: {snap['tcp_payload']}")
        print(f"Coupled angle q2 + q3 = {q_deg[1] + q_deg[2]:+.2f} deg (limit +/-{COUPLED_Q2_Q3_MAX_DEG:.0f} deg)")
        for i in range(6):
            tgt_s = f"{t_deg[i]:+7.2f} deg (err={t_deg[i]-q_deg[i]:+6.2f})" if i < 5 else "   (Gripper)"
            dyn_s = f"{snap['dyn_t'][i]:+6.3f} Nm" if i < 5 else "   N/A"
            print(f"  J{i+1}: now={q_deg[i]:+7.2f} deg | tgt={tgt_s} | RNEA={dyn_s}")
    finally:
        if client:
            client.close()
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=2.0)


def run_sweep(args):
    joint_name = args.joint.upper()
    meta = JOINT_META[joint_name]
    idx = meta["idx"]

    gdb_bin = find_tool(args.gdb_bin, DEFAULT_GDB_FALLBACK)
    addrs = resolve_symbols(Path(args.elf), build_symbol_map(joint_name), gdb_bin)

    user_range = None
    if args.range_deg:
        parts = [float(x.strip()) for x in args.range_deg.split(",")]
        if len(parts) != 2:
            raise ValueError("--range-deg must be 'MIN,MAX'")
        user_range = (parts[0], parts[1])

    speeds = [float(x.strip()) for x in args.speeds.split(",")] if args.speeds else meta["speeds"]
    out_path = Path(args.out) if args.out else Path(f"friction_id_{joint_name}.csv")
    out_path.parent.mkdir(parents=True, exist_ok=True)

    port = pick_free_port(args.host, args.port)
    proc = client = None
    orig_vmax = None
    stop_flag = False

    def handle_sig(_s, _f):
        nonlocal stop_flag
        stop_flag = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        proc, _ = launch_openocd(args.probe, args.target, args.speed, args.host, port, args.openocd_bin, args.dap_backend)
        client = OpenOCDTclClient(args.host, port)
        client.connect()
        reader = ArmReader(client, addrs)

        snap = reader.read_snapshot()
        if snap["arm_ctrl"] != 2:
            raise RuntimeError(f"Arm must be in POSITION mode (SWC=DOWN), currently arm_ctrl={snap['arm_ctrl']}.")
        if snap["arm_init"] != 1:
            raise RuntimeError("Arm calibration not finished (RoboticArm_Initialized != 1).")
        if snap["tcp_payload"] != 0 and not args.allow_loaded:
            raise RuntimeError("TCP_Payload_Enabled is ON (SWB=DOWN). Flip SWB=UP for empty-arm ID (or pass --allow-loaded).")
        if snap["j_err"] != 1:
            raise RuntimeError(f"{joint_name} motor ErrorCode={snap['j_err']} (expected 1=ERROR_Enabled).")

        qa_deg, qb_deg, bounds = compute_safe_range_deg(joint_name, snap, user_range)
        qa_rad, qb_rad = math.radians(qa_deg), math.radians(qb_deg)
        orig_vmax = snap["j_v_max"]
        orig_tgt_rad = snap["j_tgt"] if joint_name == "J6" else snap["tgt_q"][idx]
        scale = snap["j_scale"]

        print(f"[PLAN] {joint_name}: safe_bounds=[{bounds[0]:.1f}, {bounds[1]:.1f}] deg, "
              f"sweep=[{qa_deg:.1f}, {qb_deg:.1f}] deg (stroke={qb_deg-qa_deg:.1f} deg), "
              f"speeds={speeds} rad/s, orig_vmax={orig_vmax:.2f}, scale={scale:+.4f}", flush=True)

        if args.dry_run:
            print("[DRY-RUN] Exiting before writing to MCU.")
            return

        tgt_addr = addrs["j_tgt"] if joint_name == "J6" else addrs["tgt_q0"] + 4 * idx
        vmax_addr = addrs["j_v_max"]

        def check_safety(s):
            if stop_flag:
                raise KeyboardInterrupt("User aborted")
            if s["arm_ctrl"] != 2:
                raise RuntimeError(f"Aborted: arm left POSITION mode (arm_ctrl={s['arm_ctrl']}).")
            if s["j_err"] != 1:
                raise RuntimeError(f"Aborted: {joint_name} ErrorCode={s['j_err']}.")
            q2d, q3d = math.degrees(s["now_q"][1]), math.degrees(s["now_q"][2])
            if abs(q2d + q3d) > 68.0:
                raise RuntimeError(f"Aborted: |q2+q3|={abs(q2d+q3d):.1f} deg exceeded 68 deg limit!")

        def get_joint_q_and_tau(s):
            q_now = s["j_q_total"] if joint_name == "J6" else s["now_q"][idx]
            qd_now = s["now_qd"][idx]
            if joint_name == "J6":
                # Net roll torque excluding M2006 static decouple FF
                tau_fb = (s["j_tau_m"] / scale) + s["j_decouple"]
                tau_rnea = 0.0
            else:
                tau_fb = s["j_tau_m"] / scale
                tau_rnea = s["dyn_t"][idx]
            return q_now, qd_now, tau_fb, tau_rnea

        dt = 1.0 / max(args.rate, 10.0)
        t0 = time.monotonic()

        with out_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t_s", "pass_id", "dir", "v_set",
                "q_rad", "qd_rad_s", "q_ref_rad", "qd_ref_rad_s", "qdd_ref_rad_s2",
                "tau_joint_fb_nm", "tau_rnea_nm",
            ])

            def move_and_record(target_rad: float, v_set: float, pass_id: int, direction: int, record: bool):
                client.write_float(vmax_addr, v_set)
                client.write_float(tgt_addr, target_rad)
                expected_time = abs(qb_rad - qa_rad) / max(v_set, 0.05) + 4.5
                t_start = time.monotonic()
                settled_since = None
                while True:
                    t_loop = time.monotonic()
                    s = reader.read_snapshot()
                    check_safety(s)
                    q_now, qd_now, tau_fb, tau_rnea = get_joint_q_and_tau(s)
                    if record:
                        writer.writerow([
                            f"{t_loop - t0:.4f}", pass_id, direction, f"{v_set:.4f}",
                            f"{q_now:.6f}", f"{qd_now:.6f}",
                            f"{s['j_q_ref']:.6f}", f"{s['j_qd_ref']:.6f}", f"{s['j_qdd_ref']:.6f}",
                            f"{tau_fb:.6f}", f"{tau_rnea:.6f}",
                        ])
                    # Consider arrived when planner reference reaches target and velocity settles
                    q_ref_err = s["j_q_ref"] - target_rad
                    if joint_name == "J6":
                        q_ref_err = (q_ref_err + math.pi) % (2.0 * math.pi) - math.pi
                    if abs(q_ref_err) < math.radians(0.25) and abs(s["j_qd_ref"]) < 0.01:
                        if settled_since is None:
                            settled_since = t_loop
                        elif t_loop - settled_since >= 0.4:
                            break
                    else:
                        settled_since = None
                    if t_loop - t_start > expected_time + 4.0:
                        print(f"  [WARN] Move timeout at pass={pass_id}, proceeding.", flush=True)
                        break
                    slp = (t_loop + dt) - time.monotonic()
                    if slp > 0:
                        time.sleep(slp)

            print(f"[STEP] Moving {joint_name} to start {qa_deg:.1f} deg at 0.5 rad/s...", flush=True)
            move_and_record(qa_rad, 0.5, 0, 0, record=False)

            pass_id = 1
            for v in speeds:
                print(f"[STEP] Sweeping {joint_name} at v={v:.2f} rad/s: {qa_deg:.1f} -> {qb_deg:.1f} deg (+) ...", flush=True)
                move_and_record(qb_rad, v, pass_id, +1, record=True)
                pass_id += 1
                print(f"[STEP] Sweeping {joint_name} at v={v:.2f} rad/s: {qb_deg:.1f} -> {qa_deg:.1f} deg (-) ...", flush=True)
                move_and_record(qa_rad, v, pass_id, -1, record=True)
                pass_id += 1

            print(f"[STEP] Returning {joint_name} to initial angle {math.degrees(orig_tgt_rad):.1f} deg at 0.5 rad/s...", flush=True)
            move_and_record(orig_tgt_rad, 0.5, 0, 0, record=False)

        print(f"[DONE] Saved sweep data to {out_path}", flush=True)
    finally:
        if client is not None:
            if orig_vmax is not None:
                try:
                    client.write_float(addrs["j_v_max"], orig_vmax)
                except Exception:
                    pass
            client.close()
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    analyze_csv(out_path, joint_name, save_plot=not args.no_plot)


def main() -> int:
    p = argparse.ArgumentParser(description="Automated OpenOCD 6-DOF friction & gravity ID")
    p.add_argument("--elf", default=DEFAULT_ELF)
    p.add_argument("--probe", default="cmsis-dap", choices=["cmsis-dap", "stlink", "jlink"])
    p.add_argument("--dap-backend", default="hid", choices=["hid", "usb_bulk", "auto"])
    p.add_argument("--target", default="stm32h7x")
    p.add_argument("--speed", type=int, default=2000)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=6666)
    p.add_argument("--openocd-bin", default="openocd")
    p.add_argument("--gdb-bin", default="arm-none-eabi-gdb")

    p.add_argument("--inspect", action="store_true", help="Read-only inspection of current arm pose and mode")
    p.add_argument("--joint", choices=list(JOINT_META.keys()), help="Joint to sweep (J1..J6)")
    p.add_argument("--range-deg", default=None, help="Explicit sweep range MIN,MAX in degrees (e.g. -30,30)")
    p.add_argument("--speeds", default=None, help="Comma-separated speeds in rad/s (e.g. 0.2,0.5,1.0)")
    p.add_argument("--rate", type=float, default=80.0, help="Sampling rate Hz (default: 80)")
    p.add_argument("--out", default=None, help="Output CSV path")
    p.add_argument("--dry-run", action="store_true", help="Validate pose/range/safety without moving arm")
    p.add_argument("--allow-loaded", action="store_true", help="Allow sweep when TCP_Payload_Enabled=1")
    p.add_argument("--analyze", default=None, help="Offline analyze an existing CSV (requires --joint)")
    p.add_argument("--no-plot", action="store_true", help="Disable PNG plot generation")
    args = p.parse_args()

    if args.analyze:
        if not args.joint:
            raise ValueError("--analyze requires --joint J1..J6")
        analyze_csv(Path(args.analyze), args.joint.upper(), save_plot=not args.no_plot)
        return 0
    if args.inspect:
        run_inspect(args)
        return 0
    if args.joint:
        run_sweep(args)
        return 0
    p.print_help()
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
