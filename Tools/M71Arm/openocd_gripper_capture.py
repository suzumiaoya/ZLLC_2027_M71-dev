#!/usr/bin/env python3
"""Read-only OpenOCD gripper telemetry capture & M2006 decoupling analyzer.

Connects to STM32H723 over DAPLink (cmsis-dap) via OpenOCD TCL RPC without
halting the MCU, reads live J6 gripper & arm states at ~50-100 Hz, writes a CSV,
and prints a quantitative summary diagnosing M2006 decoupling torque matching.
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


DEFAULT_ELF = "MDK-ARM/output/ZLLC_2027.axf"
DEFAULT_GDB_FALLBACK = r"D:\STM32CubeCLT_1.22.0\GNU-tools-for-STM32\bin\arm-none-eabi-gdb.exe"
DEFAULT_OPENOCD_FALLBACK = r"C:\msys64\mingw64\bin\openocd.exe"

# (csv_column_name, gdb_expression, struct_fmt)
FIELDS = [
    ("arm_ctrl_type", "chariot.Test_Arm.RoboticArm_Control_Type", "B"),
    ("gripper_ctrl_type", "chariot.Test_Arm.Gripper.Gripper_Control_Type", "B"),
    ("clamp_status", "chariot.Test_Arm.Gripper.Clamp_FSM.Now_Status_Serial", "B"),
    ("clamp_cmd", "chariot.Test_Arm.Gripper.Gripper_Clamp_Command", "B"),
    ("now_roll_rad", "chariot.Test_Arm.Gripper.Gripper_Data.Now_Roll_Radian", "f"),
    ("now_roll_omega", "chariot.Test_Arm.Gripper.Gripper_Data.Now_Roll_Omega_Radian", "f"),
    ("now_clamp_rad", "chariot.Test_Arm.Gripper.Gripper_Data.Now_Clamp_Radian", "f"),
    ("now_clamp_omega", "chariot.Test_Arm.Gripper.Gripper_Data.Now_Clamp_Omega_Radian", "f"),
    ("target_roll_rad", "chariot.Test_Arm.Gripper.Target_Roll_Radian", "f"),
    ("now_roll_total_rad", "chariot.Test_Arm.Gripper.Now_Roll_Total_Radian", "f"),
    ("planner_q_ref", "chariot.Test_Arm.Gripper.Roll_Planner.Q_Ref", "f"),
    ("roll_kp", "chariot.Test_Arm.Gripper.Roll_MIT.Roll_Kp", "f"),
    ("decouple_gain", "chariot.Test_Arm.Gripper.Roll_MIT.Clamp_Decouple_Gain", "f"),
    ("now_roll_ctrl_torque", "chariot.Test_Arm.Gripper.Roll_MIT.Now_Roll_Ctrl_Torque", "f"),
    ("now_clamp_decouple_torque", "chariot.Test_Arm.Gripper.Roll_MIT.Now_Clamp_Decouple_Torque", "f"),
    ("now_dm_cmd_torque", "chariot.Test_Arm.Gripper.Roll_MIT.Now_DM_Cmd_Torque", "f"),
    ("dm_now_angle", "chariot.Test_Arm.Gripper.DM_Motor_Rotary.Data.Now_Angle", "f"),
    ("dm_now_omega", "chariot.Test_Arm.Gripper.DM_Motor_Rotary.Data.Now_Omega", "f"),
    ("dm_now_torque", "chariot.Test_Arm.Gripper.DM_Motor_Rotary.Data.Now_Torque", "f"),
    ("dm_target_torque", "chariot.Test_Arm.Gripper.DM_Motor_Rotary.Target_Torque", "f"),
    ("dm_mit_kd", "chariot.Test_Arm.Gripper.DM_Motor_Rotary.MIT_K_D", "f"),
    ("m2006_now_current", "chariot.Test_Arm.Gripper.DJI_Motor_Clamp.Data.Now_Torque", "f"),
    ("m2006_out_current", "chariot.Test_Arm.Gripper.DJI_Motor_Clamp.Out", "f"),
    ("open_decouple_lpf", "chariot.Test_Arm.Gripper.Open_Decouple_Current_LPF", "f"),
    ("gear_ratio_dm2roll", "chariot.Test_Arm.Gripper.Mechanics_Const.Gear_Ratio_DM2ROLL", "f"),
    ("dir_dm2roll", "chariot.Test_Arm.Gripper.Mechanics_Const.Direction_DM2ROLL", "f"),
    ("dir_dji2clamp", "chariot.Test_Arm.Gripper.Mechanics_Const.Direction_DJI2CLAMP", "f"),
]

GRIPPER_CTRL_NAMES = {0: "DISABLE", 1: "ENABLE", 2: "FREEDRIVE", 3: "ERROR"}
CLAMP_STATUS_NAMES = {0: "DISABLED", 1: "CLAMP", 2: "OPENING", 3: "OPENED"}


def find_tool(preferred: str, fallback: str) -> str:
    found = shutil.which(preferred)
    if found:
        return found
    if Path(fallback).is_file():
        return fallback
    raise FileNotFoundError(f"Could not find `{preferred}` on PATH or at `{fallback}`")


def resolve_all_symbols(elf_path: Path, gdb_bin: str) -> dict:
    if not elf_path.is_file():
        raise FileNotFoundError(f"ELF/AXF not found: {elf_path}")
    cmd = [gdb_bin, "-batch", "-ex", f"file {elf_path.as_posix()}"]
    for _, expr, _ in FIELDS:
        cmd.extend(["-ex", f"p/x &{expr}"])
    res = subprocess.run(cmd, capture_output=True, text=True, check=False)
    addrs = {}
    for line in res.stdout.splitlines():
        m = re.match(r"^\$(\d+)\s*=\s*(0x[0-9a-fA-F]+)", line.strip())
        if m:
            idx = int(m.group(1)) - 1
            if 0 <= idx < len(FIELDS):
                addrs[FIELDS[idx][0]] = int(m.group(2), 16)
    missing = [name for name, _, _ in FIELDS if name not in addrs]
    if missing:
        raise RuntimeError(
            f"Failed to resolve symbols {missing} from {elf_path}.\n"
            f"GDB stdout:\n{res.stdout}\nGDB stderr:\n{res.stderr}"
        )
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

    def read_words(self, addr: int, word_count: int) -> bytes:
        resp = self._command(f"read_memory 0x{addr:08x} 32 {word_count}")
        tokens = re.findall(r"(?:0x)?([0-9a-fA-F]+)", resp)
        if len(tokens) != word_count:
            raise ValueError(f"Expected {word_count} words, got {len(tokens)}: {resp[:200]!r}")
        return b"".join(struct.pack("<I", int(tok, 16)) for tok in tokens)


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
    proc = subprocess.Popen(
        cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1, env=env
    )
    log_buf = collections.deque(maxlen=40)
    threading.Thread(target=_drain_stream, args=(proc.stdout, log_buf, "ocd-out"), daemon=True).start()
    threading.Thread(target=_drain_stream, args=(proc.stderr, log_buf, "ocd-err"), daemon=True).start()

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            time.sleep(0.05)
            raise RuntimeError(
                f"OpenOCD exited early (code={proc.returncode}).\n"
                + "\n".join(log_buf)
                + "\nHint: Please close Keil Debug session if open, and verify DAPLink SWD wiring."
            )
        try:
            with socket.create_connection((host, port), timeout=0.2):
                return proc, log_buf
        except OSError:
            time.sleep(0.1)

    proc.terminate()
    raise RuntimeError("Timed out waiting for OpenOCD TCL port.\n" + "\n".join(log_buf))


def median(vals):
    if not vals:
        return float("nan")
    s = sorted(vals)
    n = len(s)
    return s[n // 2] if n % 2 == 1 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def summarize_csv(csv_path: Path):
    rows = []
    with csv_path.open("r", newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            row = {}
            for k, v in r.items():
                if k in ("arm_ctrl_type", "gripper_ctrl_type", "clamp_status", "clamp_cmd"):
                    row[k] = int(v)
                else:
                    row[k] = float(v)
            rows.append(row)

    print(f"\n================ CAPTURE SUMMARY ({len(rows)} samples) ================")
    if not rows:
        return

    dm_scale = rows[0]["dir_dm2roll"] * rows[0]["gear_ratio_dm2roll"]
    dji_dir = rows[0]["dir_dji2clamp"]
    print(f"Mechanics: dm_to_roll_scale={dm_scale:.4f}, dji_dir={dji_dir:.1f}, "
          f"Roll_Kp={rows[-1]['roll_kp']:.2f}, Clamp_Decouple_Gain={rows[-1]['decouple_gain']:.3f}")

    # Group by (gripper_ctrl_type, clamp_status)
    groups = collections.defaultdict(list)
    for r in rows:
        groups[(r["gripper_ctrl_type"], r["clamp_status"])].append(r)

    steady_stats = {}
    for key in sorted(groups.keys()):
        gctrl, cstat = key
        grp = groups[key]
        # Filter near-stationary clamp & roll for steady-state torque analysis
        steady = [r for r in grp if abs(r["now_clamp_omega"]) < 0.2]
        use = steady if len(steady) >= 5 else grp

        roll_err_deg = [math.degrees(r["planner_q_ref"] - r["now_roll_total_rad"]) for r in use]
        roll_omega = [r["now_roll_omega"] for r in use]
        m2006_fb = [dji_dir * r["m2006_now_current"] for r in use]
        m2006_cmd = [dji_dir * r["m2006_out_current"] for r in use]
        dm_tau_fb = [r["dm_now_torque"] for r in use]
        dm_tau_cmd = [r["now_dm_cmd_torque"] for r in use]
        # Roll-side measured reaction torque provided by DM3507: tau_roll = tau_dm / dm_to_roll_scale
        # Note: dm_torque = dm_scale * (roll_ctrl - decouple) -> -dm_tau_fb / dm_scale is M2006+friction torque opposing roll
        roll_tau_from_dm_fb = [r["dm_now_torque"] / dm_scale for r in use]
        decouple_tau = [r["now_clamp_decouple_torque"] for r in use]
        ctrl_tau = [r["now_roll_ctrl_torque"] for r in use]

        gname = GRIPPER_CTRL_NAMES.get(gctrl, str(gctrl))
        cname = CLAMP_STATUS_NAMES.get(cstat, str(cstat))
        print(
            f"[{gname:9s} | {cname:8s}] n={len(grp):4d} (steady={len(steady):4d}) | "
            f"roll_err={median(roll_err_deg):+6.2f} deg | roll_w={median(roll_omega):+6.3f} rad/s | "
            f"M2006_fb={median(m2006_fb):+7.1f} (cmd={median(m2006_cmd):+7.1f}) | "
            f"DM_fb={median(dm_tau_fb):+6.3f} (cmd={median(dm_tau_cmd):+6.3f}) Nm | "
            f"roll_tau_fb={median(roll_tau_from_dm_fb):+6.3f} | ctrl={median(ctrl_tau):+6.3f} | dec={median(decouple_tau):+6.3f} Nm"
        )
        steady_stats[key] = {
            "n": len(use),
            "m2006_fb": median(m2006_fb),
            "m2006_cmd": median(m2006_cmd),
            "roll_tau_fb": median(roll_tau_from_dm_fb),
            "ctrl_tau": median(ctrl_tau),
            "decouple_tau": median(decouple_tau),
            "roll_err_deg": median(roll_err_deg),
            "roll_omega": median(roll_omega),
        }

    # Estimate true M2006 CAN-per-Nm from ENABLE CLAMP vs OPENED (if both captured)
    k_clamp = (1, 1)
    k_open = (1, 3)
    if k_clamp in steady_stats and k_open in steady_stats:
        sc = steady_stats[k_clamp]
        so = steady_stats[k_open]
        dI = sc["m2006_fb"] - so["m2006_fb"]
        # In steady state, DM3507 produces roll_tau_fb = -tau_m2006_on_roll (ignoring friction)
        dTau_dm_fb = -(sc["roll_tau_fb"] - so["roll_tau_fb"])
        # Also from commanded roll torque: roll_ctrl - decouple = -(tau_m2006)
        dTau_cmd = -((sc["ctrl_tau"] - sc["decouple_tau"]) - (so["ctrl_tau"] - so["decouple_tau"]))
        if abs(dI) > 200.0 and abs(dTau_dm_fb) > 0.05:
            ratio_fb = dI / dTau_dm_fb
            ratio_cmd = dI / dTau_cmd if abs(dTau_cmd) > 0.05 else float("nan")
            print("\n--- Empirical M2006 -> Roll Torque Coupling Estimate (ENABLE CLAMP vs OPENED) ---")
            print(f"  Delta M2006_fb = {dI:+.1f} CAN units")
            print(f"  Delta tau_roll (from DM_fb)  = {dTau_dm_fb:+.4f} Nm  => Effective M2006_TORQUE_TO_CURRENT ~= {ratio_fb:.1f} CAN/Nm")
            print(f"  Delta tau_roll (from DM_cmd) = {dTau_cmd:+.4f} Nm  => Effective M2006_TORQUE_TO_CURRENT ~= {ratio_cmd:.1f} CAN/Nm")


def main() -> int:
    p = argparse.ArgumentParser(description="OpenOCD read-only J6 gripper telemetry capture")
    p.add_argument("--elf", default=DEFAULT_ELF)
    p.add_argument("--probe", default="cmsis-dap", choices=["cmsis-dap", "stlink", "jlink"])
    p.add_argument("--target", default="stm32h7x")
    p.add_argument("--speed", type=int, default=2000)
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=6666)
    p.add_argument("--openocd-bin", default="openocd")
    p.add_argument("--gdb-bin", default="arm-none-eabi-gdb")
    p.add_argument("--rate", type=float, default=60.0, help="Target sample rate Hz")
    p.add_argument("--duration", type=float, default=60.0, help="Max capture duration in seconds")
    p.add_argument("--stop-file", default=None, help="Stop cleanly when this file is created")
    p.add_argument("--out", default="gripper_capture.csv", help="Output CSV path")
    p.add_argument("--analyze-only", default=None, help="Skip capture and analyze existing CSV")
    args = p.parse_args()

    if args.analyze_only:
        summarize_csv(Path(args.analyze_only))
        return 0

    gdb_bin = find_tool(args.gdb_bin, DEFAULT_GDB_FALLBACK)
    addrs = resolve_all_symbols(Path(args.elf), gdb_bin)

    # Coalesce all symbols into a single aligned 32-bit read span
    min_addr = min(addrs.values()) & ~0x3
    max_addr = max(addrs.values()) + 4
    span_bytes = ((max_addr - min_addr + 3) // 4) * 4
    word_count = span_bytes // 4
    offsets = {name: addrs[name] - min_addr for name, _, _ in FIELDS}

    port = pick_free_port(args.host, args.port)
    proc = None
    client = None
    stop_requested = False

    def handle_sig(_sig, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    stop_path = Path(args.stop_file) if args.stop_file else None
    if stop_path and stop_path.exists():
        stop_path.unlink()

    try:
        proc, _ = launch_openocd(args.probe, args.target, args.speed, args.host, port, args.openocd_bin)
        client = OpenOCDTclClient(args.host, port)
        client.connect()

        # Verify first read
        _ = client.read_words(min_addr, word_count)
        print(f"CAPTURING_READY span=0x{min_addr:08x}+{span_bytes}B ({word_count} words) out={out_path}", flush=True)

        dt_target = 1.0 / max(args.rate, 1.0)
        t0 = time.monotonic()
        last_print = t0
        sample_count = 0

        with out_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["t_s"] + [name for name, _, _ in FIELDS])

            while not stop_requested:
                t_now = time.monotonic()
                elapsed = t_now - t0
                if elapsed >= args.duration:
                    break
                if stop_path and stop_path.exists():
                    print("[INFO] Stop file detected, finishing capture.", flush=True)
                    break

                raw = client.read_words(min_addr, word_count)
                vals = []
                row_dict = {}
                for name, _, fmt in FIELDS:
                    val = struct.unpack_from("<" + fmt, raw, offsets[name])[0]
                    vals.append(val)
                    row_dict[name] = val

                writer.writerow([f"{elapsed:.4f}"] + vals)
                sample_count += 1

                if t_now - last_print >= 1.0:
                    last_print = t_now
                    gname = GRIPPER_CTRL_NAMES.get(row_dict["gripper_ctrl_type"], "?")
                    cname = CLAMP_STATUS_NAMES.get(row_dict["clamp_status"], "?")
                    err_deg = math.degrees(row_dict["planner_q_ref"] - row_dict["now_roll_total_rad"])
                    print(
                        f"t={elapsed:5.1f}s n={sample_count:4d} [{gname:9s}|{cname:8s}] "
                        f"err={err_deg:+6.2f}deg w={row_dict['now_roll_omega']:+5.2f} "
                        f"M2006={row_dict['m2006_now_current']:+6.0f} DM_fb={row_dict['dm_now_torque']:+5.2f} "
                        f"dec={row_dict['now_clamp_decouple_torque']:+5.2f}",
                        flush=True,
                    )

                sleep_s = (t_now + dt_target) - time.monotonic()
                if sleep_s > 0:
                    time.sleep(sleep_s)

        print(f"[INFO] Capture finished: {sample_count} samples saved to {out_path}", flush=True)
    finally:
        if client is not None:
            client.close()
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()

    summarize_csv(out_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
