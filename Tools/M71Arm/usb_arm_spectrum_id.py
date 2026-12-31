#!/usr/bin/env python3
"""500 Hz USB CDC 6-axis telemetry logger, virtual Teach-Pendant exciter, and DOB spectrum analyzer.

Zero external serial dependencies (uses native Win32 kernel32 COM APIs).
Works with firmware macro ARM_USB_TELEMETRY_ENABLE == 1 in tsk_config_and_callback.cpp:
  - RX from STM32: 164-byte binary frame @ 500 Hz (0x55AA + status + seq + tick_us + 6x6 floats + CRC16).
  - TX to STM32  : Standard 27-byte Teach_Pendant frame (0xA5 0x5A + 5 abs rad + 1 j5_delta + sum8)
                   dispatched inside Task_1ms_Control -> chariot.Teach_Pendant.UART_RxCpltCallback().

Modes:
  1. --mode passive : Read-only 500 Hz logging + 0~250 Hz FFT spectrum (no TX commands sent).
                      Ideal for bench check, standstill noise floor, or manual tap/push tests.
  2. --mode sweep   : Streams 50 Hz Teach_Pendant frames (requires remote SWA=DOWN, SWC=MIDDLE,
                      arm initialized) to run safe per-joint standstill + step/reversal excitation
                      within MuJoCo-verified collision-free bounds, logs 500 Hz CSVs, and computes
                      0~100 Hz / 0~250 Hz spectra + candidate DOB bandwidth diagnostics.

Safety:
  - Always captures current arm pose first and holds it for 0.3 s before moving any joint.
  - Enforces MuJoCo-verified joint limits and hard coupled constraint |q2 + q3| <= 65 deg.
  - Aborts immediately (stops TX -> 150 ms firmware deadman locks arm) on Ctrl+C, mode exit,
    or limit violation.
"""

import argparse
import csv
import ctypes
from ctypes import wintypes
import math
import os
import struct
import sys
import time
import winreg

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# --- Win32 Serial Constants ---
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_TXABORT = 0x0001
PURGE_RXABORT = 0x0002
PURGE_TXCLEAR = 0x0004
PURGE_RXCLEAR = 0x0008

# --- Protocol Constants ---
TELEM_MAGIC = b"\xAA\x55"
TELEM_FMT = "<H4BII2H36fH"
TELEM_SIZE = struct.calcsize(TELEM_FMT)  # 164 bytes
assert TELEM_SIZE == 164, f"Unexpected TELEM_SIZE={TELEM_SIZE}"

TEACH_HEAD = b"\xA5\x5A"
TEACH_J6_DELTA_SCALE = 0.5  # matches ita_chariot.h Arm_Teach_J6_Delta_Scale

JOINT_NAMES = ["J1", "J2", "J3", "J4", "J5", "J6"]
RAD_TO_DEG = 180.0 / math.pi
DEG_TO_RAD = math.pi / 180.0

# MuJoCo 3D-STL verified zero-collision safe bounds (deg)
# J1 is relative +/-30 deg around initial q1, clamped to URDF [-43, +88] deg.
# J6 is relative +/-45 deg around initial q6.
SAFE_ABS_DEG = {
    0: (-43.0, 88.0),   # J1 absolute URDF guard (plus +/-30 deg relative)
    1: (15.0, 55.0),    # J2 Pitch
    2: (-70.0, -30.0),  # J3 Pitch (strictly upward, avoids L6-base collision)
    3: (-35.0, 35.0),   # J4 Roll
    4: (-35.0, 35.0),   # J5 Pitch
}
MAX_COUPLED_Q2_Q3_CMD_DEG = 65.0
MAX_COUPLED_Q2_Q3_MEAS_DEG = 67.0


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
kernel32.CreateFileW.restype = wintypes.HANDLE
kernel32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
    wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
]
kernel32.ReadFile.argtypes = [
    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
]
kernel32.WriteFile.argtypes = [
    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
]
kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
kernel32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
kernel32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
kernel32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]


def list_stm32_vcp_ports() -> list[tuple[str, str]]:
    active = {}
    try:
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM") as key:
            i = 0
            while True:
                try:
                    name, val, _ = winreg.EnumValue(key, i)
                    active[val] = name
                    i += 1
                except OSError:
                    break
    except OSError:
        return []

    stm_known = set()
    for pid in ("PID_5740", "PID_5741"):
        reg_path = rf"SYSTEM\CurrentControlSet\Enum\USB\VID_0483&{pid}"
        try:
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, reg_path) as parent:
                j = 0
                while True:
                    try:
                        inst = winreg.EnumKey(parent, j)
                        j += 1
                        with winreg.OpenKey(parent, rf"{inst}\Device Parameters") as dp:
                            port_name, _ = winreg.QueryValueEx(dp, "PortName")
                            stm_known.add(port_name)
                    except OSError:
                        break
        except OSError:
            pass

    stm_ports = [(p, d) for p, d in sorted(active.items()) if p in stm_known or "USBSER" in d.upper()]
    return stm_ports if stm_ports else sorted(active.items())


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = (((crc << 1) ^ 0x1021) & 0xFFFF) if (crc & 0x8000) else ((crc << 1) & 0xFFFF)
    return crc


def pack_teach_pendant_frame(q5_rad: list[float], j6_delta_rad: float = 0.0) -> bytes:
    """Build a standard 27-byte Teach_Pendant frame (0xA5 0x5A + 5 abs rad + j5_delta + sum8)."""
    j5_delta = j6_delta_rad / TEACH_J6_DELTA_SCALE
    body = TEACH_HEAD + struct.pack("<5ff", q5_rad[0], q5_rad[1], q5_rad[2], q5_rad[3], q5_rad[4], j5_delta)
    csum = sum(body) & 0xFF
    return body + bytes([csum])


class Win32Serial:
    def __init__(self, port: str, baud: int = 115200, timeout_ms: int = 10):
        path = rf"\\.\{port}"
        self.h = kernel32.CreateFileW(
            path, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None
        )
        if self.h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(f"Failed to open {port} (Win32 error {err})")
        kernel32.SetupComm(self.h, 131072, 8192)
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not kernel32.GetCommState(self.h, ctypes.byref(dcb)):
            self.close()
            raise OSError("GetCommState failed")
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fFlags = 0x00001011  # fBinary | DTR enable | RTS enable
        if not kernel32.SetCommState(self.h, ctypes.byref(dcb)):
            self.close()
            raise OSError("SetCommState failed")
        to = COMMTIMEOUTS(
            ReadIntervalTimeout=2,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=timeout_ms,
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=50,
        )
        kernel32.SetCommTimeouts(self.h, ctypes.byref(to))
        kernel32.PurgeComm(self.h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT)

    def read(self, n: int = 8192) -> bytes:
        buf = ctypes.create_string_buffer(n)
        read_cnt = wintypes.DWORD(0)
        ok = kernel32.ReadFile(self.h, buf, n, ctypes.byref(read_cnt), None)
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(f"ReadFile failed (Win32 error {err})")
        return buf.raw[: read_cnt.value]

    def write(self, data: bytes) -> int:
        written = wintypes.DWORD(0)
        ok = kernel32.WriteFile(self.h, data, len(data), ctypes.byref(written), None)
        if not ok:
            err = ctypes.get_last_error()
            raise OSError(f"WriteFile failed (Win32 error {err})")
        return written.value

    def close(self):
        if getattr(self, "h", None) not in (None, INVALID_HANDLE_VALUE):
            kernel32.CloseHandle(self.h)
            self.h = None


class TelemetryReceiver:
    def __init__(self, ser: Win32Serial):
        self.ser = ser
        self.buf = bytearray()
        self.crc_bad = 0
        self.latest = None

    def poll(self) -> list[dict]:
        chunk = self.ser.read(8192)
        if chunk:
            self.buf.extend(chunk)
        out = []
        while len(self.buf) >= TELEM_SIZE:
            idx = self.buf.find(TELEM_MAGIC)
            if idx < 0:
                del self.buf[:-1]
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < TELEM_SIZE:
                break
            pkt = bytes(self.buf[:TELEM_SIZE])
            vals = struct.unpack(TELEM_FMT, pkt)
            rx_crc = vals[-1]
            if rx_crc == crc16_ccitt(pkt[:-2]):
                f = {
                    "arm_ctrl": vals[1],
                    "arm_init": vals[2],
                    "tcp_payload": vals[3],
                    "teach_online": vals[4],
                    "seq": vals[5],
                    "tick_us": vals[6],
                    "tx_busy_cnt": vals[7],
                    "teach_rx_cnt": vals[8],
                    "q_now": list(vals[9:15]),
                    "qd_now": list(vals[15:21]),
                    "q_ref": list(vals[21:27]),
                    "qd_ref": list(vals[27:33]),
                    "tau_fb": list(vals[33:39]),
                    "tau_ff": list(vals[39:45]),
                }
                self.latest = f
                out.append(f)
                del self.buf[:TELEM_SIZE]
            else:
                self.crc_bad += 1
                del self.buf[:2]
        return out


def wrap_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def save_csv(path: str, records: list[dict], phases: list[str] | None = None) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    header = [
        "seq", "tick_us", "phase", "arm_ctrl", "arm_init", "tcp_payload", "teach_online",
        "tx_busy_cnt", "teach_rx_cnt",
    ]
    for prefix in ("q_now", "qd_now", "q_ref", "qd_ref", "tau_fb", "tau_ff"):
        for j in range(1, 7):
            header.append(f"{prefix}_{j}")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        for i, r in enumerate(records):
            ph = phases[i] if phases is not None else "passive"
            row = [
                r["seq"], r["tick_us"], ph, r["arm_ctrl"], r["arm_init"],
                r["tcp_payload"], r["teach_online"], r["tx_busy_cnt"], r["teach_rx_cnt"],
            ]
            row.extend(r["q_now"])
            row.extend(r["qd_now"])
            row.extend(r["q_ref"])
            row.extend(r["qd_ref"])
            row.extend(r["tau_fb"])
            row.extend(r["tau_ff"])
            w.writerow(row)


def compute_psd(x: np.ndarray, fs: float) -> tuple[np.ndarray, np.ndarray]:
    """Single-sided amplitude spectrum (RMS units / sqrt(Hz) -> ASD, and peak amplitude)."""
    x0 = x - np.mean(x)
    n = len(x0)
    win = np.hanning(n)
    fft_vals = np.fft.rfft(x0 * win)
    freqs = np.fft.rfftfreq(n, d=1.0 / fs)
    # Single-sided amplitude spectrum (same physical unit as x)
    amp = np.abs(fft_vals) * 2.0 / np.sum(win)
    return freqs, amp


def simulate_dob_ripple(qd_err: np.ndarray, tau_fb: np.ndarray, tau_ff: np.ndarray,
                        fs: float, jn: float, omega_o: float) -> tuple[float, float]:
    """Offline check of momentum DOB estimate ripple (std, p99 abs) on real 500 Hz data.

    z[k+1] = z[k] + Ts * (tau_fb - tau_ff - tau_d_hat)
    tau_d_hat = omega_o * (z[k] - Jn * qd_err[k])
    Returns (std_nm, p99_abs_nm) of high-pass (>3 Hz) DOB output noise.
    """
    ts = 1.0 / fs
    z = 0.0
    out = np.empty(len(qd_err), dtype=np.float64)
    for k in range(len(qd_err)):
        td = omega_o * (z - jn * qd_err[k])
        z += ts * (tau_fb[k] - tau_ff[k] - td)
        out[k] = td
    # Remove slow (<3 Hz) true friction/gravity disturbance via FFT to isolate HF noise/chatter
    n = len(out)
    freqs = np.fft.rfftfreq(n, d=ts)
    spec = np.fft.rfft(out - np.mean(out))
    spec[freqs < 3.0] = 0.0
    hf = np.fft.irfft(spec, n=n)
    return float(np.std(hf)), float(np.percentile(np.abs(hf), 99))


# Nominal overestimated inertia Jn (kg*m^2) for DOB offline noise sensitivity estimate
NOMINAL_JN = [0.25, 0.90, 0.35, 0.012, 0.010, 0.004]


def analyze_and_plot(joint_logs: dict[int, tuple[list[dict], list[str]]],
                     out_png: str, title_prefix: str = "500 Hz USB CDC") -> None:
    """Print detailed 0~100 Hz / 0~250 Hz spectral report and save summary PNG."""
    joints_sorted = sorted(joint_logs.keys())
    n_j = len(joints_sorted)
    if n_j == 0:
        return

    fig, axes = plt.subplots(n_j, 2, figsize=(14, max(3.0 * n_j, 4.0)), squeeze=False)
    print(f"\n==================== {title_prefix} SPECTRUM & DOB REPORT ====================")

    for row_idx, j in enumerate(joints_sorted):
        recs, phases = joint_logs[j]
        if len(recs) < 100:
            print(f"[{JOINT_NAMES[j]}] Too few samples ({len(recs)}), skipping.")
            continue

        seqs = np.array([r["seq"] for r in recs], dtype=np.int64)
        ticks = np.array([r["tick_us"] for r in recs], dtype=np.int64)
        dt_us = np.diff(ticks)
        dt_valid = dt_us[(dt_us > 500) & (dt_us < 20000)]
        fs = 1e6 / float(np.mean(dt_valid)) if len(dt_valid) > 0 else 500.0
        dropped = int(np.sum(np.maximum(0, np.diff(seqs) - 1)))

        q_now = np.array([r["q_now"][j] for r in recs], dtype=np.float64)
        qd_now = np.array([r["qd_now"][j] for r in recs], dtype=np.float64)
        q_ref = np.array([r["q_ref"][j] for r in recs], dtype=np.float64)
        qd_ref = np.array([r["qd_ref"][j] for r in recs], dtype=np.float64)
        tau_fb = np.array([r["tau_fb"][j] for r in recs], dtype=np.float64)
        tau_ff = np.array([r["tau_ff"][j] for r in recs], dtype=np.float64)

        qd_err = qd_now - qd_ref
        if j == 5:
            q_err_deg = np.array([wrap_pi(r - n) for r, n in zip(q_ref, q_now)]) * RAD_TO_DEG
        else:
            q_err_deg = (q_ref - q_now) * RAD_TO_DEG

        # Split standstill vs active if available
        ph_arr = np.array(phases)
        mask_still = (ph_arr == "standstill") | (ph_arr == "passive")
        mask_active = (ph_arr != "standstill") & (ph_arr != "hold") & (ph_arr != "passive")

        f_all, amp_qd_all = compute_psd(qd_err, fs)
        _, amp_tau_all = compute_psd(tau_fb - tau_ff, fs)

        # Find top 3 peaks in 4 ~ 100 Hz (DOB sensitive band)
        band = (f_all >= 4.0) & (f_all <= 100.0)
        f_b = f_all[band]
        a_b = amp_qd_all[band]
        top_peaks = []
        a_work = a_b.copy()
        for _ in range(3):
            if len(a_work) == 0:
                break
            idx_pk = int(np.argmax(a_work))
            fpk = float(f_b[idx_pk])
            apk = float(a_work[idx_pk])
            top_peaks.append((fpk, apk))
            # Mask +-2 Hz neighborhood
            a_work[np.abs(f_b - fpk) <= 2.0] = 0.0

        # Noise RMS in 20~100 Hz and 100~250 Hz
        mask_20_100 = (f_all >= 20.0) & (f_all <= 100.0)
        mask_100_250 = (f_all > 100.0) & (f_all <= 250.0)
        qd_rms_still = float(np.std(qd_now[mask_still])) if np.sum(mask_still) > 50 else float(np.std(qd_err))
        tau_rms_still = float(np.std(tau_fb[mask_still])) if np.sum(mask_still) > 50 else float(np.std(tau_fb - tau_ff))

        pk_str = ", ".join([f"{fp:.1f}Hz({ap:.4f})" for fp, ap in top_peaks])
        print(f"\n[{JOINT_NAMES[j]}] N={len(recs)} (fs={fs:.1f}Hz, drop={dropped}) | "
              f"track_err_rms={np.sqrt(np.mean(q_err_deg**2)):.2f} deg | "
              f"qd_still_std={qd_rms_still:.4f} rad/s | tau_still_std={tau_rms_still:.4f} Nm")
        print(f"       qd_err peaks (4-100Hz): {pk_str}")
        print(f"       qd_err peak amp [20-100Hz]={np.max(amp_qd_all[mask_20_100]):.4f}, "
              f"[100-250Hz]={np.max(amp_qd_all[mask_100_250]):.4f} rad/s")

        # Offline DOB HF noise sweep across candidate omega_o (rad/s)
        dob_summary = []
        for wo in (10.0, 15.0, 20.0, 30.0, 40.0):
            hf_std, hf_p99 = simulate_dob_ripple(qd_err, tau_fb, tau_ff, fs, NOMINAL_JN[j], wo)
            dob_summary.append(f"wo={wo:.0f}({wo/(2*math.pi):.1f}Hz):std={hf_std:.3f}/p99={hf_p99:.3f}Nm")
        print(f"       DOB HF(>3Hz) ripple (Jn={NOMINAL_JN[j]}): " + " | ".join(dob_summary))

        # Plot left: qd_err spectrum (0~120 Hz log-y), right: tau_fb - tau_ff spectrum (0~120 Hz)
        ax_l = axes[row_idx, 0]
        ax_r = axes[row_idx, 1]

        ax_l.semilogy(f_all, np.maximum(amp_qd_all, 1e-6), label="All qd_now - qd_ref", color="#1f77b4", lw=1.0)
        if np.sum(mask_still) > 100 and np.sum(mask_active) > 100:
            fs_s, amp_s = compute_psd(qd_err[mask_still], fs)
            ax_l.semilogy(fs_s, np.maximum(amp_s, 1e-6), label="Standstill only", color="#ff7f0e", lw=0.9, alpha=0.8)
        for fp, ap in top_peaks[:2]:
            ax_l.axvline(fp, color="red", ls="--", lw=0.7, alpha=0.6)
            ax_l.text(fp + 1.0, max(ap, 1e-5), f"{fp:.1f}Hz", fontsize=8, color="red")
        ax_l.set_xlim(0, 125)
        ax_l.set_ylabel(f"{JOINT_NAMES[j]} qd amp\n(rad/s)")
        ax_l.grid(True, which="both", alpha=0.3)
        ax_l.legend(loc="upper right", fontsize=8)
        if row_idx == 0:
            ax_l.set_title(f"{title_prefix}: Velocity Error Spectrum (0-125 Hz)")
        if row_idx == n_j - 1:
            ax_l.set_xlabel("Frequency (Hz)")

        ax_r.semilogy(f_all, np.maximum(amp_tau_all, 1e-6), label="tau_fb - tau_ff", color="#2ca02c", lw=1.0)
        if np.sum(mask_still) > 100 and np.sum(mask_active) > 100:
            ft_s, at_s = compute_psd((tau_fb - tau_ff)[mask_still], fs)
            ax_r.semilogy(ft_s, np.maximum(at_s, 1e-6), label="Standstill only", color="#9467bd", lw=0.9, alpha=0.8)
        ax_r.set_xlim(0, 125)
        ax_r.set_ylabel(f"{JOINT_NAMES[j]} tau amp\n(Nm)")
        ax_r.grid(True, which="both", alpha=0.3)
        ax_r.legend(loc="upper right", fontsize=8)
        if row_idx == 0:
            ax_r.set_title(f"{title_prefix}: Torque Residual Spectrum (0-125 Hz)")
        if row_idx == n_j - 1:
            ax_r.set_xlabel("Frequency (Hz)")

    plt.tight_layout()
    os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
    plt.savefig(out_png, dpi=150)
    plt.close(fig)
    print(f"\n[SAVED] Spectrum figure -> {out_png}")


def check_coupled_safe(q2_rad: float, q3_rad: float, limit_deg: float) -> bool:
    return abs((q2_rad + q3_rad) * RAD_TO_DEG) <= limit_deg


def build_joint_schedule(joint_idx: int, q_base: list[float]) -> list[tuple[str, float, float]]:
    """Return list of (phase_name, duration_s, target_val) for safe excitation of one joint.

    For J1..J5: target_val is absolute target radian.
    For J6    : target_val is target relative radian offset from q_base[5].
    Includes: standstill (2.0s) -> +step -> hold -> -step -> hold -> +small_step -> -small_step -> return.
    """
    q0 = q_base[joint_idx]
    if joint_idx == 0:  # J1: cur +- 20 deg within [-43, +88]
        lo = max(SAFE_ABS_DEG[0][0] * DEG_TO_RAD, q0 - 20.0 * DEG_TO_RAD)
        hi = min(SAFE_ABS_DEG[0][1] * DEG_TO_RAD, q0 + 20.0 * DEG_TO_RAD)
        c = 0.5 * (lo + hi)
        amp = min(15.0 * DEG_TO_RAD, 0.45 * (hi - lo))
        return [
            ("standstill", 2.0, q0),
            ("step_pos", 1.8, c + amp),
            ("step_neg", 2.0, c - amp),
            ("chirp_1", 1.0, c + 0.5 * amp),
            ("chirp_2", 1.0, c - 0.5 * amp),
            ("chirp_3", 0.8, c + 0.3 * amp),
            ("chirp_4", 0.8, c - 0.3 * amp),
            ("return", 1.6, q0),
        ]
    elif joint_idx == 1:  # J2: safe inside [+15, +55] and |q2+q3| <= 65
        q3_deg = q_base[2] * RAD_TO_DEG
        hi_deg = min(50.0, MAX_COUPLED_Q2_Q3_CMD_DEG - q3_deg)
        lo_deg = max(18.0, -MAX_COUPLED_Q2_Q3_CMD_DEG - q3_deg)
        c_deg = min(max(32.0, lo_deg + 5.0), hi_deg - 5.0)
        amp_deg = min(14.0, hi_deg - c_deg, c_deg - lo_deg)
        c, amp = c_deg * DEG_TO_RAD, amp_deg * DEG_TO_RAD
        return [
            ("standstill", 2.0, q0),
            ("step_pos", 1.8, c + amp),
            ("step_neg", 2.0, c - amp),
            ("chirp_1", 1.0, c + 0.5 * amp),
            ("chirp_2", 1.0, c - 0.5 * amp),
            ("chirp_3", 0.8, c + 0.3 * amp),
            ("chirp_4", 0.8, c - 0.3 * amp),
            ("return", 1.6, q0),
        ]
    elif joint_idx == 2:  # J3: safe inside [-70, -30] and |q2+q3| <= 65
        q2_deg = q_base[1] * RAD_TO_DEG
        hi_deg = min(-30.0, MAX_COUPLED_Q2_Q3_CMD_DEG - q2_deg)
        lo_deg = max(-68.0, -MAX_COUPLED_Q2_Q3_CMD_DEG - q2_deg)
        c_deg = 0.5 * (lo_deg + hi_deg)
        amp_deg = min(15.0, 0.45 * (hi_deg - lo_deg))
        c, amp = c_deg * DEG_TO_RAD, amp_deg * DEG_TO_RAD
        return [
            ("standstill", 2.0, q0),
            ("step_neg", 1.8, c - amp),
            ("step_pos", 2.0, c + amp),
            ("chirp_1", 1.0, c - 0.5 * amp),
            ("chirp_2", 1.0, c + 0.5 * amp),
            ("chirp_3", 0.8, c - 0.3 * amp),
            ("chirp_4", 0.8, c + 0.3 * amp),
            ("return", 1.6, q0),
        ]
    elif joint_idx in (3, 4):  # J4, J5: safe inside [-35, +35]
        amp = 22.0 * DEG_TO_RAD
        return [
            ("standstill", 2.0, q0),
            ("step_pos", 1.5, amp),
            ("step_neg", 1.8, -amp),
            ("chirp_1", 0.9, 0.5 * amp),
            ("chirp_2", 0.9, -0.5 * amp),
            ("chirp_3", 0.7, 0.3 * amp),
            ("chirp_4", 0.7, -0.3 * amp),
            ("return", 1.4, q0),
        ]
    else:  # J6: relative offset +-35 deg around q_base[5]
        amp = 35.0 * DEG_TO_RAD
        return [
            ("standstill", 2.0, 0.0),
            ("step_pos", 1.6, amp),
            ("step_neg", 1.8, -amp),
            ("chirp_1", 0.9, 0.5 * amp),
            ("chirp_2", 0.9, -0.5 * amp),
            ("chirp_3", 0.7, 0.3 * amp),
            ("chirp_4", 0.7, -0.3 * amp),
            ("return", 1.5, 0.0),
        ]


def run_passive(rx: TelemetryReceiver, duration: float, out_dir: str, tag: str) -> int:
    print(f"[PASSIVE] Listening at 500 Hz for {duration:.1f} s (no TX commands sent)...", flush=True)
    recs = []
    t0 = time.monotonic()
    last_print = t0
    while time.monotonic() - t0 < duration:
        batch = rx.poll()
        if batch:
            recs.extend(batch)
        now = time.monotonic()
        if now - last_print >= 1.0 and rx.latest is not None:
            r = rx.latest
            q_deg = [v * RAD_TO_DEG for v in r["q_now"]]
            print(f"  t={now-t0:4.1f}s | N={len(recs):5d} | ctrl={r['arm_ctrl']} init={r['arm_init']} "
                  f"teach={r['teach_online']}({r['teach_rx_cnt']}) | "
                  f"q_deg=[{', '.join(f'{x:+.1f}' for x in q_deg)}]", flush=True)
            last_print = now
        time.sleep(0.002)

    if len(recs) < 50:
        print(f"[ERROR] Only {len(recs)} valid frames received (CRC bad={rx.crc_bad}).")
        return 1

    csv_path = os.path.join(out_dir, f"usb_500hz_{tag}_passive.csv")
    save_csv(csv_path, recs)
    print(f"[SAVED] {len(recs)} frames (CRC bad={rx.crc_bad}) -> {csv_path}")

    joint_logs = {j: (recs, ["passive"] * len(recs)) for j in range(6)}
    png_path = os.path.join(out_dir, f"usb_500hz_{tag}_passive_spectrum.png")
    analyze_and_plot(joint_logs, png_path, title_prefix=f"500 Hz Passive ({tag})")
    return 0


def run_sweep(ser: Win32Serial, rx: TelemetryReceiver, joint_indices: list[int],
              out_dir: str, tag: str) -> int:
    # Step 1: wait for live telemetry and verify arm state
    print("[SWEEP] Waiting for 500 Hz telemetry...", flush=True)
    t_wait = time.monotonic()
    while rx.latest is None and time.monotonic() - t_wait < 3.0:
        rx.poll()
        time.sleep(0.005)
    if rx.latest is None:
        print("[ERROR] No telemetry frames received from STM32!")
        return 1

    r0 = rx.latest
    q_base = list(r0["q_now"])
    q_deg = [x * RAD_TO_DEG for x in q_base]
    print(f"[INFO] Initial state: arm_ctrl={r0['arm_ctrl']} (expect 2=POSITION), "
          f"arm_init={r0['arm_init']} (expect 1), tcp_payload={r0['tcp_payload']}, "
          f"q_deg=[{', '.join(f'{x:+.1f}' for x in q_deg)}]", flush=True)

    if r0["arm_ctrl"] != 2 or r0["arm_init"] != 1:
        print("[ABORT] Arm must be initialized (arm_init=1) and in POSITION mode (arm_ctrl=2, SWA=DOWN, SWC=MIDDLE)!")
        return 1
    if not check_coupled_safe(q_base[1], q_base[2], MAX_COUPLED_Q2_Q3_CMD_DEG):
        print(f"[ABORT] Current |q2+q3| = {abs(q_deg[1]+q_deg[2]):.1f} deg exceeds safe limit {MAX_COUPLED_Q2_Q3_CMD_DEG} deg!")
        return 1

    # Step 2: Handshake Teach_Pendant at 50 Hz holding q_base for 0.4 s
    print("[SWEEP] Establishing Teach_Pendant USB link (holding current pose for 0.4 s)...", flush=True)
    tx_period = 0.020  # 50 Hz
    t_hs = time.monotonic()
    next_tx = t_hs
    while time.monotonic() - t_hs < 0.4:
        rx.poll()
        now = time.monotonic()
        if now >= next_tx:
            ser.write(pack_teach_pendant_frame(q_base[:5], 0.0))
            next_tx += tx_period
        time.sleep(0.002)

    if rx.latest["teach_online"] != 1:
        print(f"[ABORT] Teach_Pendant did not go ONLINE (teach_online={rx.latest['teach_online']}, "
              f"teach_rx_cnt={rx.latest['teach_rx_cnt']}). Is remote SWC=MIDDLE and firmware updated?")
        return 1
    print(f"[OK] Teach_Pendant ONLINE (teach_rx_cnt={rx.latest['teach_rx_cnt']}). Starting excitation...", flush=True)

    joint_logs: dict[int, tuple[list[dict], list[str]]] = {}
    q_cmd5 = list(q_base[:5])
    q6_rel_sent = 0.0

    try:
        for j in joint_indices:
            sched = build_joint_schedule(j, q_base)
            total_s = sum(d for _, d, _ in sched)
            print(f"\n--- Exciting {JOINT_NAMES[j]} ({total_s:.1f} s) ---", flush=True)
            recs = []
            phases = []

            for phase_name, dur_s, target_val in sched:
                t_ph = time.monotonic()
                while time.monotonic() - t_ph < dur_s:
                    batch = rx.poll()
                    for fr in batch:
                        recs.append(fr)
                        phases.append(phase_name)
                        # Hard safety monitor on every telemetry frame
                        if fr["arm_ctrl"] != 2 or fr["arm_init"] != 1:
                            raise RuntimeError(f"Safety abort: arm_ctrl={fr['arm_ctrl']}, arm_init={fr['arm_init']}")
                        if not check_coupled_safe(fr["q_now"][1], fr["q_now"][2], MAX_COUPLED_Q2_Q3_MEAS_DEG):
                            raise RuntimeError(
                                f"Safety abort: measured |q2+q3|={abs((fr['q_now'][1]+fr['q_now'][2])*RAD_TO_DEG):.1f} deg"
                            )

                    now = time.monotonic()
                    if now >= next_tx:
                        j6_delta = 0.0
                        if j < 5:
                            # Clamp absolute command within safe box
                            lo_r = SAFE_ABS_DEG[j][0] * DEG_TO_RAD
                            hi_r = SAFE_ABS_DEG[j][1] * DEG_TO_RAD
                            q_cmd5[j] = min(max(target_val, lo_r), hi_r)
                            if not check_coupled_safe(q_cmd5[1], q_cmd5[2], MAX_COUPLED_Q2_Q3_CMD_DEG):
                                raise RuntimeError("Safety abort: commanded |q2+q3| exceeds limit")
                        else:
                            # Rate-limit incremental J6 delta per 20 ms tick (<= 0.05 rad/tick = 2.5 rad/s)
                            err_rel = target_val - q6_rel_sent
                            step = max(-0.04, min(0.04, err_rel))
                            j6_delta = step
                            q6_rel_sent += step

                        ser.write(pack_teach_pendant_frame(q_cmd5, j6_delta))
                        next_tx += tx_period
                        if next_tx < now - 0.05:
                            next_tx = now + tx_period
                    time.sleep(0.002)

            # Ensure joint returns cleanly to q_base before next joint (keep 50 Hz TX alive — save CSVs after loop!)
            if j < 5:
                q_cmd5[j] = q_base[j]
            print(f"[DONE] {JOINT_NAMES[j]}: captured {len(recs)} frames", flush=True)
            joint_logs[j] = (recs, phases)

    except KeyboardInterrupt:
        print("\n[ABORT] Ctrl+C pressed! Stopping Teach_Pendant TX (arm will lock within 150 ms).", flush=True)
    except RuntimeError as e:
        print(f"\n[ABORT] {e}. Stopping Teach_Pendant TX (arm will lock within 150 ms).", flush=True)

    if joint_logs:
        for j, (recs, phases) in sorted(joint_logs.items()):
            csv_path = os.path.join(out_dir, f"usb_500hz_{tag}_{JOINT_NAMES[j]}.csv")
            save_csv(csv_path, recs, phases)
            print(f"[SAVED] {JOINT_NAMES[j]}: {len(recs)} frames -> {csv_path}", flush=True)
        png_path = os.path.join(out_dir, f"usb_500hz_{tag}_spectrum.png")
        analyze_and_plot(joint_logs, png_path, title_prefix=f"500 Hz Sweep ({tag})")
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="500 Hz USB CDC 6-axis telemetry & DOB spectrum analyzer")
    p.add_argument("--port", default=None, help="Explicit COM port (e.g. COM5); auto-detects STM32 VCP if omitted")
    p.add_argument("--mode", choices=["passive", "sweep"], default="passive",
                   help="passive: read-only 500Hz capture; sweep: Teach_Pendant USB excitation + 500Hz capture")
    p.add_argument("--duration", type=float, default=5.0, help="Passive capture duration in seconds (default: 5.0)")
    p.add_argument("--joints", default="J1,J2,J3,J4,J5,J6",
                   help="Comma-separated joints for sweep mode (default: J1,J2,J3,J4,J5,J6)")
    p.add_argument("--out-dir", default=os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "test_outputs", "usb_sweeps")),
                   help="Output directory for CSVs and spectrum PNGs")
    p.add_argument("--tag", default="run1", help="Filename tag prefix (default: run1)")
    p.add_argument("--list", action="store_true", help="List detected active COM ports and exit")
    args = p.parse_args()

    ports = list_stm32_vcp_ports()
    if args.list:
        print("Detected active COM ports:", ports)
        return 0

    port = args.port
    if not port:
        usb_only = [pt for pt, dev in ports if "USBSER" in dev.upper()]
        if not usb_only:
            print(f"[ERROR] No STM32 USB CDC VCP port found! Active ports: {ports}")
            return 1
        port = usb_only[0]
        print(f"[INFO] Auto-selected STM32 USB CDC port: {port} (all detected: {ports})")

    ser = Win32Serial(port)
    rx = TelemetryReceiver(ser)
    try:
        if args.mode == "passive":
            return run_passive(rx, args.duration, args.out_dir, args.tag)
        else:
            joint_indices = []
            for tok in args.joints.split(","):
                tok = tok.strip().upper()
                if tok not in JOINT_NAMES:
                    print(f"[ERROR] Unknown joint '{tok}'. Expected one of {JOINT_NAMES}.")
                    return 1
                joint_indices.append(JOINT_NAMES.index(tok))
            return run_sweep(ser, rx, joint_indices, args.out_dir, args.tag)
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
