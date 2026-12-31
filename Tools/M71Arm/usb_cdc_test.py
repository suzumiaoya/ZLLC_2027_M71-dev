#!/usr/bin/env python3
"""Zero-dependency Windows USB CDC 500 Hz link & FFT verification tool for DM-MC-Board02 (STM32H723).

Uses native Win32 kernel32 COM APIs (no pyserial required) to:
  1. Auto-discover STM32 Virtual COM Port (VID_0483&PID_5740) or use --port COMx.
  2. Send a bidirectional PING command to STM32 and stream 32-byte binary frames @ 500 Hz.
  3. Verify sample rate, sequence continuity (zero drops), CRC-16 integrity, DWT tick jitter,
     RX echo confirmation, and multi-tone FFT frequency accuracy (5 / 37 / 83 Hz).
"""

import argparse
import ctypes
from ctypes import wintypes
import math
import struct
import sys
import time
import winreg
import numpy as np


# Win32 constants
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_TXABORT = 0x0001
PURGE_RXABORT = 0x0002
PURGE_TXCLEAR = 0x0004
PURGE_RXCLEAR = 0x0008

FRAME_MAGIC = b"\xAA\x55"
FRAME_SIZE = 32
FRAME_FMT = "<HII5fH"  # header(2), seq(4), tick_us(4), ch[5](20), crc16(2)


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
    """Query active COM ports from HKLM\\HARDWARE\\DEVICEMAP\\SERIALCOMM and match STM32 VID/PID."""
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

    stm_ports = []
    other_ports = []
    # Check USB\VID_0483&PID_5740 registry tree for matching active COM ports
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

    for port, dev in sorted(active.items()):
        if port in stm_known or "USBSER" in dev.upper():
            stm_ports.append((port, dev))
        else:
            other_ports.append((port, dev))
    return stm_ports if stm_ports else other_ports


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


class Win32Serial:
    def __init__(self, port: str, baud: int = 115200, timeout_ms: int = 50):
        path = rf"\\.\{port}"
        self.h = kernel32.CreateFileW(
            path, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None
        )
        if self.h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            raise OSError(f"Failed to open {port} (Win32 error {err}). Is another terminal using it?")
        kernel32.SetupComm(self.h, 65536, 4096)
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not kernel32.GetCommState(self.h, ctypes.byref(dcb)):
            self.close()
            raise OSError("GetCommState failed")
        dcb.BaudRate = baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        # fBinary=1 (bit0), fDtrControl=ENABLE (bit4=1), fRtsControl=ENABLE (bit12=1)
        dcb.fFlags = 0x00001011
        if not kernel32.SetCommState(self.h, ctypes.byref(dcb)):
            self.close()
            raise OSError("SetCommState failed")
        to = COMMTIMEOUTS(
            ReadIntervalTimeout=10,
            ReadTotalTimeoutMultiplier=0,
            ReadTotalTimeoutConstant=timeout_ms,
            WriteTotalTimeoutMultiplier=0,
            WriteTotalTimeoutConstant=100,
        )
        kernel32.SetCommTimeouts(self.h, ctypes.byref(to))
        kernel32.PurgeComm(self.h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT)

    def read(self, n: int = 4096) -> bytes:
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


def main() -> int:
    p = argparse.ArgumentParser(description="STM32H723 USB CDC 500 Hz self-test & FFT verifier")
    p.add_argument("--port", default=None, help="Explicit COM port (e.g. COM6); auto-detects STM32 VCP if omitted")
    p.add_argument("--duration", type=float, default=5.0, help="Capture duration in seconds (default: 5.0)")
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
            print("Hints: (1) Plug Type-C data cable into DM-MC-Board02; (2) Check Device Manager -> Ports (COM & LPT).")
            return 1
        port = usb_only[0]
        print(f"[INFO] Auto-selected STM32 USB CDC port: {port} (all detected: {ports})")

    ser = Win32Serial(port)
    buf = bytearray()
    frames = []
    crc_bad = 0
    ping_sent = False
    rx_before = None

    try:
        t0 = time.monotonic()
        print(f"[INFO] Streaming from {port} for {args.duration:.1f} s...", flush=True)
        while time.monotonic() - t0 < args.duration:
            chunk = ser.read(4096)
            if chunk:
                buf.extend(chunk)
            # Parse all complete frames
            while len(buf) >= FRAME_SIZE:
                idx = buf.find(FRAME_MAGIC)
                if idx < 0:
                    del buf[:-1]
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < FRAME_SIZE:
                    break
                pkt = bytes(buf[:FRAME_SIZE])
                _, seq, tick_us, c0, c1, c2, c3, c4, rx_crc = struct.unpack(FRAME_FMT, pkt)
                calc_crc = crc16_ccitt(pkt[:-2])
                if rx_crc == calc_crc:
                    frames.append((seq, tick_us, c0, c1, c2, c3, c4))
                    del buf[:FRAME_SIZE]
                    if rx_before is None:
                        rx_before = int(round(c3))
                    if not ping_sent and (time.monotonic() - t0) >= 1.0:
                        ser.write(b"PING")
                        ping_sent = True
                        print("[INFO] Sent bidirectional test command: b'PING'", flush=True)
                else:
                    crc_bad += 1
                    del buf[:2]
    finally:
        ser.close()

    n = len(frames)
    print(f"\n================ USB CDC 500 Hz TEST REPORT ({port}) ================")
    print(f"  Valid frames received : {n} in {args.duration:.2f} s  (avg rate = {n / args.duration:.2f} Hz)")
    print(f"  CRC-16 errors         : {crc_bad}")
    if n < 20:
        print("  [FAIL] Too few valid frames received! Check firmware ARM_USB_CDC_TEST_ENABLE and USB cable.")
        return 1

    seqs = np.array([f[0] for f in frames], dtype=np.int64)
    ticks = np.array([f[1] for f in frames], dtype=np.int64)
    ch0 = np.array([f[2] for f in frames], dtype=np.float64)
    ch1 = np.array([f[3] for f in frames], dtype=np.float64)
    tx_busy_start, tx_busy_end = int(round(frames[0][4])), int(round(frames[-1][4]))
    rx_after = int(round(frames[-1][5]))
    last_cmd = int(round(frames[-1][6]))

    dseq = np.diff(seqs)
    dropped = int(np.sum(np.maximum(0, dseq - 1)))
    dt_us = np.diff(ticks)
    dt_us = dt_us[(dt_us > 0) & (dt_us < 100000)]

    print(f"  Seq span / dropped    : {seqs[0]} -> {seqs[-1]}  |  dropped = {dropped}")
    print(f"  USB TX busy delta     : {tx_busy_end - tx_busy_start}")
    print(f"  DWT dt_us             : mean={np.mean(dt_us):.1f} us, std={np.std(dt_us):.1f} us, "
          f"min={np.min(dt_us)} us, max={np.max(dt_us)} us, p99={np.percentile(dt_us, 99):.1f} us")
    rx_ok = (rx_before is not None) and (rx_after > rx_before) and (last_cmd == ord("G"))
    print(f"  Bidirectional RX test : rx_pkts {rx_before} -> {rx_after}, last_byte=0x{last_cmd:02X} ({'PASS' if rx_ok else 'FAIL'})")

    # FFT verification on synthetic ch0 = sin(2pi*5t) + 0.5*sin(2pi*37t) + 0.25*sin(2pi*83t)
    fs = 1e6 / float(np.mean(dt_us))
    win = np.hanning(len(ch0))
    spec = np.abs(np.fft.rfft(ch0 * win)) * 2.0 / np.sum(win)
    freqs = np.fft.rfftfreq(len(ch0), d=1.0 / fs)
    print(f"\n--- Synthetic Multi-Tone FFT Verification (fs = {fs:.2f} Hz, Nyquist = {fs/2:.1f} Hz) ---")
    fft_ok = True
    for target_f, target_a in [(5.0, 1.00), (37.0, 0.50), (83.0, 0.25)]:
        mask = (freqs >= target_f - 2.0) & (freqs <= target_f + 2.0)
        pk_i = np.argmax(spec[mask])
        pk_f = float(freqs[mask][pk_i])
        pk_a = float(spec[mask][pk_i])
        ok_tone = abs(pk_f - target_f) < 0.5 and abs(pk_a - target_a) < 0.05
        fft_ok = fft_ok and ok_tone
        print(f"  Expected {target_f:5.1f} Hz (amp {target_a:.2f}) -> Measured {pk_f:5.2f} Hz (amp {pk_a:.3f})  [{'PASS' if ok_tone else 'FAIL'}]")

    # Also check ch1 13.3 Hz tone
    spec1 = np.abs(np.fft.rfft(ch1 * win)) * 2.0 / np.sum(win)
    m1 = (freqs >= 11.0) & (freqs <= 15.5)
    f1 = float(freqs[m1][np.argmax(spec1[m1])])
    a1 = float(np.max(spec1[m1]))
    print(f"  Expected  13.3 Hz (amp 1.00) -> Measured {f1:5.2f} Hz (amp {a1:.3f})  [{'PASS' if abs(f1-13.3)<0.5 else 'FAIL'}]")

    all_pass = (dropped == 0) and (crc_bad == 0) and rx_ok and fft_ok and (abs(fs - 500.0) < 5.0)
    print(f"\n================ OVERALL RESULT: {'PASS (USB CDC 500Hz READY!)' if all_pass else 'CHECK WARNINGS ABOVE'} ================")
    return 0 if all_pass else 2


if __name__ == "__main__":
    raise SystemExit(main())
