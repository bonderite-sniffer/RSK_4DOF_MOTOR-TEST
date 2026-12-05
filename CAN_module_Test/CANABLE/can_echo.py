#!/usr/bin/env python3
"""can_echo.py - CANable responder for the MCP2515 / TJA1051 module test (CAN_module_Test/stm32code).

What it does (1 Mbit/s):
  * every request frame from the STM is checked (ID, DLC, payload pattern) and answered with an echo:
        std request 0x1pk        -> response 0x5pk,         same DLC, every byte inverted
        ext request 0x01ABC0pk   -> response 0x11ABC0pk,    same DLC, every byte inverted
    (p = path 0 MCP1 / 1 MCP2 / 2 TJA, k = test case 0..7)
  * every --beacon-ms it sends two beacons so the STM can test its RX path on its own and knows how
    many of its requests really arrived here:
        0x7E0 [seq, valid requests from path0, path1, path2]   (u16 little endian)
        0x7E1 [bad requests from path0, path1, path2, 0, 0]
  * prints a per-path table every --report seconds (direction STM -> CANable).
    The STM prints the other half (direction CANable -> STM) on its USB/UART port; add
    --stm-port COMx to show those lines here too.

Usage:
    python can_echo.py -p COM9                       # CANable with slcan firmware
    python can_echo.py --iface gs_usb -p 0           # CANable with candleLight firmware
    python can_echo.py -p COM9 --stm-port COM8       # also show the STM report
    python can_echo.py -p COM9 --log run1.txt        # also save everything to a file

Keep the constants below in sync with stm32code/Inc/can_test.h.
"""
from __future__ import annotations

import argparse
import struct
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Optional

import can

REQ_STD_BASE = 0x100
REQ_EXT_BASE = 0x01ABC000
RESP_STD_ADD = 0x400
RESP_EXT_BIT = 0x10000000
BEACON_ID = 0x7E0
BEACON2_ID = 0x7E1
PATHS = ("MCP1", "MCP2", "TJA")
NUM_CASES = 8
CASE_NAMES = ("0x55", "0xAA", "0x00", "0xFF", "dlc0", "count", "ext-prng", "ext-walk")


# ----------------------------------------------------------------------------- payload (same as can_test.c)
def make_request(path: int, k: int, s: int) -> tuple[int, bool, bytes]:
    """Exactly what ct_make_request() in can_test.c builds."""
    s &= 0xFFFF
    ext = k >= 6
    arb = (REQ_EXT_BASE if ext else REQ_STD_BASE) | (path << 4) | k
    if k <= 3:
        data = bytes([(0x55, 0xAA, 0x00, 0xFF)[k]] * 8)
    elif k == 4:
        data = b""
    elif k == 5:
        data = bytes(((s + i) & 0xFF) for i in range(1 + (s % 8)))
    elif k == 6:
        x = (s * 2654435761 + 1) & 0xFFFFFFFF
        out = [s & 0xFF, s >> 8]
        for _ in range(6):
            x ^= (x << 13) & 0xFFFFFFFF
            x ^= x >> 17
            x ^= (x << 5) & 0xFFFFFFFF
            out.append(x & 0xFF)
        data = bytes(out)
    else:
        data = bytes((1 << ((s + i) % 8)) for i in range(8))
    return arb, ext, data


def parse_request(msg: can.Message) -> Optional[tuple[int, int]]:
    """(path, case) if msg is a test request, else None."""
    arb = msg.arbitration_id
    if not msg.is_extended_id and (arb & 0x700) == REQ_STD_BASE:
        return (arb >> 4) & 0xF, arb & 0xF
    if msg.is_extended_id and (arb & 0x1FFFFF00) == REQ_EXT_BASE:
        return (arb >> 4) & 0xF, arb & 0xF
    return None


def verify(path: int, k: int, msg: can.Message) -> tuple[bool, str, Optional[int]]:
    """Check a request against the generator. Returns (ok, reason, seq if known)."""
    d = bytes(msg.data[:msg.dlc])
    if k >= NUM_CASES:
        return False, f"case {k} unknown", None
    if msg.is_extended_id != (k >= 6):
        return False, "std/ext flag wrong", None
    if k <= 3:
        exp = make_request(path, k, 0)[2]
        return d == exp, ("" if d == exp else f"pattern {d.hex()} != {exp.hex()}"), None
    if k == 4:
        return len(d) == 0, ("" if not d else f"DLC {len(d)} != 0"), None
    if len(d) == 0:
        return False, "DLC 0", None
    if k == 5:
        s = d[0]
        exp = make_request(path, 5, s)[2]
        return d == exp, ("" if d == exp else f"counter {d.hex()} != {exp.hex()}"), None
    if len(d) != 8:
        return False, f"DLC {len(d)} != 8", None
    if k == 6:
        s = d[0] | (d[1] << 8)
        exp = make_request(path, 6, s)[2]
        return d == exp, ("" if d == exp else f"prng {d.hex()} != {exp.hex()}"), s
    # k == 7 walking bit: d[0] gives the start position
    if d[0] == 0 or (d[0] & (d[0] - 1)):
        return False, f"walk start {d[0]:02x} not a single bit", None
    shift = d[0].bit_length() - 1
    exp = make_request(path, 7, shift)[2]
    return d == exp, ("" if d == exp else f"walk {d.hex()} != {exp.hex()}"), None


# ----------------------------------------------------------------------------- stats
@dataclass
class PathStats:
    valid: int = 0           # requests that passed verify()
    bad: int = 0             # requests with a wrong payload
    resp_ok: int = 0         # echoes sent
    resp_err: int = 0        # echo send() raised
    case_hits: list = field(default_factory=lambda: [0] * NUM_CASES)
    seq6_last: Optional[int] = None
    seq6_missing: int = 0    # case-6 frames that never arrived (seq gap / 8)
    last_rx: float = 0.0
    last_bad: str = ""
    prev_valid: int = 0
    prev_bad: int = 0
    prev_resp_err: int = 0
    prev_missing: int = 0


class Logger:
    def __init__(self, path: Optional[str]):
        self.f = open(path, "a", encoding="utf-8") if path else None
        self.lock = threading.Lock()

    def __call__(self, line: str = "") -> None:
        with self.lock:
            print(line, flush=True)
            if self.f:
                self.f.write(line + "\n")
                self.f.flush()


# ----------------------------------------------------------------------------- bus
def open_bus(iface: str, channel: str, bitrate: int) -> can.BusABC:
    if iface == "slcan":
        return can.Bus(interface="slcan", channel=channel, bitrate=bitrate, sleep_after_open=2)
    if iface == "gs_usb":
        idx = int(channel) if channel.isdigit() else 0
        return can.Bus(interface="gs_usb", channel=idx, index=idx, bitrate=bitrate)
    return can.Bus(interface=iface, channel=channel, bitrate=bitrate)


def stm_reader(port: str, log: Logger, stop: threading.Event) -> None:
    """Print the STM's text report (USB CDC or UART) prefixed with [STM]."""
    try:
        import serial  # pyserial
    except ImportError:
        log("[STM] pyserial tidak terpasang: pip install pyserial")
        return
    try:
        ser = serial.Serial(port, 115200, timeout=0.2)
    except Exception as e:  # noqa: BLE001
        log(f"[STM] tidak bisa membuka {port}: {e}")
        return
    buf = b""
    while not stop.is_set():
        try:
            buf += ser.read(512)
        except Exception as e:  # noqa: BLE001
            log(f"[STM] read error: {e}")
            break
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            txt = line.decode("ascii", "replace").rstrip("\r")
            if txt:
                log(f"[STM] {txt}")
    ser.close()


# ----------------------------------------------------------------------------- main
def main() -> int:
    ap = argparse.ArgumentParser(description="CANable echo responder for the MCP2515/TJA1051 module test")
    ap.add_argument("--iface", default="slcan", help="slcan (default), gs_usb, or any python-can interface")
    ap.add_argument("-p", "--port", default="COM9", help="CANable COM port (slcan) or device index (gs_usb)")
    ap.add_argument("--bitrate", type=int, default=1_000_000)
    ap.add_argument("--beacon-ms", type=float, default=50.0, help="beacon period, 0 = no beacon")
    ap.add_argument("--report", type=float, default=1.0, help="report period in s")
    ap.add_argument("--stm-port", default=None, help="STM USB-CDC/UART COM port, to show its report here")
    ap.add_argument("--log", default=None, help="append everything to this text file")
    ap.add_argument("--verbose", action="store_true", help="print every bad / unknown frame")
    args = ap.parse_args()

    log = Logger(args.log)
    log(f"# can_echo  {time.strftime('%Y-%m-%d %H:%M:%S')}  iface={args.iface} port={args.port} "
        f"bitrate={args.bitrate}")
    try:
        bus = open_bus(args.iface, args.port, args.bitrate)
    except Exception as e:  # noqa: BLE001
        log(f"Tidak bisa membuka CANable: {e}")
        return 1

    stop = threading.Event()
    if args.stm_port:
        threading.Thread(target=stm_reader, args=(args.stm_port, log, stop), daemon=True).start()

    st = [PathStats() for _ in PATHS]
    other_rx = err_frames = beacon_sent = beacon_err = 0
    prev_other = prev_err_frames = prev_beacon_err = 0
    beacon_seq = 0
    t0 = time.monotonic()
    next_beacon = t0
    next_report = t0 + args.report
    log("Menunggu frame dari STM ... (Ctrl+C untuk berhenti)")

    try:
        while True:
            msg = bus.recv(timeout=0.002)
            now = time.monotonic()
            if msg is not None and getattr(msg, "is_rx", True):
                if msg.is_error_frame:
                    err_frames += 1
                    if args.verbose:
                        log(f"  error frame: {msg}")
                else:
                    pk = parse_request(msg)
                    if pk is None or pk[0] >= len(PATHS):
                        other_rx += 1
                        if args.verbose and msg.arbitration_id not in (BEACON_ID, BEACON2_ID):
                            log(f"  frame lain: {msg}")
                    else:
                        path, k = pk
                        s = st[path]
                        s.last_rx = now
                        ok, why, seq = verify(path, k, msg)
                        if ok:
                            s.valid += 1
                            if k < NUM_CASES:
                                s.case_hits[k] += 1
                            if seq is not None:
                                if s.seq6_last is not None:
                                    gap = (seq - s.seq6_last) & 0xFFFF
                                    if 8 < gap < 0x8000:
                                        s.seq6_missing += gap // 8 - 1
                                s.seq6_last = seq
                        else:
                            s.bad += 1
                            s.last_bad = f"case {k}: {why}"
                            if args.verbose:
                                log(f"  {PATHS[path]} request rusak: {why}  ({msg})")
                        # echo it anyway (inverted), so the STM can judge its RX side too
                        arb = msg.arbitration_id | RESP_EXT_BIT if msg.is_extended_id \
                            else msg.arbitration_id + RESP_STD_ADD
                        data = bytes((~b) & 0xFF for b in msg.data[:msg.dlc])
                        try:
                            bus.send(can.Message(arbitration_id=arb, is_extended_id=msg.is_extended_id,
                                                 data=data, dlc=msg.dlc), timeout=0.05)
                            s.resp_ok += 1
                        except can.CanError:
                            s.resp_err += 1

            if args.beacon_ms > 0 and now >= next_beacon:
                next_beacon = now + args.beacon_ms / 1000.0
                beacon_seq = (beacon_seq + 1) & 0xFFFF
                b1 = struct.pack("<4H", beacon_seq, *[x.valid & 0xFFFF for x in st])
                b2 = struct.pack("<3H2B", *[x.bad & 0xFFFF for x in st], 0, 0)
                try:
                    bus.send(can.Message(arbitration_id=BEACON_ID, is_extended_id=False, data=b1), timeout=0.05)
                    bus.send(can.Message(arbitration_id=BEACON2_ID, is_extended_id=False, data=b2), timeout=0.05)
                    beacon_sent += 2
                except can.CanError:
                    beacon_err += 1

            if now >= next_report:
                dt = now - next_report + args.report
                next_report = now + args.report
                log("")
                log(f"----- CANable  t={now - t0:7.1f}s  (STM -> CANable, jendela {dt:.1f}s) -----")
                log("path   req/s  valid   bad  missing  echoErr  last-seen  cases 0..7")
                for i, s in enumerate(st):
                    dv, db = s.valid - s.prev_valid, s.bad - s.prev_bad
                    de, dm = s.resp_err - s.prev_resp_err, s.seq6_missing - s.prev_missing
                    s.prev_valid, s.prev_bad, s.prev_resp_err, s.prev_missing = s.valid, s.bad, s.resp_err, s.seq6_missing
                    age = f"{now - s.last_rx:6.1f}s" if s.last_rx else " never"
                    log(f"{PATHS[i]:<5} {(dv + db) / dt:6.1f} {dv:6d} {db:5d} {dm:8d} {de:8d}  {age:>9}  "
                        f"{' '.join(str(c) for c in s.case_hits)}")
                    if dv + db == 0:
                        verdict = ("belum pernah ada frame dari jalur ini" if not s.last_rx
                                   else "BERHENTI: tidak ada frame di jendela ini")
                    elif db:
                        verdict = f"PAYLOAD RUSAK ({s.last_bad})"
                    elif de:
                        verdict = "echo gagal dikirim (CANable tidak dapat ACK -> RX STM mati?)"
                    elif dm:
                        verdict = f"STM->CANable OK tapi ~{dm * 8} frame hilang"
                    else:
                        verdict = "STM->CANable OK"
                    log(f"   >> {PATHS[i]}: {verdict}")
                dother, derr, dbe = other_rx - prev_other, err_frames - prev_err_frames, beacon_err - prev_beacon_err
                prev_other, prev_err_frames, prev_beacon_err = other_rx, err_frames, beacon_err
                log(f"beacon terkirim {beacon_sent} (gagal {dbe} di jendela ini) | error frame {derr} | "
                    f"frame lain {dother}")
                if dbe:
                    log("   >> beacon gagal: tidak ada node yang ACK frame CANable (semua RX STM mati / "
                        "STM belum jalan / bitrate beda)")
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        log("")
        log("===== TOTAL (STM -> CANable) =====")
        for i, s in enumerate(st):
            log(f"{PATHS[i]:<5} valid {s.valid}  bad {s.bad}  missing~{s.seq6_missing * 8}  "
                f"echo sent {s.resp_ok}  echo err {s.resp_err}  last bad: {s.last_bad or '-'}")
        log(f"error frames {err_frames}  other frames {other_rx}  beacons {beacon_sent} (err {beacon_err})")
        bus.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
