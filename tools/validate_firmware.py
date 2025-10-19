#!/usr/bin/env python3
"""End-to-end firmware validator for the Nano 33 BLE Sense feature stream.

This script opens the serial port, disables JSON debug, optionally sets the
fusion mode / sea-level pressure, and validates a stream of binary packets.

Usage:
    python tools/validate_firmware.py --port COM5 --count 20 --mode WALK

Requirements:
    pip install pyserial
"""

from __future__ import annotations

import argparse
import statistics
import struct
import sys
import time
from dataclasses import asdict
from typing import Iterable, List, Tuple

import serial  # type: ignore

from packet_decode import STRUCT_V2, EdgePacket

PACKET_SIZE = STRUCT_V2.size  # 84 bytes
FLAGS_CLAP = 0x10


def send_command(ser: serial.Serial, cmd: str, expect_json: bool = True) -> str:
    """Send ASCII command and optionally return the ack line."""
    ser.write((cmd + "\n").encode("ascii"))
    ser.flush()
    if not expect_json:
        return ""
    try:
        line = ser.readline().decode("utf-8", errors="replace").strip()
    except Exception:
        return ""
    return line


def acquire_packets(
    ser: serial.Serial,
    count: int,
    timeout: float,
) -> List[EdgePacket]:
    buf = bytearray()
    packets: List[EdgePacket] = []
    start = time.perf_counter()
    while count == 0 or len(packets) < count:
        chunk = ser.read(PACKET_SIZE - len(buf) if len(buf) < PACKET_SIZE else ser.in_waiting or PACKET_SIZE)
        if chunk:
            buf.extend(chunk)
        else:
            if time.perf_counter() - start > timeout:
                raise TimeoutError("Timed out waiting for packets")
            continue
        while len(buf) >= PACKET_SIZE:
            raw = bytes(buf[:PACKET_SIZE])
            del buf[:PACKET_SIZE]
            try:
                pkt = EdgePacket.from_bytes(raw)
            except struct.error:
                continue  # resync
            packets.append(pkt)
            if count and len(packets) >= count:
                return packets
            start = time.perf_counter()  # reset timeout after successful packet
    return packets


def validate_packets(packets: Iterable[EdgePacket]) -> Tuple[bool, List[str]]:
    issues: List[str] = []
    ms_prev = None
    step_prev = None
    for idx, pkt in enumerate(packets):
        if pkt.scene_id == 0xFE:  # control acknowledgement packet
            continue
        if ms_prev is not None and pkt.ms <= ms_prev:
            issues.append(f"[{idx}] uptime not increasing: {pkt.ms} <= {ms_prev}")
        ms_prev = pkt.ms

        if not (0 <= pkt.flags <= 0x1F):
            issues.append(f"[{idx}] flags out of range: {pkt.flags}")

        # Dew point sentinel alignment
        if pkt.rh_centi == 0xFFFF:
            if pkt.dew_centi != -32768:
                issues.append(f"[{idx}] dew_centi should be sentinel when RH invalid")
        else:
            dew_c = pkt.dew_centi / 100.0
            temp_c = pkt.t_centi / 100.0
            if dew_c > temp_c + 5.0:
                issues.append(f"[{idx}] dew point {dew_c:.2f} exceeds temp {temp_c:.2f}")

        if not (-32768 <= pkt.alt_dm <= 200000):
            issues.append(f"[{idx}] altitude {pkt.alt_dm} dm out of expected bounds")

        if step_prev is not None:
            # allow wrap-around
            if pkt.step_count < step_prev and not (step_prev > 60000 and pkt.step_count < 1000):
                issues.append(f"[{idx}] step counter not monotonic: {pkt.step_count} < {step_prev}")
        step_prev = pkt.step_count

        if len(pkt.mfcc) != 13:
            issues.append(f"[{idx}] MFCC length expected 13, got {len(pkt.mfcc)}")
    return (len(issues) == 0, issues)


def summarize(packets: List[EdgePacket]) -> None:
    temps = [pkt.t_centi / 100.0 for pkt in packets if pkt.scene_id != 0xFE and pkt.t_centi != -32768]
    humid = [pkt.rh_centi / 100.0 for pkt in packets if pkt.scene_id != 0xFE and pkt.rh_centi != 0xFFFF]
    alts = [pkt.alt_dm / 10.0 for pkt in packets if pkt.scene_id != 0xFE]
    snds = [pkt.snd_rms for pkt in packets if pkt.scene_id != 0xFE]
    flags = [pkt.flags for pkt in packets if pkt.scene_id != 0xFE]

    def stat_line(name: str, values: List[float]) -> str:
        if not values:
            return f"{name}: n=0"
        return (
            f"{name}: n={len(values)}, min={min(values):.2f}, max={max(values):.2f}, "
            f"mean={statistics.fmean(values):.2f}"
        )

    print("Summary of captured packets:")
    print(stat_line("Temperature (C)", temps))
    print(stat_line("Humidity (%)", humid))
    print(stat_line("Altitude (m)", alts))
    print(stat_line("Audio RMS", snds))
    print(f"Flags seen: {sorted(set(flags))}")


def parse_args(argv: Iterable[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Validate Nano 33 BLE Sense fusion stream")
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--count", type=int, default=50, help="Packets to capture (0 = infinite)")
    parser.add_argument("--mode", choices=["WEATHER", "WALK", "DRIVE", "OUTDOOR"], default=None)
    parser.add_argument("--sea", type=float, default=None, help="Sea-level pressure (hPa)")
    parser.add_argument("--timeout", type=float, default=5.0, help="Read timeout per packet (s)")
    parser.add_argument("--no_setup", action="store_true", help="Skip sending CLI commands")
    return parser.parse_args(argv)


def main(argv: Iterable[str] | None = None) -> int:
    args = parse_args(argv)

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.5)
    except serial.SerialException as exc:
        print(f"Failed to open serial port: {exc}", file=sys.stderr)
        return 2

    with ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        if not args.no_setup:
            send_command(ser, "DBG 0")
            if args.mode:
                send_command(ser, f"MODE {args.mode}")
            if args.sea:
                send_command(ser, f"P0 {args.sea:.1f}")
            # Consume any acknowledgements then flush to start clean
            time.sleep(0.2)
            ser.reset_input_buffer()

        print(f"Capturing {args.count or 'unbounded'} packets...")
        try:
            packets = acquire_packets(ser, args.count, timeout=args.timeout)
        except TimeoutError as exc:
            print(f"Timeout: {exc}", file=sys.stderr)
            return 1

    ok, issues = validate_packets(packets)
    summarize(packets)

    if not ok:
        print("Validation issues detected:")
        for issue in issues:
            print(f"  - {issue}")
        return 1

    print("Validation PASS: sensor stream looks healthy.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
