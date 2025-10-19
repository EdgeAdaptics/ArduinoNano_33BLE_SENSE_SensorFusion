#!/usr/bin/env python3
"""Decode EdgePacketV2 records from the Nano 33 BLE Sense firmware."""

import argparse
import json
import struct
import sys
from dataclasses import asdict, dataclass
from typing import BinaryIO, Iterable, Optional

STRUCT_V2 = struct.Struct("<I H B B B h H H H H H 8H B B H H H H H h h h h B 13h")


@dataclass
class EdgePacket:
    ms: int
    lux50: int
    r: int
    g: int
    b: int
    t_centi: int
    rh_centi: int
    p_dec: int
    imu_rms1k: int
    snd_rms: int
    zcr: int
    bands: tuple[int, ...]
    scene_id: int
    flags: int
    spec_cent_hz: int
    spec_flat_u16: int
    rolloff_hz: int
    step_count: int
    cct_k: int
    dew_centi: int
    pitch_centi: int
    roll_centi: int
    alt_dm: int
    activity_id: int
    mfcc: tuple[int, ...]

    @classmethod
    def from_bytes(cls, data: bytes) -> "EdgePacket":
        if len(data) != STRUCT_V2.size:
            raise ValueError(f"Expected {STRUCT_V2.size} bytes, got {len(data)}")
        v = STRUCT_V2.unpack(data)
        bands = tuple(v[11:19])
        mfcc_vals = tuple(v[31:44])
        return cls(
            ms=v[0], lux50=v[1], r=v[2], g=v[3], b=v[4],
            t_centi=v[5], rh_centi=v[6], p_dec=v[7],
            imu_rms1k=v[8], snd_rms=v[9], zcr=v[10],
            bands=bands,
            scene_id=v[19], flags=v[20],
            spec_cent_hz=v[21], spec_flat_u16=v[22], rolloff_hz=v[23],
            step_count=v[24], cct_k=v[25], dew_centi=v[26],
            pitch_centi=v[27], roll_centi=v[28], alt_dm=v[29], activity_id=v[30],
            mfcc=mfcc_vals,
        )


def iter_packets(stream: BinaryIO) -> Iterable[EdgePacket]:
    buffer = bytearray()
    while True:
        chunk = stream.read(128)
        if chunk:
            buffer.extend(chunk)
        if not buffer:
            continue
        while len(buffer) >= STRUCT_V2.size:
            candidate = bytes(memoryview(buffer)[:STRUCT_V2.size])
            try:
                pkt = EdgePacket.from_bytes(candidate)
            except struct.error:
                del buffer[0]
                continue
            else:
                del buffer[:STRUCT_V2.size]
                yield pkt
        while buffer and buffer[0] in b'{}"':
            del buffer[0]

def open_serial(port: str, baud: int):  # pragma: no cover
    try:
        import serial
    except ImportError as exc:
        raise SystemExit("pyserial is required for --port usage") from exc
    ser = serial.Serial(port=port, baudrate=baud, timeout=2)
    return ser


def run(port: Optional[str], baud: int, count: Optional[int], infile: Optional[str]):
    if port:
        stream = open_serial(port, baud)
    elif infile:
        stream = open(infile, "rb")
    else:
        stream = sys.stdin.buffer

    emitted = 0
    try:
        for packet in iter_packets(stream):
            print(json.dumps(asdict(packet)))
            emitted += 1
            if count is not None and emitted >= count:
                break
    finally:
        if stream not in (sys.stdin, sys.stdin.buffer):
            stream.close()


def parse_args(argv: Optional[Iterable[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Decode EdgePacket binary stream")
    parser.add_argument("--port", help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument(
        "--count", type=int, default=None, help="Stop after reading COUNT packets"
    )
    parser.add_argument("--infile", help="Binary file containing packets")
    return parser.parse_args(argv)


def main() -> None:
    args = parse_args()
    run(args.port, args.baud, args.count, args.infile)


if __name__ == "__main__":
    main()
