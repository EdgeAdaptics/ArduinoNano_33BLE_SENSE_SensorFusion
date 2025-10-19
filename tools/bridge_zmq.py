#!/usr/bin/env python3
"""ZeroMQ bridge: publishes decoded packets from the Nano over ZMQ.

Requires: pip install pyserial pyzmq

Usage:
  python tools/bridge_zmq.py --port COM5 --bind tcp://127.0.0.1:5555

Subscribers can connect to the given endpoint and receive one JSON line per
packet (UTF-8 text frames).
"""

import argparse
import json
import time
import zmq

from packet_decode import STRUCT_V2, EdgePacket
import serial  # type: ignore


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Publish sensor packets via ZeroMQ PUB")
    p.add_argument("--port", required=True, help="Serial port e.g. COM5 or /dev/ttyACM0")
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--bind", default="tcp://127.0.0.1:5555", help="ZMQ bind endpoint")
    p.add_argument("--topic", default="sensors", help="ZMQ topic prefix")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    ctx = zmq.Context.instance()
    pub = ctx.socket(zmq.PUB)
    pub.bind(args.bind)

    ser = serial.Serial(args.port, args.baud, timeout=2)
    try:
        while True:
            data = ser.read(STRUCT_V2.size)
            if not data:
                continue
            if len(data) != STRUCT_V2.size:
                # attempt re-sync by skipping a byte
                ser.read(1)
                continue
            pkt = EdgePacket.from_bytes(data)
            pub.send_multipart([args.topic.encode("utf-8"), json.dumps(pkt.__dict__).encode("utf-8")])
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        pub.close()
        ctx.term()


if __name__ == "__main__":
    main()

