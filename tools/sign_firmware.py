#!/usr/bin/env python3
"""Sign compiled firmware binaries for distribution.

This helper uses Ed25519 signatures (PyNaCl) to produce a JSON manifest
containing the signature, public key, and hash. The private key must remain
secure and should be provided as a 64-character hex string in a file.

Example:
  python tools/sign_firmware.py --bin .pio/build/nano33ble/firmware.bin \
      --key secrets/ed25519_sk.hex
"""

import argparse
import base64
import hashlib
import json
import time
from pathlib import Path

try:
    from nacl import encoding, signing
except ImportError as exc:  # pragma: no cover - dependency missing
    raise SystemExit("PyNaCl is required: pip install pynacl") from exc


def load_signing_key(path: Path) -> signing.SigningKey:
    raw = path.read_text(encoding="utf-8").strip()
    if not raw:
        raise SystemExit(f"Signing key file {path} is empty")
    try:
        return signing.SigningKey(raw, encoder=encoding.HexEncoder)
    except Exception as exc:  # pragma: no cover - validation error
        raise SystemExit("Signing key must be a 64-character hex string") from exc


def sign_firmware(bin_path: Path, key_path: Path, out_path: Path) -> Path:
    signing_key = load_signing_key(key_path)
    firmware = bin_path.read_bytes()
    digest = hashlib.sha256(firmware).hexdigest()
    signature = signing_key.sign(firmware).signature
    manifest = {
        "firmware": bin_path.name,
        "size": len(firmware),
        "sha256": digest,
        "signature": base64.b64encode(signature).decode("ascii"),
        "public_key": signing_key.verify_key.encode(encoder=encoding.HexEncoder).decode("ascii"),
        "timestamp": int(time.time()),
        "algorithm": "ed25519",
    }
    out_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Sign a firmware binary")
    parser.add_argument("--bin", required=True, help="Path to firmware binary (.bin)")
    parser.add_argument("--key", required=True, help="Path to Ed25519 private key (hex)")
    parser.add_argument(
        "--out",
        help="Optional output path for signature manifest",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bin_path = Path(args.bin)
    key_path = Path(args.key)
    out_path = Path(args.out) if args.out else bin_path.with_suffix(bin_path.suffix + ".sig.json")
    if not bin_path.exists():
        raise SystemExit(f"Firmware binary not found: {bin_path}")
    if not key_path.exists():
        raise SystemExit(f"Signing key not found: {key_path}")
    sig_path = sign_firmware(bin_path, key_path, out_path)
    print(f"Signature written to {sig_path}")


if __name__ == "__main__":
    main()

