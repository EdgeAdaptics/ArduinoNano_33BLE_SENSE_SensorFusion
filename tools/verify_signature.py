#!/usr/bin/env python3
"""Verify signed firmware manifests produced by sign_firmware.py."""

import argparse
import base64
import json
from pathlib import Path

try:
    from nacl import encoding, exceptions, signing
except ImportError as exc:  # pragma: no cover - dependency missing
    raise SystemExit("PyNaCl is required: pip install pynacl") from exc


def load_manifest(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def verify(bin_path: Path, manifest_path: Path, pub_path: Path | None) -> None:
    manifest = load_manifest(manifest_path)
    firmware = bin_path.read_bytes()
    expected_digest = manifest.get("sha256")
    from hashlib import sha256

    actual_digest = sha256(firmware).hexdigest()
    if actual_digest != expected_digest:
        raise SystemExit("Hash mismatch: firmware may be tampered")

    signature = base64.b64decode(manifest["signature"])
    public_hex = Path(pub_path).read_text().strip() if pub_path else manifest["public_key"]
    verify_key = signing.VerifyKey(public_hex, encoder=encoding.HexEncoder)

    try:
        verify_key.verify(firmware, signature)
    except exceptions.BadSignatureError as exc:  # pragma: no cover - verification failure
        raise SystemExit("Signature verification failed") from exc


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Verify firmware signature")
    parser.add_argument("--bin", required=True, help="Firmware binary path")
    parser.add_argument("--manifest", required=True, help="Signature manifest JSON")
    parser.add_argument("--pub", help="Optional public key file (hex)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bin_path = Path(args.bin)
    manifest_path = Path(args.manifest)
    if not bin_path.exists():
        raise SystemExit(f"Firmware binary not found: {bin_path}")
    if not manifest_path.exists():
        raise SystemExit(f"Manifest not found: {manifest_path}")
    verify(bin_path, manifest_path, Path(args.pub) if args.pub else None)
    print("Signature OK")


if __name__ == "__main__":
    main()

