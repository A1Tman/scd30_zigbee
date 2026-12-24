#!/usr/bin/env python3
"""Package the built firmware as a Zigbee update for Home Assistant (ZHA).

Run in the ESP-IDF environment after `idf.py build`:

    python tools/make_ota.py --notes "What changed"

Writes the update file and an index.json to build/ota. Copy both to the folder
that ZHA's `zigpy_local` provider points at (see README).
"""

import argparse
import hashlib
import json
import pathlib
import re
import struct
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
PUBLIC_KEY = ROOT / "tools" / "ota_signing_pubkey.pem"
PROJECT_NAME = "SCD30_ZIGBEE"

# Keep in sync with main/components/zigbee_ota/zigbee_ota.h
MANUFACTURER_CODE = 0x131B
IMAGE_TYPE = 0x5C30

# As reported by the device (zigbee_handler.h)
MANUFACTURER_NAME = "ESPRESSIF"
MODEL_NAME = "esp32c6"

OTA_FILE_ID = 0x0BEEF11E
OTA_HEADER = struct.Struct("<IHHHHHIH32sI")
APP_DESC_OFFSET = 32
APP_DESC_MAGIC = 0xABCD5432


def app_description(image: bytes) -> tuple[str, str]:
    """Return project name and version from an ESP-IDF app image."""
    if struct.unpack_from("<I", image, APP_DESC_OFFSET)[0] != APP_DESC_MAGIC:
        sys.exit("This is not an ESP-IDF app image")
    version, name = struct.unpack_from("<32s32s", image, APP_DESC_OFFSET + 16)
    return tuple(field.split(b"\0")[0].decode() for field in (name, version))


def file_version(version: str) -> int:
    """Same rule as ota_version_from_string() in the firmware."""
    match = re.fullmatch(r"(\d{1,3})\.(\d{1,3})\.(\d{1,3})", version)
    if not match or any(int(part) > 255 for part in match.groups()):
        sys.exit(f"PROJECT_VER must be major.minor.patch with numbers up to 255, not {version!r}")
    major, minor, patch = map(int, match.groups())
    return major << 16 | minor << 8 | patch


def check_signature(path: pathlib.Path) -> None:
    result = subprocess.run(
        [sys.executable, "-m", "espsecure", "verify_signature", "--version", "2",
         "--keyfile", str(PUBLIC_KEY), str(path)],
        capture_output=True, text=True)
    if result.returncode != 0:
        print(result.stdout + result.stderr, file=sys.stderr)
        sys.exit(f"The image is not signed with the key matching {PUBLIC_KEY.name}; the device would refuse it")


def build_ota_file(image: bytes, version: int, label: str) -> bytes:
    element = struct.pack("<HI", 0x0000, len(image)) + image
    header = OTA_HEADER.pack(
        OTA_FILE_ID, 0x0100, OTA_HEADER.size, 0, MANUFACTURER_CODE, IMAGE_TYPE, version,
        0x0002, label.encode()[:32], OTA_HEADER.size + len(element))
    return header + element


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--image", type=pathlib.Path, default=ROOT / "build" / f"{PROJECT_NAME}.bin")
    parser.add_argument("--out", type=pathlib.Path, default=ROOT / "build" / "ota")
    parser.add_argument("--notes", default="", help="Release notes shown in Home Assistant")
    args = parser.parse_args()

    image = args.image.read_bytes()
    name, version = app_description(image)
    if name != PROJECT_NAME:
        sys.exit(f"The image is for project {name!r}, not {PROJECT_NAME!r}")
    check_signature(args.image)

    number = file_version(version)
    data = build_ota_file(image, number, f"SCD30 sensor {version}")
    filename = f"scd30_zigbee-{version}.ota"
    entry = {
        "path": filename,
        "file_version": number,
        "file_size": len(data),
        "image_type": IMAGE_TYPE,
        "manufacturer_id": MANUFACTURER_CODE,
        "manufacturer_names": [MANUFACTURER_NAME],
        "model_names": [MODEL_NAME],
        "checksum": "sha3-256:" + hashlib.sha3_256(data).hexdigest(),
    }
    if args.notes:
        entry["changelog"] = f"Version {version}: {args.notes}"

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / filename).write_bytes(data)
    (args.out / "index.json").write_text(json.dumps({"firmwares": [entry]}, indent=2) + "\n", encoding="utf-8")
    print(f"Version {version} (0x{number:08x}), {len(data)} bytes, signature OK")
    print(f"Copy to Home Assistant: {args.out / filename} and {args.out / 'index.json'}")


if __name__ == "__main__":
    main()
