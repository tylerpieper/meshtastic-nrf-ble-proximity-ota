#!/usr/bin/env python3
"""
Stage Meshtastic nRF52 *-ota.zip packages and recovery *.cfg profiles into a
LittleFS fwstore partition image (and optionally flash it to the host ESP32-S3).
"""

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

BOARD_MAP = [
    ("seeed_wio_tracker_l1_pro_1w", 144, "Wio Tracker L1", "7.3.0"),
    ("seeed_wio_tracker_l1_eink", 100, "Wio Tracker L1", "7.3.0"),
    ("seeed_wio_tracker_l1", 99, "Wio Tracker L1", "7.3.0"),
    ("rak3401", 117, "RAK3401", "7.3.0"),
    ("heltec-mesh-node-t096", 127, "Heltec T096", "7.3.0"),
    ("rak4631", 9, "WisBlock RAK4631", "6.1.1"),
    ("heltec_mesh_node_t114", 69, "Heltec T114", "6.1.1"),
    ("t-echo-plus", 33, "LilyGO T-Echo", "6.1.1"),
    ("t-echo-lite", 109, "LilyGO T-Echo Lite", "7.3.0"),
    ("t-echo-card", 136, "LilyGO T-Echo", "7.3.0"),
    ("t-echo", 7, "LilyGO T-Echo", "6.1.1"),
]

DEFAULT_PARTITION_OFFSET = 0x230000
DEFAULT_PARTITION_SIZE = 0xDD0000
LITTLEFS_BLOCK_SIZE = 4096
LITTLEFS_PAGE_SIZE = 256
MAX_LEGACY_DAT_SIZE = 256


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        x = ((crc >> 8) ^ b) & 0xFF
        x ^= x >> 4
        crc = ((crc << 8) ^ (x << 12) ^ (x << 5) ^ x) & 0xFFFF
    return crc


def detect_board_meta(filename: str):
    lower = filename.lower()
    for slug, hw_model, ble_model, softdevice in BOARD_MAP:
        if slug in lower:
            return slug, hw_model, ble_model, softdevice
    stem = Path(filename).stem
    if stem.endswith("-ota"):
        stem = stem[:-4]
    return stem[:26], 0, "", ""


def extract_and_verify_zip(zip_path: Path, idx: int, out_dir: Path, overrides: dict):
    if not zip_path.is_file():
        raise SystemExit(f"ZIP not found: {zip_path}")

    with zipfile.ZipFile(zip_path, "r") as zf:
        names = set(zf.namelist())
        if "manifest.json" not in names:
            raise SystemExit(f"{zip_path.name}: missing manifest.json")

        manifest_data = json.loads(zf.read("manifest.json").decode("utf-8"))
        manifest = manifest_data.get("manifest", {})
        app = manifest.get("application")
        if not app:
            found = [k for k in manifest.keys() if k != "dfu_version"]
            raise SystemExit(
                f"{zip_path.name}: manifest.json has no 'application' image (found {found}); "
                "refusing bootloader/SoftDevice-only package."
            )

        bin_name = app["bin_file"]
        dat_name = app["dat_file"]
        if bin_name not in names or dat_name not in names:
            raise SystemExit(f"{zip_path.name}: missing '{bin_name}' or '{dat_name}'")

        bin_bytes = zf.read(bin_name)
        dat_bytes = zf.read(dat_name)

    if len(dat_bytes) < 14 or len(dat_bytes) > MAX_LEGACY_DAT_SIZE:
        raise SystemExit(
            f"{zip_path.name}: init packet '{dat_name}' is {len(dat_bytes)} bytes "
            "(expected 14-256 B legacy init packet)"
        )

    calc_crc = crc16_ccitt(bin_bytes)
    dat_crc = int.from_bytes(dat_bytes[-2:], "little")
    if dat_crc != calc_crc:
        raise SystemExit(
            f"{zip_path.name}: CRC-16 mismatch (.bin=0x{calc_crc:04X}, .dat=0x{dat_crc:04X})"
        )

    sha256_hex = hashlib.sha256(bin_bytes).hexdigest()
    slug, hw_model, ble_model, softdevice = detect_board_meta(zip_path.name)

    if overrides.get("hw_model") is not None:
        hw_model = overrides["hw_model"]
    if overrides.get("ble_model") is not None:
        ble_model = overrides["ble_model"]
    if overrides.get("softdevice") is not None:
        softdevice = overrides["softdevice"]
    pin = overrides.get("pin", 123456)

    bin_rel = f"/img_{idx}.bin"
    dat_rel = f"/img_{idx}.dat"
    (out_dir / f"img_{idx}.bin").write_bytes(bin_bytes)
    (out_dir / f"img_{idx}.dat").write_bytes(dat_bytes)

    return {
        "id": slug[:27],
        "bin_path": bin_rel,
        "dat_path": dat_rel,
        "size": len(bin_bytes),
        "crc16": f"{calc_crc:04X}",
        "hw_model": hw_model,
        "ble_model": ble_model,
        "softdevice": softdevice,
        "sha256": sha256_hex,
        "pin": pin,
    }


def find_mklittlefs(explicit: str | None) -> Path:
    if explicit:
        p = Path(explicit)
        if p.is_file():
            return p
        raise SystemExit(f"mklittlefs not found: {explicit}")

    for name in ("mklittlefs.exe", "mklittlefs"):
        found = shutil.which(name)
        if found:
            return Path(found)

    pio_pkg = Path.home() / ".platformio" / "packages"
    for candidate in (
        pio_pkg / "tool-mklittlefs" / "mklittlefs.exe",
        pio_pkg / "tool-mklittlefs" / "mklittlefs",
    ):
        if candidate.is_file():
            return candidate
    raise SystemExit("mklittlefs not found in PATH or ~/.platformio/packages/tool-mklittlefs")


def find_esptool() -> list[str]:
    pio_python = Path.home() / ".platformio" / "penv" / "Scripts" / "python.exe"
    if not pio_python.is_file():
        pio_python = Path(sys.executable)
    esptool_py = Path.home() / ".platformio" / "packages" / "tool-esptoolpy" / "esptool.py"
    if esptool_py.is_file():
        return [str(pio_python), str(esptool_py)]
    found = shutil.which("esptool.py") or shutil.which("esptool")
    if found:
        return [found]
    raise SystemExit("esptool not found in ~/.platformio/packages/tool-esptoolpy or PATH")


def main():
    parser = argparse.ArgumentParser(description="Stage Meshtastic nRF52 OTA packages into fwstore LittleFS.")
    parser.add_argument("--zip", action="append", default=[], help="Path to *-ota.zip (repeatable)")
    parser.add_argument("--profile", action="append", default=[], help="Path to recovery *.cfg profile (repeatable)")
    parser.add_argument("--out", help="Staging directory to keep extracted files")
    parser.add_argument("--image", help="Output LittleFS partition image path (e.g. fwstore.bin)")
    parser.add_argument("--flash", help="COM/tty port to flash fwstore image via esptool")
    parser.add_argument("--partition-offset", default=hex(DEFAULT_PARTITION_OFFSET), help="Flash offset (default 0x230000)")
    parser.add_argument("--partition-size", default=hex(DEFAULT_PARTITION_SIZE), help="Partition size (default 0xDD0000)")
    parser.add_argument("--mklittlefs", help="Explicit path to mklittlefs binary")
    parser.add_argument("--hw-model", type=int, help="Override HardwareModel enum integer (single-zip convenience)")
    parser.add_argument("--ble-model", help="Override BLEDIS_MODEL verification string")
    parser.add_argument("--softdevice", help="Override expected SoftDevice version (e.g. 7.3.0)")
    parser.add_argument("--pin", type=int, default=123456, help="Default BLE pairing PIN (default 123456)")
    args = parser.parse_args()

    if not args.zip and not args.profile:
        parser.error("Provide at least one --zip or --profile")

    part_offset = int(args.partition_offset, 0)
    part_size = int(args.partition_size, 0)

    cleanup_dir = None
    if args.out:
        stage_dir = Path(args.out)
        stage_dir.mkdir(parents=True, exist_ok=True)
    else:
        cleanup_dir = tempfile.TemporaryDirectory(prefix="proximity_ota_fwstore_")
        stage_dir = Path(cleanup_dir.name)

    try:
        overrides = {
            "hw_model": args.hw_model,
            "ble_model": args.ble_model,
            "softdevice": args.softdevice,
            "pin": args.pin,
        }

        lines = ["# id\tbin\tdat\tsize\tcrc16\thw_model\tble_model\tsoftdevice\tsha256\tpin"]
        for idx, z in enumerate(args.zip, start=1):
            entry = extract_and_verify_zip(Path(z), idx, stage_dir, overrides if len(args.zip) == 1 else {"pin": args.pin})
            lines.append(
                f"{entry['id']}\t{entry['bin_path']}\t{entry['dat_path']}\t{entry['size']}\t"
                f"{entry['crc16']}\t{entry['hw_model']}\t{entry['ble_model']}\t{entry['softdevice']}\t"
                f"{entry['sha256']}\t{entry['pin']}"
            )
            print(
                f"[{idx}] Staged {entry['id']}: {entry['size']} B, CRC=0x{entry['crc16']}, "
                f"hw={entry['hw_model']}, dis='{entry['ble_model']}', s140={entry['softdevice']}"
            )

        (stage_dir / "manifest.tsv").write_text("\n".join(lines) + "\n", encoding="utf-8")

        if args.profile:
            prof_dir = stage_dir / "profiles"
            prof_dir.mkdir(parents=True, exist_ok=True)
            for p in args.profile:
                src = Path(p)
                if not src.is_file():
                    raise SystemExit(f"Profile not found: {p}")
                shutil.copy2(src, prof_dir / src.name)
                print(f"Staged profile: {src.name}")

        image_path = Path(args.image) if args.image else (stage_dir / "fwstore.bin")
        if args.image or args.flash:
            mklittlefs = find_mklittlefs(args.mklittlefs)
            cmd = [
                str(mklittlefs),
                "-c",
                str(stage_dir),
                "-b",
                str(LITTLEFS_BLOCK_SIZE),
                "-p",
                str(LITTLEFS_PAGE_SIZE),
                "-s",
                str(part_size),
                str(image_path),
            ]
            subprocess.run(cmd, check=True)
            print(f"Built LittleFS image: {image_path} ({part_size} bytes)")

        if args.flash:
            esptool_cmd = find_esptool() + [
                "--chip",
                "esp32s3",
                "--port",
                args.flash,
                "--baud",
                "921600",
                "write_flash",
                hex(part_offset),
                str(image_path),
            ]
            subprocess.run(esptool_cmd, check=True)
            print(f"Flashed {image_path} to {args.flash} @ {hex(part_offset)}")
    finally:
        if cleanup_dir is not None:
            cleanup_dir.cleanup()


if __name__ == "__main__":
    main()
