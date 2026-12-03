#!/usr/bin/env python3
"""
Stage, inspect, and update Meshtastic nRF52 *-ota.zip packages and recovery *.cfg
profiles in the LittleFS fwstore partition (and optionally flash via esptool).
"""

import argparse
import hashlib
import json
import math
import re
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
LITTLEFS_RESERVED_BLOCKS = 8  # 32 KB conservative metadata/superblock/wear margin
MAX_LEGACY_DAT_SIZE = 256

# Must stay in sync with ProximityOtaTypes.h
MAX_STAGED_IMAGES = 16
MAX_RECOVERY_PROFILES = 8
EST_IMAGE_BYTES = 750 * 1024

MANIFEST_HEADER = "# id\tbin\tdat\tsize\tcrc16\thw_model\tble_model\tsoftdevice\tsha256\tpin"
SUBCOMMANDS = ("stage", "list", "add", "remove", "clear")


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for b in data:
        x = ((crc >> 8) ^ b) & 0xFF
        x ^= x >> 4
        crc = ((crc << 8) ^ (x << 12) ^ (x << 5) ^ x) & 0xFFFF
    return crc


def format_mb(num_bytes: int) -> str:
    return f"{num_bytes / (1024 * 1024):.2f} MB"


def detect_board_meta(filename: str):
    lower = filename.lower()
    for slug, hw_model, ble_model, softdevice in BOARD_MAP:
        if slug in lower:
            return slug, hw_model, ble_model, softdevice
    stem = Path(filename).stem
    if stem.endswith("-ota"):
        stem = stem[:-4]
    return stem[:26], 0, "", ""


def extract_and_verify_zip(zip_path: Path, overrides: dict) -> dict:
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

    return {
        "id": slug[:27],
        "size": len(bin_bytes),
        "crc16": f"{calc_crc:04X}",
        "hw_model": hw_model,
        "ble_model": ble_model,
        "softdevice": softdevice,
        "sha256": sha256_hex,
        "pin": pin,
        "bin_bytes": bin_bytes,
        "dat_bytes": dat_bytes,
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


def find_esptool() -> tuple[list[str], int]:
    candidates: list[list[str]] = []
    pio_python = Path.home() / ".platformio" / "penv" / "Scripts" / "python.exe"
    if not pio_python.is_file():
        pio_python = Path.home() / ".platformio" / "penv" / "bin" / "python"

    for py in (sys.executable, str(pio_python) if pio_python.is_file() else None):
        if py:
            candidates.append([py, "-m", "esptool"])

    esptool_py = Path.home() / ".platformio" / "packages" / "tool-esptoolpy" / "esptool.py"
    if esptool_py.is_file():
        py_for_script = str(pio_python) if pio_python.is_file() else sys.executable
        candidates.append([py_for_script, str(esptool_py)])

    for exe_name in ("esptool", "esptool.py"):
        found = shutil.which(exe_name)
        if found:
            candidates.append([found])

    for cmd in candidates:
        try:
            proc = subprocess.run(cmd + ["version"], capture_output=True, text=True, timeout=10)
            if proc.returncode == 0:
                m = re.search(r"esptool(?:\.py)?\s+v?(\d+)", proc.stdout + proc.stderr)
                major = int(m.group(1)) if m else 5
                return cmd, major
        except (OSError, subprocess.SubprocessError):
            continue

    raise SystemExit("esptool not found in Python environment, ~/.platformio/packages/tool-esptoolpy, or PATH")


def read_partition_from_device(port: str, offset: int, size: int, out_path: Path, chip: str, baud: int):
    cmd_base, major = find_esptool()
    subcmd = "read-flash" if major >= 5 else "read_flash"
    cmd = cmd_base + [
        "--chip",
        chip,
        "--port",
        port,
        "--baud",
        str(baud),
        subcmd,
        hex(offset),
        hex(size),
        str(out_path),
    ]
    subprocess.run(cmd, check=True)


def write_partition_to_device(port: str, offset: int, image_path: Path, chip: str, baud: int):
    cmd_base, major = find_esptool()
    subcmd = "write-flash" if major >= 5 else "write_flash"
    cmd = cmd_base + [
        "--chip",
        chip,
        "--port",
        port,
        "--baud",
        str(baud),
        subcmd,
        hex(offset),
        str(image_path),
    ]
    subprocess.run(cmd, check=True)


def pack_littlefs(mklittlefs: Path, stage_dir: Path, image_path: Path, part_size: int):
    image_path.parent.mkdir(parents=True, exist_ok=True)
    if image_path.exists():
        image_path.unlink()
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


def unpack_littlefs(mklittlefs: Path, image_path: Path, dest_dir: Path, part_size: int) -> bool:
    cmd = [
        str(mklittlefs),
        "-u",
        dest_dir.name,
        "-b",
        str(LITTLEFS_BLOCK_SIZE),
        "-p",
        str(LITTLEFS_PAGE_SIZE),
        "-s",
        str(part_size),
        str(image_path.resolve()),
    ]
    proc = subprocess.run(cmd, cwd=str(dest_dir.parent), capture_output=True, text=True)
    if proc.returncode != 0:
        return False
    return True


def check_capacity_and_limits(stage_dir: Path, image_count: int, profile_count: int, part_size: int) -> dict:
    if image_count > MAX_STAGED_IMAGES:
        raise SystemExit(
            f"Too many firmware images: {image_count} exceeds firmware limit MAX_STAGED_IMAGES={MAX_STAGED_IMAGES}."
        )
    if profile_count > MAX_RECOVERY_PROFILES:
        raise SystemExit(
            f"Too many recovery profiles: {profile_count} exceeds firmware limit "
            f"MAX_RECOVERY_PROFILES={MAX_RECOVERY_PROFILES}."
        )

    data_blocks = 0
    for p in stage_dir.rglob("*"):
        if p.is_file():
            sz = p.stat().st_size
            data_blocks += max(1, math.ceil(sz / LITTLEFS_BLOCK_SIZE))

    used_bytes = (data_blocks + LITTLEFS_RESERVED_BLOCKS) * LITTLEFS_BLOCK_SIZE
    if used_bytes > part_size:
        raise SystemExit(
            f"Insufficient space in fwstore partition: need ~{format_mb(used_bytes)} "
            f"({used_bytes} B including {LITTLEFS_RESERVED_BLOCKS} reserved metadata blocks), "
            f"partition size is {format_mb(part_size)} ({part_size} B). "
            "Remove an image or shrink staged payloads."
        )

    free_bytes = part_size - used_bytes
    est_more = free_bytes // EST_IMAGE_BYTES
    used_pct = (used_bytes / part_size) * 100.0 if part_size > 0 else 0.0
    return {
        "used_bytes": used_bytes,
        "part_size": part_size,
        "free_bytes": free_bytes,
        "used_pct": used_pct,
        "est_more_images": est_more,
        "img_slots_used": image_count,
        "prof_slots_used": profile_count,
    }


def write_stage_dir(stage_dir: Path, images: list[dict], profiles: list[dict], part_size: int) -> dict:
    """Write normalized img_1..N files, manifest.tsv, and profiles/*.cfg into stage_dir and validate space."""
    for p in stage_dir.glob("img_*"):
        if p.is_file():
            p.unlink()
    for p in stage_dir.glob("manifest.tsv"):
        if p.is_file():
            p.unlink()
    fwstore_stray = stage_dir / "fwstore.bin"
    if fwstore_stray.is_file():
        fwstore_stray.unlink()

    prof_dir = stage_dir / "profiles"
    if prof_dir.exists():
        shutil.rmtree(prof_dir)

    lines = [MANIFEST_HEADER]
    for idx, img in enumerate(images, start=1):
        bin_rel = f"/img_{idx}.bin"
        dat_rel = f"/img_{idx}.dat"
        (stage_dir / f"img_{idx}.bin").write_bytes(img["bin_bytes"])
        (stage_dir / f"img_{idx}.dat").write_bytes(img["dat_bytes"])
        lines.append(
            f"{img['id']}\t{bin_rel}\t{dat_rel}\t{img['size']}\t"
            f"{img['crc16']}\t{img['hw_model']}\t{img['ble_model']}\t{img['softdevice']}\t"
            f"{img['sha256']}\t{img['pin']}"
        )

    (stage_dir / "manifest.tsv").write_text("\n".join(lines) + "\n", encoding="utf-8")

    if profiles:
        prof_dir.mkdir(parents=True, exist_ok=True)
        for prof in profiles:
            (prof_dir / prof["filename"]).write_bytes(prof["content"])

    return check_capacity_and_limits(stage_dir, len(images), len(profiles), part_size)


def summarize_profile_bytes(filename: str, content: bytes) -> dict:
    fields: dict[str, str] = {}
    admin_keys = 0
    for raw in content.decode("utf-8", errors="replace").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        k, v = [s.strip() for s in line.split("=", 1)]
        if k.startswith("admin.key"):
            admin_keys += 1
        elif k in ("lora.region", "lora.preset", "lora.slot", "device.role", "bt.pin"):
            fields[k] = v

    parts = []
    if "lora.region" in fields or "lora.preset" in fields:
        rp = f"{fields.get('lora.region', '-')}/{fields.get('lora.preset', '-')}"
        if "lora.slot" in fields:
            rp += f" slot={fields['lora.slot']}"
        parts.append(rp)
    if "device.role" in fields:
        parts.append(f"role={fields['device.role']}")
    if "bt.pin" in fields:
        parts.append(f"pin={fields['bt.pin']}")
    if admin_keys:
        parts.append(f"adminKeys={admin_keys}")

    return {
        "name": Path(filename).stem[:23],
        "filename": filename,
        "summary": " ".join(parts) if parts else "(empty/custom)",
        "content": content,
    }


def load_stage_dir(stage_dir: Path) -> tuple[list[dict], list[dict]]:
    """Load existing images and profiles from an unpacked fwstore directory."""
    images: list[dict] = []
    manifest_path = stage_dir / "manifest.tsv"
    if manifest_path.is_file():
        for line_no, raw in enumerate(manifest_path.read_text(encoding="utf-8", errors="replace").splitlines(), start=1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            cols = line.split("\t")
            if len(cols) < 10:
                raise SystemExit(f"Invalid manifest.tsv line {line_no}: expected 10 columns, got {len(cols)}")
            img_id, bin_rel, dat_rel, size_s, crc_s, hw_s, ble_model, softdevice, sha256_hex, pin_s = cols[:10]
            bin_path = stage_dir / bin_rel.lstrip("/")
            dat_path = stage_dir / dat_rel.lstrip("/")
            status = "OK"
            bin_bytes = b""
            dat_bytes = b""
            if not bin_path.is_file() or not dat_path.is_file():
                status = "ERR:MISSING_FILE"
            else:
                bin_bytes = bin_path.read_bytes()
                dat_bytes = dat_path.read_bytes()
                expected_crc = int(crc_s, 16)
                calc_crc = crc16_ccitt(bin_bytes)
                if len(bin_bytes) != int(size_s):
                    status = f"ERR:SIZE({len(bin_bytes)}!={size_s})"
                elif calc_crc != expected_crc:
                    status = f"ERR:BIN_CRC(0x{calc_crc:04X}!=0x{expected_crc:04X})"
                elif len(dat_bytes) < 14 or int.from_bytes(dat_bytes[-2:], "little") != calc_crc:
                    status = "ERR:DAT_CRC"

            images.append(
                {
                    "id": img_id,
                    "size": int(size_s),
                    "crc16": crc_s.upper(),
                    "hw_model": int(hw_s) if hw_s else 0,
                    "ble_model": ble_model,
                    "softdevice": softdevice,
                    "sha256": sha256_hex,
                    "pin": int(pin_s) if pin_s else 123456,
                    "bin_bytes": bin_bytes,
                    "dat_bytes": dat_bytes,
                    "status": status,
                }
            )

    profiles: list[dict] = []
    prof_dir = stage_dir / "profiles"
    if prof_dir.is_dir():
        for p in sorted(prof_dir.iterdir()):
            if p.is_file():
                profiles.append(summarize_profile_bytes(p.name, p.read_bytes()))

    return images, profiles


def inspect_stage_dir(stage_dir: Path, part_size: int) -> tuple[list[dict], list[dict], dict]:
    images, profiles = load_stage_dir(stage_dir)
    data_blocks = 0
    for p in stage_dir.rglob("*"):
        if p.is_file():
            data_blocks += max(1, math.ceil(p.stat().st_size / LITTLEFS_BLOCK_SIZE))
    used_bytes = (data_blocks + LITTLEFS_RESERVED_BLOCKS) * LITTLEFS_BLOCK_SIZE
    free_bytes = max(0, part_size - used_bytes)
    stats = {
        "used_bytes": used_bytes,
        "part_size": part_size,
        "free_bytes": free_bytes,
        "used_pct": (used_bytes / part_size) * 100.0 if part_size > 0 else 0.0,
        "est_more_images": free_bytes // EST_IMAGE_BYTES,
        "img_slots_used": len(images),
        "prof_slots_used": len(profiles),
    }
    return images, profiles, stats


def print_inventory(title: str, images: list[dict], profiles: list[dict], stats: dict):
    print(f"\n=== {title} ===")
    print(f"Images ({len(images)}/{MAX_STAGED_IMAGES}):")
    if not images:
        print("  (none)")
    else:
        for idx, img in enumerate(images, start=1):
            kb = img["size"] / 1024.0
            sd = img["softdevice"] or "?"
            dis = img["ble_model"] or "?"
            st = img.get("status", "OK")
            print(
                f"  [{idx}] {img['id']:<27} {kb:6.1f} KB  CRC=0x{img['crc16']}  "
                f"hw={img['hw_model']:<3} s140={sd:<5} pin={img['pin']:06d}  DIS='{dis}'  [{st}]"
            )

    print(f"Profiles ({len(profiles)}/{MAX_RECOVERY_PROFILES}):")
    if not profiles:
        print("  (none)")
    else:
        for idx, prof in enumerate(profiles, start=1):
            print(f"  [{idx}] {prof['name']:<23} ({prof['filename']})  {prof['summary']}")

    print(
        f"Storage: Used ~{format_mb(stats['used_bytes'])} / {format_mb(stats['part_size'])} "
        f"({stats['used_pct']:.1f}%), Free ~{format_mb(stats['free_bytes'])} "
        f"(~{stats['est_more_images']} more ~750KB images, "
        f"{MAX_STAGED_IMAGES - stats['img_slots_used']} image slots free)"
    )


def resolve_remove_match(tokens: list[str], items: list[dict], name_key: str, label: str) -> list[dict]:
    if not tokens:
        return items
    to_remove_indices: set[int] = set()
    for tok in tokens:
        matched_idx = None
        if tok.isdigit():
            i = int(tok)
            if 1 <= i <= len(items):
                matched_idx = i - 1
        if matched_idx is None:
            for idx, item in enumerate(items):
                if item[name_key].lower() == tok.lower() or item.get("filename", "").lower() == tok.lower():
                    matched_idx = idx
                    break
        if matched_idx is None:
            raise SystemExit(f"{label} '{tok}' not found in staged fwstore.")
        to_remove_indices.add(matched_idx)
    return [item for idx, item in enumerate(items) if idx not in to_remove_indices]


def load_source_fwstore(args, part_offset: int, part_size: int, work_dir: Path, allow_blank: bool) -> bool:
    """Read fwstore from --port or --image and unpack into work_dir. Returns False if blank/unformatted."""
    if not args.port and not args.image:
        raise SystemExit("Specify --port <COMx> or --image <fwstore.bin>.")

    mklittlefs = find_mklittlefs(args.mklittlefs)
    raw_img = work_dir / "source_fwstore.bin"
    if args.port:
        print(f"Reading fwstore ({format_mb(part_size)}) from {args.port} @ {hex(part_offset)}...")
        read_partition_from_device(args.port, part_offset, part_size, raw_img, args.chip, args.baud)
    else:
        src_path = Path(args.image)
        if not src_path.is_file():
            raise SystemExit(f"Image file not found: {src_path}")
        shutil.copy2(src_path, raw_img)

    unpack_dir = work_dir / "unpacked"
    unpack_dir.mkdir(parents=True, exist_ok=True)
    ok = unpack_littlefs(mklittlefs, raw_img, unpack_dir, part_size)
    if not ok:
        if allow_blank:
            print("Warning: existing fwstore appears blank or unformatted; starting from empty store.")
            return False
        raise SystemExit("fwstore is blank or unformatted (no valid LittleFS filesystem found).")
    return True


def commit_stage_and_maybe_flash(args, stage_dir: Path, part_offset: int, part_size: int):
    mklittlefs = find_mklittlefs(args.mklittlefs)
    out_img = Path(args.image) if args.image else None
    temp_img_dir = None
    try:
        if out_img is None:
            temp_img_dir = tempfile.TemporaryDirectory(prefix="proximity_ota_img_")
            out_img = Path(temp_img_dir.name) / "fwstore.bin"

        pack_littlefs(mklittlefs, stage_dir, out_img, part_size)
        if args.image:
            print(f"Built LittleFS image: {out_img} ({part_size} bytes)")

        if args.port:
            print(f"Flashing fwstore to {args.port} @ {hex(part_offset)}...")
            write_partition_to_device(args.port, part_offset, out_img, args.chip, args.baud)
            print(f"Flashed {out_img} to {args.port} @ {hex(part_offset)}")
    finally:
        if temp_img_dir is not None:
            temp_img_dir.cleanup()


def handle_stage(args):
    if not args.zip and not args.profile:
        raise SystemExit("Provide at least one --zip or --profile (or use subcommand 'clear').")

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
        images = []
        seen_ids: set[str] = set()
        for z in args.zip:
            entry = extract_and_verify_zip(Path(z), overrides if len(args.zip) == 1 else {"pin": args.pin})
            if entry["id"] in seen_ids:
                raise SystemExit(f"Duplicate firmware ID '{entry['id']}' in arguments.")
            seen_ids.add(entry["id"])
            images.append(entry)

        profiles = []
        seen_profs: set[str] = set()
        for p in args.profile:
            src = Path(p)
            if not src.is_file():
                raise SystemExit(f"Profile not found: {p}")
            if src.name in seen_profs:
                raise SystemExit(f"Duplicate profile '{src.name}' in arguments.")
            seen_profs.add(src.name)
            profiles.append(summarize_profile_bytes(src.name, src.read_bytes()))

        stats = write_stage_dir(stage_dir, images, profiles, part_size)
        if args.image or args.port:
            commit_stage_and_maybe_flash(args, stage_dir, part_offset, part_size)
        print_inventory("Staged fwstore", images, profiles, stats)
    finally:
        if cleanup_dir is not None:
            cleanup_dir.cleanup()


def handle_list(args):
    part_offset = int(args.partition_offset, 0)
    part_size = int(args.partition_size, 0)
    with tempfile.TemporaryDirectory(prefix="proximity_ota_list_") as td:
        work_dir = Path(td)
        if not load_source_fwstore(args, part_offset, part_size, work_dir, allow_blank=False):
            return
        images, profiles, stats = inspect_stage_dir(work_dir / "unpacked", part_size)
        source_label = args.port if args.port else str(args.image)
        print_inventory(f"fwstore contents ({source_label})", images, profiles, stats)


def handle_add(args):
    if not args.zip and not args.profile:
        raise SystemExit("Provide at least one --zip or --profile to add.")
    part_offset = int(args.partition_offset, 0)
    part_size = int(args.partition_size, 0)

    cleanup_out = None
    if args.out:
        out_stage_dir = Path(args.out)
        out_stage_dir.mkdir(parents=True, exist_ok=True)
    else:
        cleanup_out = tempfile.TemporaryDirectory(prefix="proximity_ota_add_out_")
        out_stage_dir = Path(cleanup_out.name)

    try:
        with tempfile.TemporaryDirectory(prefix="proximity_ota_add_") as td:
            work_dir = Path(td)
            has_fs = load_source_fwstore(args, part_offset, part_size, work_dir, allow_blank=True)
            images, profiles = load_stage_dir(work_dir / "unpacked") if has_fs else ([], [])

            overrides = {
                "hw_model": args.hw_model,
                "ble_model": args.ble_model,
                "softdevice": args.softdevice,
                "pin": args.pin,
            }
            for z in args.zip:
                entry = extract_and_verify_zip(Path(z), overrides if len(args.zip) == 1 else {"pin": args.pin})
                existing_idx = next((i for i, im in enumerate(images) if im["id"] == entry["id"]), None)
                if existing_idx is not None:
                    if not args.replace:
                        raise SystemExit(
                            f"Image '{entry['id']}' already exists at slot [{existing_idx + 1}]. "
                            "Pass --replace to overwrite it."
                        )
                    images[existing_idx] = entry
                else:
                    images.append(entry)

            for p in args.profile:
                src = Path(p)
                if not src.is_file():
                    raise SystemExit(f"Profile not found: {p}")
                prof = summarize_profile_bytes(src.name, src.read_bytes())
                existing_idx = next((i for i, pr in enumerate(profiles) if pr["filename"] == prof["filename"]), None)
                if existing_idx is not None:
                    if not args.replace:
                        raise SystemExit(
                            f"Profile '{prof['filename']}' already exists at slot [{existing_idx + 1}]. "
                            "Pass --replace to overwrite it."
                        )
                    profiles[existing_idx] = prof
                else:
                    profiles.append(prof)

            stats = write_stage_dir(out_stage_dir, images, profiles, part_size)
            commit_stage_and_maybe_flash(args, out_stage_dir, part_offset, part_size)
            print_inventory("Updated fwstore (after add)", images, profiles, stats)
    finally:
        if cleanup_out is not None:
            cleanup_out.cleanup()


def handle_remove(args):
    if not args.id and not args.profile and not args.all_images and not args.all_profiles:
        raise SystemExit("Specify at least one --id, --profile, --all-images, or --all-profiles to remove.")
    part_offset = int(args.partition_offset, 0)
    part_size = int(args.partition_size, 0)

    cleanup_out = None
    if args.out:
        out_stage_dir = Path(args.out)
        out_stage_dir.mkdir(parents=True, exist_ok=True)
    else:
        cleanup_out = tempfile.TemporaryDirectory(prefix="proximity_ota_rm_out_")
        out_stage_dir = Path(cleanup_out.name)

    try:
        with tempfile.TemporaryDirectory(prefix="proximity_ota_rm_") as td:
            work_dir = Path(td)
            load_source_fwstore(args, part_offset, part_size, work_dir, allow_blank=False)
            images, profiles = load_stage_dir(work_dir / "unpacked")

            if args.all_images:
                images = []
            elif args.id:
                images = resolve_remove_match(args.id, images, "id", "Image")

            if args.all_profiles:
                profiles = []
            elif args.profile:
                profiles = resolve_remove_match(args.profile, profiles, "name", "Profile")

            stats = write_stage_dir(out_stage_dir, images, profiles, part_size)
            commit_stage_and_maybe_flash(args, out_stage_dir, part_offset, part_size)
            print_inventory("Updated fwstore (after remove)", images, profiles, stats)
    finally:
        if cleanup_out is not None:
            cleanup_out.cleanup()


def handle_clear(args):
    if not args.port and not args.image and not args.out:
        raise SystemExit("Specify --port <COMx>, --image <fwstore.bin>, or --out <dir>.")
    part_offset = int(args.partition_offset, 0)
    part_size = int(args.partition_size, 0)

    cleanup_out = None
    if args.out:
        out_stage_dir = Path(args.out)
        out_stage_dir.mkdir(parents=True, exist_ok=True)
    else:
        cleanup_out = tempfile.TemporaryDirectory(prefix="proximity_ota_clr_")
        out_stage_dir = Path(cleanup_out.name)

    try:
        stats = write_stage_dir(out_stage_dir, [], [], part_size)
        if args.image or args.port:
            commit_stage_and_maybe_flash(args, out_stage_dir, part_offset, part_size)
        print_inventory("Cleared fwstore", [], [], stats)
    finally:
        if cleanup_out is not None:
            cleanup_out.cleanup()


def add_common_io_args(p: argparse.ArgumentParser):
    p.add_argument("--port", "--flash", dest="port", help="Serial port (COM/tty) of ESP32-S3 host")
    p.add_argument("--image", help="LittleFS partition image path (e.g. fwstore.bin)")
    p.add_argument("--partition-offset", default=hex(DEFAULT_PARTITION_OFFSET), help="Flash offset (default 0x230000)")
    p.add_argument("--partition-size", default=hex(DEFAULT_PARTITION_SIZE), help="Partition size (default 0xDD0000)")
    p.add_argument("--mklittlefs", help="Explicit path to mklittlefs binary")
    p.add_argument("--chip", default="esp32s3", help="esptool chip type (default esp32s3)")
    p.add_argument("--baud", type=int, default=921600, help="esptool baud rate (default 921600)")


def add_zip_override_args(p: argparse.ArgumentParser):
    p.add_argument("--hw-model", type=int, help="Override HardwareModel enum integer (single-zip convenience)")
    p.add_argument("--ble-model", help="Override BLEDIS_MODEL verification string")
    p.add_argument("--softdevice", help="Override expected SoftDevice version (e.g. 7.3.0)")
    p.add_argument("--pin", type=int, default=123456, help="Default BLE pairing PIN (default 123456)")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Stage, inspect, and update Meshtastic nRF52 OTA packages in fwstore LittleFS."
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    p_stage = subparsers.add_parser("stage", help="Build fresh fwstore from given zips/profiles (default)")
    p_stage.add_argument("--zip", action="append", default=[], help="Path to *-ota.zip (repeatable)")
    p_stage.add_argument("--profile", action="append", default=[], help="Path to recovery *.cfg profile (repeatable)")
    p_stage.add_argument("--out", help="Staging directory to keep extracted files")
    add_common_io_args(p_stage)
    add_zip_override_args(p_stage)

    p_list = subparsers.add_parser("list", help="Inspect staged images, CRCs, profiles, and free space")
    add_common_io_args(p_list)

    p_add = subparsers.add_parser("add", help="Append (or --replace) zips/profiles in an existing fwstore")
    p_add.add_argument("--zip", action="append", default=[], help="Path to *-ota.zip (repeatable)")
    p_add.add_argument("--profile", action="append", default=[], help="Path to recovery *.cfg profile (repeatable)")
    p_add.add_argument("--replace", action="store_true", help="Overwrite existing image ID or profile filename")
    p_add.add_argument("--out", help="Optional directory to keep updated extracted files")
    add_common_io_args(p_add)
    add_zip_override_args(p_add)

    p_rm = subparsers.add_parser("remove", help="Remove images or profiles from an existing fwstore")
    p_rm.add_argument("--id", action="append", default=[], help="1-based index or image id slug to remove (repeatable)")
    p_rm.add_argument(
        "--profile", action="append", default=[], help="1-based index or profile name to remove (repeatable)"
    )
    p_rm.add_argument("--all-images", action="store_true", help="Remove all staged firmware images")
    p_rm.add_argument("--all-profiles", action="store_true", help="Remove all staged recovery profiles")
    p_rm.add_argument("--out", help="Optional directory to keep updated extracted files")
    add_common_io_args(p_rm)

    p_clr = subparsers.add_parser("clear", help="Write an empty fwstore partition image")
    p_clr.add_argument("--out", help="Optional staging directory for empty store")
    add_common_io_args(p_clr)

    return parser


def main():
    argv = sys.argv[1:]
    if argv and argv[0] not in SUBCOMMANDS and argv[0] not in ("-h", "--help"):
        argv = ["stage"] + argv
    elif not argv:
        argv = ["-h"]

    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "stage":
        handle_stage(args)
    elif args.command == "list":
        handle_list(args)
    elif args.command == "add":
        handle_add(args)
    elif args.command == "remove":
        handle_remove(args)
    elif args.command == "clear":
        handle_clear(args)


if __name__ == "__main__":
    main()
