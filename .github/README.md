# Meshtastic nRF BLE Proximity OTA

LoRa-controlled ESP32-S3 BLE Central maintenance proxy and wireless Legacy/OTAFIX DFU flasher for nearby nRF52 Meshtastic nodes, built on Meshtastic `v2.8.3.65961e2` with zero edits to core firmware files.

## Hardware & Flash Layout

- **PlatformIO env:** `proximity-ota-heltec-v4` (`variants/esp32s3/proximity_ota_heltec_v4/`)
- **Target board:** Heltec V4 / V4.3 (ESP32-S3, 16 MB Flash, 2 MB PSRAM)
- **Local configuration:** USB-only (`MESHTASTIC_EXCLUDE_BLUETOOTH=1` removes Meshtastic Peripheral BLE while ESP-IDF NimBLE Central + Observer are enabled via `custom_sdkconfig`)
- **Partition table (`partitions_proximity_ota_16MB.csv`):**

| Name | Offset | Size | Purpose |
| --- | --- | --- | --- |
| `nvs` | `0x009000` | 20 KB | NVS & NimBLE bond storage |
| `phy_init` | `0x00E000` | 8 KB | RF PHY calibration |
| `factory` | `0x010000` | 2.0 MB | Proximity OTA firmware |
| `spiffs` | `0x210000` | 128 KB | NodeDB `/prefs/*.proto` & PKI keys |
| `fwstore` | `0x230000` | 13.81 MB | Staged `.bin`/`.dat` images & recovery `.cfg` profiles (mounted read-only) |

> **Warning:** Do **not** run `pio run -t uploadfs`. Because `partitions_proximity_ota_16MB.csv` contains two `spiffs`-subtype partitions (`spiffs` and `fwstore`), PlatformIO's default filesystem upload targets `fwstore` size metrics. Always use `scripts/stage-proximity-ota.py` to build and flash `fwstore`.

---

## Build, Initial Flash & Ground Staging

### 1. Build and Flash Firmware

```bash
pio run -e proximity-ota-heltec-v4
```

Flash the full factory image once (overwrites partition table and clears NVS/SPIFFS):

```bash
esptool --chip esp32s3 --port <COM_PORT> --baud 921600 erase-flash
esptool --chip esp32s3 --port <COM_PORT> --baud 921600 write-flash 0x0 \
  .pio/build/proximity-ota-heltec-v4/firmware-proximity-ota-heltec-v4-*.factory.bin
```

For subsequent firmware-only updates without touching `spiffs` or `fwstore`:

```bash
esptool --chip esp32s3 --port <COM_PORT> --baud 921600 write-flash 0x10000 \
  .pio/build/proximity-ota-heltec-v4/firmware.bin
```

### 2. Configure the Proxy Over USB

Set the proxy's LoRa region, modem preset, channel slot, role (`CLIENT_MUTE` recommended), and favorite every operator node allowed to issue commands:

```bash
meshtastic --port <COM_PORT> --set lora.region US --set lora.modem_preset MEDIUM_FAST --set lora.channel_num 18
meshtastic --port <COM_PORT> --set device.role CLIENT_MUTE
meshtastic --port <COM_PORT> --set-favorite-node <OPERATOR_NODE_ID>
```

### 3. Stage, Inspect & Manage `fwstore` Images and Profiles

`scripts/stage-proximity-ota.py` verifies archive/CRC integrity, enforces firmware limits (`MAX_STAGED_IMAGES = 16`, `MAX_RECOVERY_PROFILES = 8`), checks block-aligned LittleFS free space before packing, and prints a full inventory/capacity report after every write.

```bash
# Stage a fresh fwstore (legacy flag-only invocation defaults to 'stage')
python scripts/stage-proximity-ota.py stage \
  --zip path/to/firmware-seeed_wio_tracker_L1_Pro_1W-2.8.3-ota.zip \
  --zip path/to/firmware-rak4631-2.8.3-ota.zip \
  --profile path/to/tower-mf18.cfg \
  --port <COM_PORT>

# Inspect what is currently flashed on a node (or inside a fwstore.bin file)
python scripts/stage-proximity-ota.py list --port <COM_PORT>

# Append or overwrite (--replace) images/profiles on an already-staged node
python scripts/stage-proximity-ota.py add --port <COM_PORT> --zip path/to/firmware-t-echo-2.8.3-ota.zip
python scripts/stage-proximity-ota.py add --port <COM_PORT> --zip path/to/newer-rak4631-ota.zip --replace

# Remove specific images/profiles by 1-based slot index or slug/name
python scripts/stage-proximity-ota.py remove --port <COM_PORT> --id rak4631 --profile tower-mf18

# Wipe fwstore back to an empty valid LittleFS manifest
python scripts/stage-proximity-ota.py clear --port <COM_PORT>
```

Optional flags:

- `--image <fwstore.bin>` — read/write a LittleFS image file instead of (or in addition to) `--port` (`--flash` is accepted as an alias for `--port`)
- `--out <dir>` — keep extracted files (`/img_*.bin`, `/img_*.dat`, `/manifest.tsv`, `/profiles/*.cfg`)
- `--hw-model <int>` / `--ble-model <str>` / `--softdevice <ver>` — override metadata (single `--zip` mode)
- `--pin <4-6 digits>` — default target BLE pairing PIN stored per image (default `123456`)
- `--partition-offset` / `--partition-size` — defaults `0x230000` / `0xDD0000`
- `remove` also supports `--all-images` and `--all-profiles`

Supported auto-detected `BOARD_MAP` filename slugs:

`seeed_wio_tracker_l1_pro_1w`, `seeed_wio_tracker_l1_eink`, `seeed_wio_tracker_l1`, `rak3401`, `heltec-mesh-node-t096`, `rak4631`, `heltec_mesh_node_t114`, `t-echo-plus`, `t-echo-lite`, `t-echo-card`, `t-echo`.

#### Recovery Profile Format (`*.cfg`)

Stage up to 8 profiles (max 23-char filename stem, e.g. `tower-mf18.cfg`). Only present keys are modified during `apply`:

```ini
lora.region=US
lora.preset=MEDIUM_FAST
lora.slot=18
lora.hop=3
lora.tx=1
# lora.txpow=30
# lora.ignoremqtt=0
# ch0.name=
# ch0.psk=AQ==
# admin.key0=<base64 32B public key>
# admin.key1=<base64 32B public key>
# admin.key2=<base64 32B public key>
device.role=CLIENT
bt.pin=123456
```

---

## Access Control & Pre-Flash Verification

- **Command authentication:** Only direct PKI-encrypted `TEXT_MESSAGE_APP` DMs (`mp.pki_encrypted == true`) from nodes in `NodeDB::isFavorite()` are accepted. Non-favorite, channel, unencrypted, and emoji reaction packets are ignored.
- **Single-worker lock:** Only one BLE operation (`scan`, `info`, `get`, `set`, `apply`, `reboot`, `flash`, `clearbonds`) runs at a time (`Busy=1`). Replies are chunked (`<= 195` bytes) and paced every `2.5 s`.
- **4-layer fail-closed flash verification:**
  1. **Host staging (`stage-proximity-ota.py`):** Requires an `application` entry in `manifest.json` (rejects bootloader/SoftDevice-only zips) and checks `.bin`/`.dat` CRC-16-CCITT.
  2. **On-device pre-flight (`FirmwareStore`):** Re-reads `/img_N.dat` and streams `/img_N.bin` CRC-16 from `fwstore` before touching BLE.
  3. **`[APP]` mode target check (Layer 4):** Reads `DeviceMetadata.hw_model` over Mesh BLE and aborts with `ERR_HW_MISMATCH` before entering DFU if it differs from the staged image (`--force` overrides).
  4. **`[DFU!]` bootloader check (Layer 3):** Reads BLE DIS Model (`0x2A24`) and Firmware Revision (`0x2A26` SoftDevice `s140` version) in bootloader mode and aborts with `ERR_BL_MODEL` / `ERR_BL_SD` if mismatched (`--force` overrides). Legacy DFU version `< 5` is always rejected (`ERR_OLD_BOOTLOADER`).
- **Two-step confirmation:** `flash` returns a 4-hex-digit token valid for **60 s** (`confirm <tok>`). Pass `--yes` to skip confirmation.

---

## LoRa DM Command Reference

Send commands as direct encrypted messages to the proxy node. Target index `<t>` comes from the most recent `scan` (`1`..`8`). Image index `<i>` comes from `imgs` (`1`..`16`) or image `id` string. Default `[pin]` is `123456` (or the image's staged `--pin`), supplied either as digits or `pin=XXXXXX`.

| Command | Syntax | Description |
| --- | --- | --- |
| Help | `help` or `?` | List compact command syntax |
| Status | `status` | Show `Busy` state (`0`/`1`), free heap, scan count, staged image & profile counts |
| Images | `imgs` | List staged images (`1..N`) with size and expected SoftDevice version |
| Profiles | `profiles` | List staged recovery profiles (`1..N`) with region/preset summary |
| BLE Scan | `scan` | Scan 6.5 s for nearby Meshtastic `[APP]` and DFU bootloader `[DFU!]` nodes |
| Inspect all | `info <t> [pin]` | Read node ID, hardware model, firmware version, battery %, LoRa, device role, Ch0, admin keys, BT PIN |
| Inspect section | `get <t> <all\|lora\|device\|ch0\|admin\|bt> [pin]` | Read a single config section (`get <t> admin` prints full base64 public keys) |
| Set field | `set <t> <field> <val...> [pin=XXXXXX]` | Read-modify-write one setting on target `<t>` over BLE Admin |
| Apply profile | `apply <t> <profile> [pin]` | Atomically apply a `.cfg` recovery profile (`begin_edit_settings` ... `commit_edit_settings`) |
| Reboot target | `reboot <t> [pin]` | Send `AdminMessage.reboot_seconds = 2` to target `<t>` |
| Flash firmware | `flash <t> <i> [pin] [--force] [--yes]` | Verify and stage BLE DFU flash of image `<i>` onto target `<t>` (prompts `confirm <tok>`) |
| Confirm flash | `confirm <tok>` | Execute pending `flash` within 60 s (`confirm` requester must match `flash` requester) |
| Abort | `abort` | Clear pending confirmation if idle, or abort active BLE scan / DFU transfer mid-flight |
| Clear bonds | `clearbonds` | Wipe NimBLE NVS bond table (`ble_store_clear()`) if stale pairing keys block target connections |

### Supported `set` Fields

| Field | Value Format | Example |
| --- | --- | --- |
| `lora.region` | Region enum name (`US`, `EU_868`, `ANZ`, ...) or integer | `set 1 lora.region US 123456` |
| `lora.preset` | Preset name (`LONG_FAST`, `MEDIUM_FAST`, ...) or integer | `set 1 lora.preset MEDIUM_FAST 123456` |
| `lora.slot` | Channel slot integer (`channel_num`) | `set 1 lora.slot 18 123456` |
| `lora.hop` | Hop limit (`0..7`) | `set 1 lora.hop 3 123456` |
| `lora.tx` | `1\|0\|true\|false\|on\|off\|yes\|no` | `set 1 lora.tx 1 123456` |
| `lora.txpow` | Signed TX power integer (dBm) | `set 1 lora.txpow 22 123456` |
| `lora.ignoremqtt` | `1\|0\|true\|false\|on\|off\|yes\|no` | `set 1 lora.ignoremqtt 0 123456` |
| `ch0` | `<name\|_> <psk_b64> [pin]` (`_` preserves existing name; PSK 0/1/16/32 B base64) | `set 1 ch0 _ AQ== 123456` |
| `adminkey` | `self`, `<base64_32B_key>`, or `clear` | `set 1 adminkey self 123456` |
| `role` | Role name (`CLIENT`, `CLIENT_MUTE`, `ROUTER`, ...) or integer | `set 1 role CLIENT 123456` |
| `bt.pin` | `<4-6 digits> [current_pin]` (sets `FIXED_PIN` mode & updates PIN) | `set 1 bt.pin 654321 123456` |

> **Note:** When passing a non-default pairing PIN with numeric `set` fields (`lora.slot`, `lora.hop`, `lora.txpow`), prefer `pin=XXXXXX` or place `[pin]` at the end (`set 1 lora.slot 18 pin=654321`).

---

## Typical Field Workflows

### 1. Routine nRF52 BLE OTA Update

1. Check proxy readiness and staged inventory:
   - `status` -> `Busy=0 Heap=... Targets=0 Imgs=1 Profs=1`
   - `imgs` -> `1) seeed_wio_tracker_l1_pro_1w (722KB sd=7.3.0)`
2. Scan nearby BLE targets:
   - `scan` -> `1) de14_9855 -44dBm [APP]`
3. Inspect target before flashing:
   - `info 1 123456`
4. Start verified flash and confirm:
   - `flash 1 1 123456` -> `Flash de14_9855 (APP) w/ seeed_wio_tracker_l1_pro_1w (722KB, PIN=123456)? Reply: confirm A1B2`
   - `confirm A1B2` -> `Starting verified DFU flash...` -> `Entering DFU mode...` -> `Erasing target flash (~40s)...` -> `Flash 25%` / `50%` / `75%` -> `DONE: Flashed 'seeed_wio_tracker_l1_pro_1w' (722KB). Target rebooting.`
   - *(Typical Legacy/OTAFIX DFU transfer on 247-byte ATT MTU / 244-byte chunks runs ~15 KB/s, ~60–75 s total for a ~722 KB image.)*

### 2. Recovering a Browned-Out / Reset Node

1. `scan` -> locate target `1`
2. Inspect current settings: `info 1 123456`
3. Apply staged baseline profile and authorize your operator node for remote LoRa admin:
   - `apply 1 tower-mf18 123456`
   - `set 1 adminkey self 123456`
   - `reboot 1 123456`
4. Re-verify (`scan` -> `info 1 123456` or `get 1 lora 123456`).

### 3. Resuming a Stranded `[DFU!]` Node (After Abort, Link Drop, or Proxy Reboot)

If BLE drops or the proxy reboots mid-flash on a single-bank nRF52 update, the target remains in bootloader DFU mode:

1. `scan` -> target appears as `[DFU!]`, e.g. `1) WTLP_DFU -36dBm [DFU!]` (or `AdaDFU`).
2. Start flash directly against the `[DFU!]` index (no App PIN needed in bootloader mode):
   - `flash 1 1` -> `confirm <tok>`
3. `LegacyDfuEngine` verifies DIS Model & SoftDevice (Layer 3), automatically sends `OP_RESET` (`0x06`) if the bootloader reports `INVALID_STATE (0x02)`, drops PRN from `10` to `5` on mid-stream retries, completes the flash, and reboots the target back into `[APP]`.

---

## Common Error Codes

| Reply | Meaning & Recovery |
| --- | --- |
| `ERR_HW_MISMATCH tgt=... img=...` | Layer 4 check failed in `[APP]` mode: target `hw_model` does not match staged image. Pick the right image index (or `--force` only if intentional). |
| `ERR_BL_MODEL '...' != '...'` | Layer 3 check failed in `[DFU!]` mode: bootloader DIS Model mismatch. Pick the matching image. |
| `ERR_BL_SD s140 '...' != '...'` | Layer 3 SoftDevice mismatch between bootloader DIS firmware revision and staged image. |
| `ERR_BL_NO_DIS` | Bootloader omitted DIS service `0x180A`; pass `--force` only after confirming hardware/SoftDevice match. |
| `ERR_OLD_BOOTLOADER vN` | Bootloader DFU version `< 5`; update bootloader over USB before wireless DFU. |
| `ERR_AUTH_PIN` / `ERR_WANT_CONFIG` | Target BLE pairing or encrypted GATT write failed (wrong PIN or stale bond). Retry with the right PIN or run `clearbonds`. |
| `ERR_ABORTED` | Cancelled cleanly via `abort`. If DFU had started erasing flash, target is now in `[DFU!]` and can be resumed with `scan` -> `flash <t> <i>`. |
| `ERR_BIN_CRC` / `ERR_DAT_CRC` | Staged file in `fwstore` failed CRC-16 check; re-stage with `scripts/stage-proximity-ota.py`. |
| `Worker busy; send 'status' or 'abort'` | Another BLE command is in progress. Check `status` or cancel with `abort`. |
