#include "ProximityOtaModule.h"
#include "ProximityOta.h"

#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "DebugConfiguration.h"
#include "NodeDB.h"
#include "concurrency/NotifiedWorkerThread.h"
#include "main.h"
#include "mesh/Throttle.h"
#include <Arduino.h>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace proximityota
{

namespace
{
constexpr uint32_t TX_PACE_MS = 2500;
constexpr uint32_t CONFIRM_TTL_MS = 60000;

int tokenize(char *buf, char *tokens[], int maxTokens)
{
    int count = 0;
    char *p = buf;
    while (*p && count < maxTokens) {
        while (*p && isspace(static_cast<unsigned char>(*p)))
            p++;
        if (!*p)
            break;
        tokens[count++] = p;
        while (*p && !isspace(static_cast<unsigned char>(*p)))
            p++;
        if (*p) {
            *p = '\0';
            p++;
        }
    }
    return count;
}

bool parsePinValue(const char *s, uint32_t &outPin)
{
    if (!s || !*s)
        return false;
    size_t len = strlen(s);
    if (len < 4 || len > 6)
        return false;
    for (size_t i = 0; i < len; i++) {
        if (!isdigit(static_cast<unsigned char>(s[i])))
            return false;
    }
    outPin = static_cast<uint32_t>(strtoul(s, nullptr, 10));
    return true;
}

bool parseBoolToken(const char *s, bool &outVal)
{
    if (!s)
        return false;
    if (strcmp(s, "1") == 0 || strcasecmp(s, "true") == 0 || strcasecmp(s, "on") == 0 || strcasecmp(s, "yes") == 0) {
        outVal = true;
        return true;
    }
    if (strcmp(s, "0") == 0 || strcasecmp(s, "false") == 0 || strcasecmp(s, "off") == 0 || strcasecmp(s, "no") == 0) {
        outVal = false;
        return true;
    }
    return false;
}
} // namespace

ProximityOtaModule::ProximityOtaModule()
    : SinglePortModule("ProximityOta", meshtastic_PortNum_TEXT_MESSAGE_APP), concurrency::OSThread("ProximityOta")
{
    cmdQueue = xQueueCreate(4, sizeof(WorkerCmd));
    evtQueue = xQueueCreate(16, sizeof(WorkerEvt));
    store.mount();
    xTaskCreatePinnedToCore(ProximityOtaModule::workerTaskEntry, "ble_dfu_task", 16384, this, tskIDLE_PRIORITY + 2,
                            &workerTask, 0);
    setInterval(250);
}

void ProximityOtaModule::workerTaskEntry(void *arg)
{
    static_cast<ProximityOtaModule *>(arg)->workerLoop();
}

void ProximityOtaModule::pushEvt(const WorkerEvt &evt)
{
    if (evtQueue)
        xQueueSend(evtQueue, &evt, pdMS_TO_TICKS(500));
    setIntervalFromNow(0);
    concurrency::mainDelay.interrupt();
}

void ProximityOtaModule::dfuProgressCb(uint8_t pct, uint16_t speedKbpsX10, const char *phaseMsg, void *ctx)
{
    auto *self = static_cast<ProximityOtaModule *>(ctx);
    WorkerEvt evt{};
    evt.type = WorkerEvtType::PROGRESS;
    evt.requesterNode = self->activeRequester;
    evt.progressPct = pct;
    evt.speedKbpsX10 = speedKbpsX10;
    if (phaseMsg) {
        snprintf(evt.message, sizeof(evt.message), "%s", phaseMsg);
    } else if (speedKbpsX10 > 0) {
        snprintf(evt.message, sizeof(evt.message), "Flash %u%% (%u.%u KB/s)", (unsigned)pct,
                 (unsigned)(speedKbpsX10 / 10), (unsigned)(speedKbpsX10 % 10));
    } else {
        snprintf(evt.message, sizeof(evt.message), "Flash %u%%", (unsigned)pct);
    }
    self->pushEvt(evt);
}

void ProximityOtaModule::workerLoop()
{
    ble.setAbortFlag(&abortRequested);
    if (!ble.init()) {
        LOG_ERROR("ProximityOta: BLE Central init failed");
    }

    WorkerCmd &cmd = workerCmdScratch;
    while (true) {
        if (xQueueReceive(cmdQueue, &cmd, portMAX_DELAY) != pdTRUE)
            continue;

        workerBusy = true;
        abortRequested = false;
        activeRequester = cmd.requesterNode;

        WorkerEvt &evt = workerEvtScratch;
        memset(&evt, 0, sizeof(evt));
        evt.requesterNode = cmd.requesterNode;

        switch (cmd.type) {
        case WorkerCmdType::SCAN: {
            evt.type = WorkerEvtType::SCAN_RESULT;
            evt.targetCount = ble.scan(evt.targets, MAX_SCAN_TARGETS, 6500);
            break;
        }
        case WorkerCmdType::INFO:
        case WorkerCmdType::GET: {
            static NodeInfoSnapshot snap;
            char errBuf[96]{};
            if (meshClient.fetchSnapshot(ble, cmd.target, cmd.pin, snap, errBuf, sizeof(errBuf))) {
                evt.type = WorkerEvtType::DONE_OK;
                BleMeshClient::formatGetResponse(cmd.getSection, snap, evt.message, sizeof(evt.message));
            } else {
                evt.type = WorkerEvtType::DONE_ERR;
                snprintf(evt.message, sizeof(evt.message), "%s", errBuf);
            }
            break;
        }
        case WorkerCmdType::SET: {
            bool ok = meshClient.applySingleSetting(ble, cmd.target, cmd, evt.message, sizeof(evt.message));
            evt.type = ok ? WorkerEvtType::DONE_OK : WorkerEvtType::DONE_ERR;
            break;
        }
        case WorkerCmdType::APPLY_PROFILE: {
            bool ok = meshClient.applyProfile(ble, cmd.target, cmd.pin, cmd.profile, evt.message, sizeof(evt.message));
            evt.type = ok ? WorkerEvtType::DONE_OK : WorkerEvtType::DONE_ERR;
            break;
        }
        case WorkerCmdType::FLASH: {
            bool ok = dfuEngine.executeFlash(ble, store, meshClient, cmd.target, cmd.image, cmd.pin, cmd.force,
                                             &ProximityOtaModule::dfuProgressCb, this, evt.message,
                                             sizeof(evt.message));
            evt.type = ok ? WorkerEvtType::DONE_OK : WorkerEvtType::DONE_ERR;
            break;
        }
        case WorkerCmdType::REBOOT: {
            bool ok = meshClient.rebootTarget(ble, cmd.target, cmd.pin, evt.message, sizeof(evt.message));
            evt.type = ok ? WorkerEvtType::DONE_OK : WorkerEvtType::DONE_ERR;
            break;
        }
        case WorkerCmdType::CLEAR_BONDS: {
            ble.clearAllBonds();
            evt.type = WorkerEvtType::DONE_OK;
            snprintf(evt.message, sizeof(evt.message), "OK: BLE bonds cleared");
            break;
        }
        default:
            evt.type = WorkerEvtType::DONE_ERR;
            snprintf(evt.message, sizeof(evt.message), "ERR_UNKNOWN_CMD");
            break;
        }

        workerBusy = false;
        pushEvt(evt);
    }
}

ProcessMessage ProximityOtaModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (mp.to != nodeDB->getNodeNum() || mp.from == 0 || !mp.pki_encrypted)
        return ProcessMessage::CONTINUE;

    if (!nodeDB->isFavorite(mp.from)) {
        LOG_WARN("ProximityOta: Ignoring non-favorite PKI DM from !%08x", (unsigned)mp.from);
        return ProcessMessage::CONTINUE;
    }

    if (mp.decoded.payload.size == 0 || mp.decoded.emoji != 0)
        return ProcessMessage::CONTINUE;

    char cmdBuf[240];
    size_t n = std::min<size_t>(mp.decoded.payload.size, sizeof(cmdBuf) - 1);
    memcpy(cmdBuf, mp.decoded.payload.bytes, n);
    cmdBuf[n] = '\0';

    const uint8_t *pubKey = nullptr;
    size_t pubKeyLen = 0;
    if (mp.public_key.size == 32) {
        pubKey = mp.public_key.bytes;
        pubKeyLen = 32;
    } else {
        auto *senderNode = nodeDB->getMeshNode(mp.from);
        if (senderNode && senderNode->public_key.size == 32) {
            pubKey = senderNode->public_key.bytes;
            pubKeyLen = 32;
        }
    }

    handleCommand(mp.from, pubKey, pubKeyLen, cmdBuf);
    return ProcessMessage::CONTINUE;
}

bool ProximityOtaModule::resolveTarget(const char *tok, ScannedTarget &out) const
{
    if (!tok || !*tok)
        return false;
    char *end = nullptr;
    unsigned long idx = strtoul(tok, &end, 10);
    if (end == tok || *end != '\0' || idx == 0 || idx > lastScanCount)
        return false;
    out = lastScan[idx - 1];
    return out.isValid;
}

bool ProximityOtaModule::parsePinToken(const char *tok, uint32_t &outPin) const
{
    if (!tok)
        return false;
    if (strncasecmp(tok, "pin=", 4) == 0)
        return parsePinValue(tok + 4, outPin);
    return parsePinValue(tok, outPin);
}

void ProximityOtaModule::handleCommand(uint32_t fromNode, const uint8_t *senderPubKey, size_t keyLen, char *cmdText)
{
    char *argv[10]{};
    int argc = tokenize(cmdText, argv, 10);
    if (argc == 0)
        return;

    const char *op = argv[0];

    if (strcasecmp(op, "help") == 0 || strcmp(op, "?") == 0) {
        enqueueReply(fromNode,
                     "Cmds: scan | imgs | profiles | info <t> [pin]\n"
                     "get <t> <all|lora|device|ch0|admin|bt> [pin]\n"
                     "set <t> <field> <val> [pin]\n"
                     "apply <t> <prof> [pin] | reboot <t>\n"
                     "flash <t> <i> [pin] [--force] [--yes]\n"
                     "confirm <tok> | abort | status | clearbonds");
        return;
    }

    if (strcasecmp(op, "status") == 0) {
        char buf[196];
        snprintf(buf, sizeof(buf), "Busy=%u Heap=%lu Targets=%u Imgs=%u Profs=%u", workerBusy.load() ? 1u : 0u,
                 (unsigned long)ESP.getFreeHeap(), (unsigned)lastScanCount, (unsigned)store.getImageCount(),
                 (unsigned)store.getProfileCount());
        enqueueReply(fromNode, buf);
        return;
    }

    if (strcasecmp(op, "abort") == 0) {
        pendingConfirm.active = false;
        if (workerBusy.load()) {
            abortRequested = true;
            enqueueReply(fromNode, "Aborting active BLE operation...");
        } else {
            enqueueReply(fromNode, "Idle (nothing to abort)");
        }
        return;
    }

    if (strcasecmp(op, "imgs") == 0) {
        if (store.getImageCount() == 0) {
            enqueueReply(fromNode, "No staged images in fwstore");
            return;
        }
        char msg[512]{};
        size_t pos = 0;
        for (size_t i = 1; i <= store.getImageCount(); i++) {
            const StagedImage *img = store.getImage(i);
            int w = snprintf(msg + pos, sizeof(msg) - pos, "%u) %s (%uKB sd=%s)\n", (unsigned)i, img->id,
                             (unsigned)(img->sizeBytes / 1024), img->softDevice[0] ? img->softDevice : "?");
            if (w > 0)
                pos = std::min(sizeof(msg) - 1, pos + static_cast<size_t>(w));
        }
        enqueueReply(fromNode, msg);
        return;
    }

    if (strcasecmp(op, "profiles") == 0) {
        if (store.getProfileCount() == 0) {
            enqueueReply(fromNode, "No recovery profiles in fwstore");
            return;
        }
        char msg[320]{};
        size_t pos = 0;
        for (size_t i = 0; i < store.getProfileCount(); i++) {
            const RecoveryProfile *p = store.getProfile(i);
            int w = snprintf(msg + pos, sizeof(msg) - pos, "%u) %s (%s/%s)\n", (unsigned)(i + 1), p->name,
                             p->hasRegion ? BleMeshClient::regionName(p->region) : "-",
                             p->hasPreset ? BleMeshClient::presetName(p->preset) : "-");
            if (w > 0)
                pos = std::min(sizeof(msg) - 1, pos + static_cast<size_t>(w));
        }
        enqueueReply(fromNode, msg);
        return;
    }

    if (strcasecmp(op, "confirm") == 0) {
        if (!pendingConfirm.active || !Throttle::isWithinTimespanMs(pendingConfirm.createdMs, CONFIRM_TTL_MS)) {
            pendingConfirm.active = false;
            enqueueReply(fromNode, "No active confirmation (expired or none pending)");
            return;
        }
        if (pendingConfirm.requester != fromNode || argc < 2 || strcasecmp(argv[1], pendingConfirm.token) != 0) {
            enqueueReply(fromNode, "Confirm token mismatch");
            return;
        }
        if (workerBusy.load()) {
            enqueueReply(fromNode, "Worker busy; try again or send 'abort'");
            return;
        }
        WorkerCmd cmd = pendingConfirm.cmd;
        pendingConfirm.active = false;
        xQueueSend(cmdQueue, &cmd, 0);
        enqueueReply(fromNode, "Starting verified DFU flash...");
        return;
    }

    if (workerBusy.load()) {
        enqueueReply(fromNode, "Worker busy; send 'status' or 'abort'");
        return;
    }

    WorkerCmd cmd{};
    cmd.requesterNode = fromNode;

    if (strcasecmp(op, "scan") == 0) {
        cmd.type = WorkerCmdType::SCAN;
        xQueueSend(cmdQueue, &cmd, 0);
        enqueueReply(fromNode, "Scanning BLE (6.5s)...", false);
        return;
    }

    if (strcasecmp(op, "clearbonds") == 0) {
        cmd.type = WorkerCmdType::CLEAR_BONDS;
        xQueueSend(cmdQueue, &cmd, 0);
        return;
    }

    if (strcasecmp(op, "info") == 0 || strcasecmp(op, "get") == 0) {
        if (argc < 2 || !resolveTarget(argv[1], cmd.target)) {
            enqueueReply(fromNode, "ERR: invalid target index (run 'scan' first)");
            return;
        }
        cmd.type = (strcasecmp(op, "info") == 0) ? WorkerCmdType::INFO : WorkerCmdType::GET;
        cmd.getSection = GetSection::ALL;
        int nextArg = 2;
        if (strcasecmp(op, "get") == 0) {
            if (argc < 3) {
                enqueueReply(fromNode, "Usage: get <t> <all|lora|device|ch0|admin|bt> [pin]");
                return;
            }
            if (strcasecmp(argv[2], "all") == 0)
                cmd.getSection = GetSection::ALL;
            else if (strcasecmp(argv[2], "lora") == 0)
                cmd.getSection = GetSection::LORA;
            else if (strcasecmp(argv[2], "device") == 0)
                cmd.getSection = GetSection::DEVICE;
            else if (strcasecmp(argv[2], "ch0") == 0)
                cmd.getSection = GetSection::CH0;
            else if (strcasecmp(argv[2], "admin") == 0)
                cmd.getSection = GetSection::ADMIN;
            else if (strcasecmp(argv[2], "bt") == 0)
                cmd.getSection = GetSection::BT;
            else {
                enqueueReply(fromNode, "Unknown section (use all|lora|device|ch0|admin|bt)");
                return;
            }
            nextArg = 3;
        }
        if (argc > nextArg) {
            uint32_t p = DEFAULT_TARGET_PIN;
            if (parsePinToken(argv[nextArg], p)) {
                cmd.pin = p;
                cmd.hasExplicitPin = true;
            }
        }
        xQueueSend(cmdQueue, &cmd, 0);
        enqueueReply(fromNode, "Reading target via BLE...", false);
        return;
    }

    if (strcasecmp(op, "reboot") == 0) {
        if (argc < 2 || !resolveTarget(argv[1], cmd.target)) {
            enqueueReply(fromNode, "Usage: reboot <t> [pin]");
            return;
        }
        if (argc >= 3)
            parsePinToken(argv[2], cmd.pin);
        cmd.type = WorkerCmdType::REBOOT;
        xQueueSend(cmdQueue, &cmd, 0);
        return;
    }

    if (strcasecmp(op, "apply") == 0) {
        if (argc < 3 || !resolveTarget(argv[1], cmd.target)) {
            enqueueReply(fromNode, "Usage: apply <t> <profile> [pin]");
            return;
        }
        const RecoveryProfile *prof = store.findProfile(argv[2]);
        if (!prof) {
            enqueueReply(fromNode, "ERR: profile not found (run 'profiles')");
            return;
        }
        cmd.type = WorkerCmdType::APPLY_PROFILE;
        cmd.profile = *prof;
        if (argc >= 4)
            parsePinToken(argv[3], cmd.pin);
        xQueueSend(cmdQueue, &cmd, 0);
        enqueueReply(fromNode, "Applying recovery profile...", false);
        return;
    }

    if (strcasecmp(op, "set") == 0) {
        if (argc < 4 || !resolveTarget(argv[1], cmd.target)) {
            enqueueReply(fromNode, "Usage: set <t> <field> <val...> [pin=XXXXXX]");
            return;
        }
        cmd.type = WorkerCmdType::SET;
        const char *field = argv[2];
        const char *val = argv[3];

        // Scan trailing args for optional pin=XXXXXX (or trailing PIN for non-numeric fields)
        uint32_t maybePin = 0;
        if (argc >= 5 && parsePinToken(argv[argc - 1], maybePin) && strcasecmp(field, "bt.pin") != 0) {
            cmd.pin = maybePin;
            cmd.hasExplicitPin = true;
        }

        if (strcasecmp(field, "lora.region") == 0) {
            meshtastic_Config_LoRaConfig_RegionCode r{};
            if (!BleMeshClient::parseRegion(val, r)) {
                enqueueReply(fromNode, "ERR: unknown region (e.g. US, EU_868, ANZ)");
                return;
            }
            cmd.setField = SetField::LORA_REGION;
            cmd.numVal = r;
        } else if (strcasecmp(field, "lora.preset") == 0) {
            meshtastic_Config_LoRaConfig_ModemPreset p{};
            if (!BleMeshClient::parsePreset(val, p)) {
                enqueueReply(fromNode, "ERR: unknown preset (e.g. LONG_FAST, MEDIUM_FAST)");
                return;
            }
            cmd.setField = SetField::LORA_PRESET;
            cmd.numVal = p;
        } else if (strcasecmp(field, "lora.slot") == 0) {
            cmd.setField = SetField::LORA_SLOT;
            cmd.numVal = static_cast<uint32_t>(strtoul(val, nullptr, 10));
        } else if (strcasecmp(field, "lora.hop") == 0) {
            cmd.setField = SetField::LORA_HOP;
            cmd.numVal = std::min<uint32_t>(7, static_cast<uint32_t>(strtoul(val, nullptr, 10)));
        } else if (strcasecmp(field, "lora.tx") == 0) {
            if (!parseBoolToken(val, cmd.boolVal)) {
                enqueueReply(fromNode, "ERR: lora.tx expects 1|0|true|false");
                return;
            }
            cmd.setField = SetField::LORA_TX;
        } else if (strcasecmp(field, "lora.txpow") == 0) {
            cmd.setField = SetField::LORA_TXPOW;
            cmd.signedVal = static_cast<int32_t>(strtol(val, nullptr, 10));
        } else if (strcasecmp(field, "lora.ignoremqtt") == 0) {
            if (!parseBoolToken(val, cmd.boolVal)) {
                enqueueReply(fromNode, "ERR: lora.ignoremqtt expects 1|0");
                return;
            }
            cmd.setField = SetField::LORA_IGNOREMQTT;
        } else if (strcasecmp(field, "role") == 0) {
            meshtastic_Config_DeviceConfig_Role role{};
            if (!BleMeshClient::parseRole(val, role)) {
                enqueueReply(fromNode, "ERR: unknown role (e.g. CLIENT, ROUTER, CLIENT_MUTE)");
                return;
            }
            cmd.setField = SetField::ROLE;
            cmd.numVal = role;
        } else if (strcasecmp(field, "bt.pin") == 0) {
            uint32_t newPin = 0;
            if (!parsePinValue(val, newPin)) {
                enqueueReply(fromNode, "ERR: bt.pin expects 4-6 digits");
                return;
            }
            cmd.setField = SetField::BT_PIN;
            cmd.numVal = newPin;
            if (argc >= 5 && parsePinToken(argv[4], maybePin))
                cmd.pin = maybePin;
        } else if (strcasecmp(field, "adminkey") == 0) {
            if (strcasecmp(val, "clear") == 0) {
                cmd.setField = SetField::ADMIN_KEY_CLEAR;
            } else if (strcasecmp(val, "self") == 0) {
                if (!senderPubKey || keyLen != 32) {
                    enqueueReply(fromNode, "ERR: operator public key unavailable");
                    return;
                }
                cmd.setField = SetField::ADMIN_KEY;
                memcpy(cmd.keyBytes, senderPubKey, 32);
                cmd.keyLen = 32;
            } else {
                size_t decLen = 0;
                if (!FirmwareStore::parseBase64(val, cmd.keyBytes, sizeof(cmd.keyBytes), &decLen) || decLen != 32) {
                    enqueueReply(fromNode, "ERR: adminkey expects base64(32B), 'self', or 'clear'");
                    return;
                }
                cmd.setField = SetField::ADMIN_KEY;
                cmd.keyLen = 32;
            }
        } else if (strcasecmp(field, "ch0") == 0) {
            if (argc < 5) {
                enqueueReply(fromNode, "Usage: set <t> ch0 <name|_> <psk_b64> [pin]");
                return;
            }
            cmd.setField = SetField::CH0;
            if (strcmp(val, "_") != 0)
                strncpy(cmd.strVal, val, sizeof(cmd.strVal) - 1);
            size_t decLen = 0;
            if (!FirmwareStore::parseBase64(argv[4], cmd.keyBytes, sizeof(cmd.keyBytes), &decLen) ||
                (decLen != 0 && decLen != 1 && decLen != 16 && decLen != 32)) {
                enqueueReply(fromNode, "ERR: ch0 psk must be base64 of 0, 1, 16, or 32 bytes");
                return;
            }
            cmd.keyLen = static_cast<uint8_t>(decLen);
        } else {
            enqueueReply(fromNode,
                         "Unknown field. Use: lora.region|lora.preset|lora.slot|lora.hop|lora.tx|lora.txpow|"
                         "lora.ignoremqtt|ch0|adminkey|role|bt.pin");
            return;
        }

        xQueueSend(cmdQueue, &cmd, 0);
        enqueueReply(fromNode, "Updating target setting...", false);
        return;
    }

    if (strcasecmp(op, "flash") == 0) {
        if (argc < 3 || !resolveTarget(argv[1], cmd.target)) {
            enqueueReply(fromNode, "Usage: flash <t> <i> [pin] [--force] [--yes]");
            return;
        }
        const StagedImage *img = store.findImageById(argv[2]);
        if (!img) {
            enqueueReply(fromNode, "ERR: image not found (run 'imgs')");
            return;
        }
        cmd.type = WorkerCmdType::FLASH;
        cmd.image = *img;
        cmd.pin = img->defaultPin;

        bool skipConfirm = false;
        for (int i = 3; i < argc; i++) {
            if (strcasecmp(argv[i], "--force") == 0)
                cmd.force = true;
            else if (strcasecmp(argv[i], "--yes") == 0)
                skipConfirm = true;
            else {
                uint32_t p = 0;
                if (parsePinToken(argv[i], p)) {
                    cmd.pin = p;
                    cmd.hasExplicitPin = true;
                }
            }
        }

        if (skipConfirm) {
            xQueueSend(cmdQueue, &cmd, 0);
            enqueueReply(fromNode, "Starting verified DFU flash...");
            return;
        }

        uint32_t tokNum = (millis() ^ fromNode ^ img->sizeBytes) & 0xFFFFu;
        pendingConfirm.active = true;
        pendingConfirm.requester = fromNode;
        pendingConfirm.createdMs = millis();
        pendingConfirm.cmd = cmd;
        snprintf(pendingConfirm.token, sizeof(pendingConfirm.token), "%04X", (unsigned)tokNum);

        char macStr[20];
        formatMac(cmd.target.mac, macStr, sizeof(macStr));
        char prompt[196];
        snprintf(prompt, sizeof(prompt), "Flash %s (%s) w/ %s (%uKB, PIN=%06lu)%s? Reply: confirm %s",
                 cmd.target.name[0] ? cmd.target.name : macStr, cmd.target.isDfuBootloader ? "DFU!" : "APP", img->id,
                 (unsigned)(img->sizeBytes / 1024), (unsigned long)cmd.pin, cmd.force ? " [FORCE]" : "",
                 pendingConfirm.token);
        enqueueReply(fromNode, prompt);
        return;
    }

    enqueueReply(fromNode, "Unknown cmd. Send 'help'");
}

void ProximityOtaModule::enqueueReply(uint32_t toNode, const char *text, bool wantAck)
{
    if (!text || !*text || toNode == 0)
        return;

    size_t total = strlen(text);
    size_t offset = 0;
    while (offset < total) {
        if (txCount >= TX_QUEUE_CAP) {
            // Drop oldest if queue fills
            txHead = (txHead + 1) % TX_QUEUE_CAP;
            txCount--;
        }

        size_t chunkLen = std::min<size_t>(MAX_DM_REPLY_LEN, total - offset);
        if (offset + chunkLen < total) {
            // Prefer splitting on newline or space
            size_t split = chunkLen;
            while (split > MAX_DM_REPLY_LEN / 2 && text[offset + split - 1] != '\n' && text[offset + split - 1] != ' ') {
                split--;
            }
            if (split > MAX_DM_REPLY_LEN / 2)
                chunkLen = split;
        }

        size_t tail = (txHead + txCount) % TX_QUEUE_CAP;
        txQueue[tail].to = toNode;
        txQueue[tail].wantAck = wantAck;
        memcpy(txQueue[tail].text, text + offset, chunkLen);
        txQueue[tail].text[chunkLen] = '\0';
        txCount++;
        offset += chunkLen;
        while (offset < total && (text[offset] == '\n' || text[offset] == ' '))
            offset++;
    }
}

void ProximityOtaModule::drainWorkerEvents()
{
    if (!evtQueue)
        return;

    static WorkerEvt evt;
    while (xQueueReceive(evtQueue, &evt, 0) == pdTRUE) {
        switch (evt.type) {
        case WorkerEvtType::SCAN_RESULT: {
            lastScanCount = std::min(evt.targetCount, MAX_SCAN_TARGETS);
            for (size_t i = 0; i < lastScanCount; i++) {
                lastScan[i] = evt.targets[i];
            }
            if (lastScanCount == 0) {
                enqueueReply(evt.requesterNode, "BLE Scan: no Meshtastic/DFU targets found");
                break;
            }
            char msg[768]{};
            size_t pos = 0;
            int hdr = snprintf(msg, sizeof(msg), "BLE Scan (%u):\n", (unsigned)lastScanCount);
            if (hdr > 0)
                pos = static_cast<size_t>(hdr);
            for (size_t i = 0; i < lastScanCount && pos < sizeof(msg) - 1; i++) {
                char macStr[20];
                formatMac(lastScan[i].mac, macStr, sizeof(macStr));
                const char *tag = lastScan[i].isDfuBootloader ? "DFU!" : "APP";
                const char *disp = lastScan[i].name[0] ? lastScan[i].name : macStr;
                int w = snprintf(msg + pos, sizeof(msg) - pos, "%u) %s %ddBm [%s]\n", (unsigned)(i + 1), disp,
                                 (int)lastScan[i].rssi, tag);
                if (w > 0)
                    pos = std::min(sizeof(msg) - 1, pos + static_cast<size_t>(w));
            }
            enqueueReply(evt.requesterNode, msg);
            break;
        }
        case WorkerEvtType::PROGRESS:
            enqueueReply(evt.requesterNode, evt.message, false);
            break;
        case WorkerEvtType::TEXT_REPLY:
        case WorkerEvtType::DONE_OK:
        case WorkerEvtType::DONE_ERR:
            enqueueReply(evt.requesterNode, evt.message, true);
            break;
        default:
            break;
        }
    }
}

void ProximityOtaModule::flushTxQueue()
{
    if (txCount == 0)
        return;
    if (lastTxMs != 0 && !Throttle::hasElapsed(lastTxMs, TX_PACE_MS))
        return;

    const PendingDm &dm = txQueue[txHead];
    meshtastic_MeshPacket *p = allocDataPacket();
    if (!p)
        return;

    p->to = dm.to;
    p->pki_encrypted = true;
    p->want_ack = dm.wantAck;
    p->decoded.want_response = false;
    size_t len = strlen(dm.text);
    if (len > sizeof(p->decoded.payload.bytes))
        len = sizeof(p->decoded.payload.bytes);
    p->decoded.payload.size = static_cast<pb_size_t>(len);
    memcpy(p->decoded.payload.bytes, dm.text, len);

    service->sendToMesh(p);
    lastTxMs = millis() | 1;
    txHead = (txHead + 1) % TX_QUEUE_CAP;
    txCount--;
}

int32_t ProximityOtaModule::runOnce()
{
    drainWorkerEvents();
    flushTxQueue();
    return (txCount > 0) ? 500 : 250;
}

} // namespace proximityota

void setupProximityOta()
{
    new proximityota::ProximityOtaModule();
}

#else
void setupProximityOta() {}
#endif
