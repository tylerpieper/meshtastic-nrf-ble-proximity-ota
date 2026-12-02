#include "LegacyDfuEngine.h"

#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "DebugConfiguration.h"
#include "mesh/Throttle.h"
#include <Arduino.h>
#include <algorithm>
#include <cctype>
#include <cstring>

namespace proximityota
{

namespace
{
constexpr uint8_t OP_START_DFU = 0x01;
constexpr uint8_t OP_INIT_DFU_PARAMS = 0x02;
constexpr uint8_t OP_RECEIVE_IMAGE = 0x03;
constexpr uint8_t OP_VALIDATE = 0x04;
constexpr uint8_t OP_ACTIVATE_AND_RESET = 0x05;
constexpr uint8_t OP_RESET = 0x06;
constexpr uint8_t OP_PRN_REQ = 0x08;
constexpr uint8_t OP_RESPONSE = 0x10;
constexpr uint8_t OP_PKT_RECEIPT = 0x11;

constexpr uint8_t INIT_START = 0x00;
constexpr uint8_t INIT_COMPLETE = 0x01;
constexpr uint8_t IMAGE_TYPE_APP = 0x04;

constexpr uint8_t DFU_STATUS_SUCCESS = 0x01;
constexpr uint8_t DFU_STATUS_INVALID_STATE = 0x02;

constexpr uint16_t NORMAL_PRN = 10;
constexpr uint16_t RECOVERY_PRN = 5;
constexpr uint32_t START_ERASE_TIMEOUT_MS = 90000;
constexpr uint32_t COMMAND_TIMEOUT_MS = 30000;
constexpr uint32_t VALIDATE_TIMEOUT_MS = 60000;

bool strContainsIgnoreCase(const char *haystack, const char *needle)
{
    if (!haystack || !needle || !*needle)
        return false;
    size_t nlen = strlen(needle);
    for (const char *p = haystack; *p; p++) {
        if (strncasecmp(p, needle, nlen) == 0)
            return true;
    }
    return false;
}

void parseSoftDeviceToken(const char *fwRev, char *outSd, size_t outLen)
{
    outSd[0] = '\0';
    if (!fwRev)
        return;
    const char *p = fwRev;
    while (*p) {
        if (strncasecmp(p, "s140", 4) == 0 && (p == fwRev || p[-1] == ' ') && (p[4] == ' ' || p[4] == '\t')) {
            p += 4;
            while (*p == ' ' || *p == '\t')
                p++;
            size_t i = 0;
            while (*p && *p != ' ' && *p != '\t' && i + 1 < outLen) {
                outSd[i++] = *p++;
            }
            outSd[i] = '\0';
            return;
        }
        p++;
    }
}
} // namespace

bool LegacyDfuEngine::verifyAppModeTarget(NimbleCentral &ble, BleMeshClient &meshClient, const ScannedTarget &target,
                                          const StagedImage &img, uint32_t pin, bool forceOverride, char *errBuf,
                                          size_t errLen)
{
    if (forceOverride || img.hwModel == 0)
        return true;

    NodeInfoSnapshot snap{};
    char snapErr[64]{};
    if (!meshClient.fetchSnapshot(ble, target, pin, snap, snapErr, sizeof(snapErr))) {
        snprintf(errBuf, errLen, "ERR_APP_VERIFY_%s", snapErr);
        return false;
    }

    if (snap.hasMetadata && snap.metadata.hw_model != 0 &&
        static_cast<uint16_t>(snap.metadata.hw_model) != img.hwModel) {
        snprintf(errBuf, errLen, "ERR_HW_MISMATCH tgt=%s(%u) img=%u", BleMeshClient::hwModelName(snap.metadata.hw_model),
                 (unsigned)snap.metadata.hw_model, (unsigned)img.hwModel);
        return false;
    }
    return true;
}

bool LegacyDfuEngine::triggerButtonlessDfu(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, char *errBuf,
                                           size_t errLen)
{
    if (!ble.connect(target.mac, target.addrType, 8000, false)) {
        snprintf(errBuf, errLen, "ERR_TRIG_CONNECT");
        return false;
    }

    if (!ble.initiateSecurity(pin, 10000)) {
        ble.disconnect();
        snprintf(errBuf, errLen, "ERR_AUTH_PIN");
        return false;
    }

    uint16_t svcStart = 0, svcEnd = 0;
    if (!ble.discoverService(&NimbleCentral::UUID_LEGACY_DFU_SERVICE.u, svcStart, svcEnd, 5000)) {
        ble.disconnect();
        snprintf(errBuf, errLen, "ERR_NO_DFU_SVC");
        return false;
    }

    DiscoveredChar ctrlChr{};
    if (!ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_LEGACY_DFU_CONTROL.u, ctrlChr, 3000)) {
        ble.disconnect();
        snprintf(errBuf, errLen, "ERR_NO_DFU_CTRL");
        return false;
    }

    uint16_t cccd = 0;
    if (!ble.discoverCccd(ctrlChr.valHandle, svcEnd, cccd, 3000) || !ble.enableNotify(cccd, false, 3000)) {
        ble.disconnect();
        snprintf(errBuf, errLen, "ERR_DFU_CCCD");
        return false;
    }

    const uint8_t startByte = OP_START_DFU;
    ble.writeChar(ctrlChr.valHandle, &startByte, 1, true, 3000);
    vTaskDelay(pdMS_TO_TICKS(1500));
    ble.disconnect();
    return true;
}

bool LegacyDfuEngine::verifyBootloaderIdentity(NimbleCentral &ble, const StagedImage &img, bool forceOverride, char *errBuf,
                                               size_t errLen)
{
    if (forceOverride)
        return true;

    uint16_t disStart = 0, disEnd = 0;
    if (!ble.discoverService(&NimbleCentral::UUID_DIS_SERVICE.u, disStart, disEnd, 3000)) {
        if (img.bleModel[0] != '\0') {
            snprintf(errBuf, errLen, "ERR_BL_NO_DIS (expected '%s', use --force)", img.bleModel);
            return false;
        }
        return true;
    }

    char model[36]{};
    char fwRev[48]{};
    DiscoveredChar c{};
    size_t len = 0;
    if (ble.discoverChar(disStart, disEnd, &NimbleCentral::UUID_DIS_MODEL.u, c, 2000) &&
        ble.readChar(c.valHandle, reinterpret_cast<uint8_t *>(model), sizeof(model) - 1, len, 2000)) {
        model[len] = '\0';
    }
    if (ble.discoverChar(disStart, disEnd, &NimbleCentral::UUID_DIS_FW_REV.u, c, 2000) &&
        ble.readChar(c.valHandle, reinterpret_cast<uint8_t *>(fwRev), sizeof(fwRev) - 1, len, 2000)) {
        fwRev[len] = '\0';
    }

    if (img.bleModel[0] != '\0') {
        if (model[0] == '\0' || (!strContainsIgnoreCase(model, img.bleModel) && !strContainsIgnoreCase(img.bleModel, model))) {
            snprintf(errBuf, errLen, "ERR_BL_MODEL '%s' != '%s'", model[0] ? model : "?", img.bleModel);
            return false;
        }
    }

    if (img.softDevice[0] != '\0' && fwRev[0] != '\0') {
        char sdVer[16]{};
        parseSoftDeviceToken(fwRev, sdVer, sizeof(sdVer));
        if (sdVer[0] != '\0' && strcmp(sdVer, img.softDevice) != 0) {
            snprintf(errBuf, errLen, "ERR_BL_SD s140 '%s' != '%s'", sdVer, img.softDevice);
            return false;
        }
    }

    return true;
}

bool LegacyDfuEngine::resetStaleBootloader(NimbleCentral &ble, const ScannedTarget &dfuTarget)
{
    ble.disconnect();
    vTaskDelay(pdMS_TO_TICKS(500));

    if (!ble.connect(dfuTarget.mac, dfuTarget.addrType, 8000, true))
        return false;

    uint16_t svcStart = 0, svcEnd = 0;
    DiscoveredChar ctrlChr{};
    uint16_t cccd = 0;
    if (ble.discoverService(&NimbleCentral::UUID_LEGACY_DFU_SERVICE.u, svcStart, svcEnd, 4000) &&
        ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_LEGACY_DFU_CONTROL.u, ctrlChr, 3000) &&
        ble.discoverCccd(ctrlChr.valHandle, svcEnd, cccd, 2000)) {
        ble.enableNotify(cccd, false, 2000);
        const uint8_t rst = OP_RESET;
        ble.writeChar(ctrlChr.valHandle, &rst, 1, true, 1000);
    }
    ble.disconnect();
    vTaskDelay(pdMS_TO_TICKS(1000));
    return true;
}

bool LegacyDfuEngine::awaitControlResponse(NimbleCentral &ble, uint16_t ctrlHandle, uint8_t expectedOpcode,
                                           uint32_t timeoutMs, uint8_t &outStatus, char *errBuf, size_t errLen)
{
    uint32_t startMs = millis();
    while (Throttle::isWithinTimespanMs(startMs, timeoutMs)) {
        NotifyPacket pkt{};
        if (!ble.waitNotify(pkt, 1000, ctrlHandle)) {
            if (!ble.isConnected()) {
                snprintf(errBuf, errLen, "ERR_LINK_DROP_CMD 0x%02x", expectedOpcode);
                return false;
            }
            if (ble.isAbortRequested()) {
                snprintf(errBuf, errLen, "ERR_ABORTED");
                return false;
            }
            continue;
        }
        if (pkt.len >= 3 && pkt.data[0] == OP_RESPONSE) {
            if (pkt.data[1] != expectedOpcode) {
                snprintf(errBuf, errLen, "ERR_DFU_OP_MISMATCH exp=0x%02x got=0x%02x", expectedOpcode, pkt.data[1]);
                return false;
            }
            outStatus = pkt.data[2];
            return true;
        }
    }
    snprintf(errBuf, errLen, "ERR_DFU_TIMEOUT 0x%02x", expectedOpcode);
    return false;
}

bool LegacyDfuEngine::awaitPacketReceipt(NimbleCentral &ble, uint16_t ctrlHandle, uint32_t expectedBytes,
                                         uint32_t timeoutMs, char *errBuf, size_t errLen)
{
    uint32_t startMs = millis();
    while (Throttle::isWithinTimespanMs(startMs, timeoutMs)) {
        NotifyPacket pkt{};
        if (!ble.waitNotify(pkt, 1000, ctrlHandle)) {
            if (!ble.isConnected()) {
                snprintf(errBuf, errLen, "ERR_LINK_DROP");
                return false;
            }
            if (ble.isAbortRequested()) {
                snprintf(errBuf, errLen, "ERR_ABORTED");
                return false;
            }
            continue;
        }
        if (pkt.len >= 5 && pkt.data[0] == OP_PKT_RECEIPT) {
            uint32_t rec = static_cast<uint32_t>(pkt.data[1]) | (static_cast<uint32_t>(pkt.data[2]) << 8) |
                           (static_cast<uint32_t>(pkt.data[3]) << 16) | (static_cast<uint32_t>(pkt.data[4]) << 24);
            if (rec != expectedBytes) {
                snprintf(errBuf, errLen, "ERR_PRN_MISMATCH %u!=%u", (unsigned)rec, (unsigned)expectedBytes);
                return false;
            }
            return true;
        }
        if (pkt.len >= 3 && pkt.data[0] == OP_RESPONSE && pkt.data[2] != DFU_STATUS_SUCCESS) {
            snprintf(errBuf, errLen, "ERR_DFU_STATUS op=0x%02x st=0x%02x", pkt.data[1], pkt.data[2]);
            return false;
        }
    }
    snprintf(errBuf, errLen, "ERR_PRN_TIMEOUT");
    return false;
}

LegacyDfuEngine::UploadOutcome LegacyDfuEngine::runBootloaderUpload(
    NimbleCentral &ble, FirmwareStore &store, const StagedImage &img, const uint8_t *datBuf, size_t datLen,
    uint16_t prnInterval, ProgressCallback progressCb, void *cbCtx, char *errBuf, size_t errLen, uint8_t &lastPct)
{
    lastPct = 0;

    uint16_t svcStart = 0, svcEnd = 0;
    if (!ble.discoverService(&NimbleCentral::UUID_LEGACY_DFU_SERVICE.u, svcStart, svcEnd, 5000)) {
        snprintf(errBuf, errLen, "ERR_BL_NO_DFU_SVC");
        return UploadOutcome::FATAL_ERR;
    }

    DiscoveredChar ctrlChr{}, pktChr{}, verChr{};
    if (!ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_LEGACY_DFU_CONTROL.u, ctrlChr, 3000) ||
        !ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_LEGACY_DFU_PACKET.u, pktChr, 3000)) {
        snprintf(errBuf, errLen, "ERR_BL_NO_CHRS");
        return UploadOutcome::FATAL_ERR;
    }

    if (ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_LEGACY_DFU_VERSION.u, verChr, 2000)) {
        uint8_t verBuf[4]{};
        size_t verLen = 0;
        if (ble.readChar(verChr.valHandle, verBuf, sizeof(verBuf), verLen, 2000) && verLen >= 2) {
            uint16_t dfuVer = static_cast<uint16_t>(verBuf[0]) | (static_cast<uint16_t>(verBuf[1]) << 8);
            if (dfuVer >= 1 && dfuVer < 5) {
                snprintf(errBuf, errLen, "ERR_OLD_BOOTLOADER v%u", (unsigned)dfuVer);
                return UploadOutcome::FATAL_ERR;
            }
        }
    }

    uint16_t cccd = 0;
    if (!ble.discoverCccd(ctrlChr.valHandle, svcEnd, cccd, 3000) || !ble.enableNotify(cccd, false, 3000)) {
        snprintf(errBuf, errLen, "ERR_BL_CCCD");
        return UploadOutcome::FATAL_ERR;
    }

    uint16_t mtu = ble.exchangeMtu(247, 3000);
    uint16_t rawPayload = (mtu > 23) ? static_cast<uint16_t>(mtu - 3) : 20;
    uint16_t chunkSize = std::min<uint16_t>(244, std::max<uint16_t>(20, rawPayload));
    chunkSize = static_cast<uint16_t>(chunkSize - (chunkSize % 4)); // Adafruit bootloader requires 4-byte aligned writes

    LOG_INFO("ProximityOta: Legacy DFU mtu=%u chunk=%u prn=%u", (unsigned)mtu, (unsigned)chunkSize, (unsigned)prnInterval);

    ble.clearNotifyQueue();
    if (progressCb)
        progressCb(0, 0, "Erasing target flash (~40s)...", cbCtx);

    const uint8_t startCmd[2] = {OP_START_DFU, IMAGE_TYPE_APP};
    if (!ble.writeChar(ctrlChr.valHandle, startCmd, sizeof(startCmd), true, 4000)) {
        snprintf(errBuf, errLen, "ERR_START_DFU_WRITE");
        return UploadOutcome::FATAL_ERR;
    }

    uint8_t sizes[12]{};
    sizes[8] = static_cast<uint8_t>(img.sizeBytes & 0xFF);
    sizes[9] = static_cast<uint8_t>((img.sizeBytes >> 8) & 0xFF);
    sizes[10] = static_cast<uint8_t>((img.sizeBytes >> 16) & 0xFF);
    sizes[11] = static_cast<uint8_t>((img.sizeBytes >> 24) & 0xFF);
    if (!ble.writeChar(pktChr.valHandle, sizes, sizeof(sizes), false, 3000)) {
        snprintf(errBuf, errLen, "ERR_SIZE_WRITE");
        return UploadOutcome::FATAL_ERR;
    }

    uint8_t status = 0;
    if (!awaitControlResponse(ble, ctrlChr.valHandle, OP_START_DFU, START_ERASE_TIMEOUT_MS, status, errBuf, errLen)) {
        return UploadOutcome::FATAL_ERR;
    }
    if (status == DFU_STATUS_INVALID_STATE) {
        return UploadOutcome::STALE_STATE_RESET_NEEDED;
    }
    if (status != DFU_STATUS_SUCCESS) {
        snprintf(errBuf, errLen, "ERR_START_DFU_ST 0x%02x", status);
        return UploadOutcome::FATAL_ERR;
    }

    // Init packet (.dat)
    const uint8_t initStart[2] = {OP_INIT_DFU_PARAMS, INIT_START};
    if (!ble.writeChar(ctrlChr.valHandle, initStart, sizeof(initStart), true, 3000)) {
        snprintf(errBuf, errLen, "ERR_INIT_START");
        return UploadOutcome::FATAL_ERR;
    }
    for (size_t pos = 0; pos < datLen; pos += 20) {
        size_t n = std::min<size_t>(20, datLen - pos);
        if (!ble.writeChar(pktChr.valHandle, datBuf + pos, n, false, 3000)) {
            snprintf(errBuf, errLen, "ERR_INIT_DAT");
            return UploadOutcome::FATAL_ERR;
        }
    }
    const uint8_t initDone[2] = {OP_INIT_DFU_PARAMS, INIT_COMPLETE};
    if (!ble.writeChar(ctrlChr.valHandle, initDone, sizeof(initDone), true, 3000) ||
        !awaitControlResponse(ble, ctrlChr.valHandle, OP_INIT_DFU_PARAMS, COMMAND_TIMEOUT_MS, status, errBuf, errLen) ||
        status != DFU_STATUS_SUCCESS) {
        if (errBuf[0] == '\0')
            snprintf(errBuf, errLen, "ERR_INIT_ST 0x%02x", status);
        return UploadOutcome::FATAL_ERR;
    }

    // High-throughput connection interval (7.5 - 15 ms)
    ble.updateConnParams(6, 12, 0, 600);

    const uint8_t prnReq[3] = {OP_PRN_REQ, static_cast<uint8_t>(prnInterval & 0xFF),
                               static_cast<uint8_t>((prnInterval >> 8) & 0xFF)};
    if (!ble.writeChar(ctrlChr.valHandle, prnReq, sizeof(prnReq), true, 3000)) {
        snprintf(errBuf, errLen, "ERR_PRN_REQ");
        return UploadOutcome::FATAL_ERR;
    }

    const uint8_t rxImg = OP_RECEIVE_IMAGE;
    if (!ble.writeChar(ctrlChr.valHandle, &rxImg, 1, true, 3000)) {
        snprintf(errBuf, errLen, "ERR_RX_CMD");
        return UploadOutcome::FATAL_ERR;
    }

    File binFile = store.openRead(img.binPath);
    if (!binFile) {
        snprintf(errBuf, errLen, "ERR_OPEN_BIN");
        return UploadOutcome::FATAL_ERR;
    }

    uint8_t chunk[244];
    uint32_t offset = 0;
    uint16_t pktsSincePrn = 0;
    uint32_t streamStartMs = millis();
    uint8_t nextMilestone = 25;

    while (offset < img.sizeBytes) {
        if (ble.isAbortRequested()) {
            binFile.close();
            const uint8_t rst = OP_RESET;
            ble.writeChar(ctrlChr.valHandle, &rst, 1, true, 1000);
            snprintf(errBuf, errLen, "ERR_ABORTED@%u%%", (unsigned)lastPct);
            return UploadOutcome::FATAL_ERR;
        }
        if (!ble.isConnected()) {
            binFile.close();
            snprintf(errBuf, errLen, "ERR_LINK_DROP@%u%%", (unsigned)lastPct);
            return UploadOutcome::MID_STREAM_DROP;
        }

        size_t toRead = std::min<size_t>(chunkSize, img.sizeBytes - offset);
        size_t n = binFile.read(chunk, toRead);
        if (n == 0) {
            binFile.close();
            snprintf(errBuf, errLen, "ERR_READ_BIN");
            return UploadOutcome::FATAL_ERR;
        }

        if (!ble.writeChar(pktChr.valHandle, chunk, n, false, 3000)) {
            binFile.close();
            if (!ble.isConnected()) {
                snprintf(errBuf, errLen, "ERR_LINK_DROP@%u%%", (unsigned)lastPct);
                return UploadOutcome::MID_STREAM_DROP;
            }
            snprintf(errBuf, errLen, "ERR_PKT_WRITE@%u%%", (unsigned)lastPct);
            return UploadOutcome::FATAL_ERR;
        }

        offset += static_cast<uint32_t>(n);
        pktsSincePrn++;
        lastPct = static_cast<uint8_t>((static_cast<uint64_t>(offset) * 100ULL) / img.sizeBytes);

        if (pktsSincePrn >= prnInterval && offset < img.sizeBytes) {
            if (!awaitPacketReceipt(ble, ctrlChr.valHandle, offset, COMMAND_TIMEOUT_MS, errBuf, errLen)) {
                binFile.close();
                return ble.isConnected() ? UploadOutcome::FATAL_ERR : UploadOutcome::MID_STREAM_DROP;
            }
            pktsSincePrn = 0;

            if (lastPct >= nextMilestone && nextMilestone <= 75) {
                uint32_t elapsedMs = millis() - streamStartMs;
                uint16_t kbpsX10 = (elapsedMs > 0) ? static_cast<uint16_t>((static_cast<uint64_t>(offset) * 10ULL) / elapsedMs)
                                                   : 0;
                if (progressCb)
                    progressCb(nextMilestone, kbpsX10, nullptr, cbCtx);
                nextMilestone = static_cast<uint8_t>(nextMilestone + 25);
            }
        }
    }
    binFile.close();

    if (!awaitControlResponse(ble, ctrlChr.valHandle, OP_RECEIVE_IMAGE, VALIDATE_TIMEOUT_MS, status, errBuf, errLen) ||
        status != DFU_STATUS_SUCCESS) {
        if (errBuf[0] == '\0')
            snprintf(errBuf, errLen, "ERR_RX_FINAL 0x%02x", status);
        return UploadOutcome::FATAL_ERR;
    }

    const uint8_t valCmd = OP_VALIDATE;
    if (!ble.writeChar(ctrlChr.valHandle, &valCmd, 1, true, 4000) ||
        !awaitControlResponse(ble, ctrlChr.valHandle, OP_VALIDATE, VALIDATE_TIMEOUT_MS, status, errBuf, errLen) ||
        status != DFU_STATUS_SUCCESS) {
        if (errBuf[0] == '\0')
            snprintf(errBuf, errLen, "ERR_VALIDATE 0x%02x", status);
        return UploadOutcome::FATAL_ERR;
    }

    const uint8_t actCmd = OP_ACTIVATE_AND_RESET;
    ble.writeChar(ctrlChr.valHandle, &actCmd, 1, true, 1500);
    ble.disconnect();
    return UploadOutcome::SUCCESS;
}

bool LegacyDfuEngine::executeFlash(NimbleCentral &ble, FirmwareStore &store, BleMeshClient &meshClient,
                                   const ScannedTarget &target, const StagedImage &img, uint32_t pin,
                                   bool forceVerifyOverride, ProgressCallback progressCb, void *cbCtx, char *outMsg,
                                   size_t outMsgLen)
{
    uint8_t datBuf[256]{};
    size_t datLen = 0;
    if (!store.verifyImageIntegrity(img, datBuf, sizeof(datBuf), &datLen, outMsg, outMsgLen)) {
        return false;
    }

    ScannedTarget dfuTarget = target;
    bool alreadyInDfu = target.isDfuBootloader;

    if (!alreadyInDfu) {
        if (!verifyAppModeTarget(ble, meshClient, target, img, pin, forceVerifyOverride, outMsg, outMsgLen))
            return false;

        if (progressCb)
            progressCb(0, 0, "Entering DFU mode...", cbCtx);

        if (!triggerButtonlessDfu(ble, target, pin, outMsg, outMsgLen))
            return false;

        if (!ble.scanForDfuTarget(target.mac, dfuTarget, 15000)) {
            snprintf(outMsg, outMsgLen, "ERR_DFU_NOT_FOUND_AFTER_TRIGGER");
            return false;
        }
    }

    uint16_t prn = NORMAL_PRN;
    bool resetDone = false;
    uint8_t midDropRetries = 0;
    uint8_t lastPct = 0;

    for (int attempt = 0; attempt < 4; attempt++) {
        if (ble.isAbortRequested()) {
            snprintf(outMsg, outMsgLen, "ERR_ABORTED");
            return false;
        }

        if (!ble.connect(dfuTarget.mac, dfuTarget.addrType, 8000, true)) {
            if (!ble.scanForDfuTarget(target.mac, dfuTarget, 8000) ||
                !ble.connect(dfuTarget.mac, dfuTarget.addrType, 8000, true)) {
                snprintf(outMsg, outMsgLen, "ERR_BL_CONNECT");
                return false;
            }
        }

        // Preserve bond for QuiescingBLEDfu .noinit PeerData if we just transitioned from App mode
        if (!alreadyInDfu && attempt == 0) {
            ble.initiateSecurity(pin, 4000);
            if (!ble.isConnected()) {
                if (!ble.connect(dfuTarget.mac, dfuTarget.addrType, 8000, true)) {
                    snprintf(outMsg, outMsgLen, "ERR_BL_RECONNECT");
                    return false;
                }
            }
        }

        if (!verifyBootloaderIdentity(ble, img, forceVerifyOverride, outMsg, outMsgLen)) {
            ble.disconnect();
            return false;
        }

        outMsg[0] = '\0';
        UploadOutcome outcome =
            runBootloaderUpload(ble, store, img, datBuf, datLen, prn, progressCb, cbCtx, outMsg, outMsgLen, lastPct);
        ble.disconnect();

        if (outcome == UploadOutcome::SUCCESS) {
            snprintf(outMsg, outMsgLen, "DONE: Flashed '%s' (%uKB). Target rebooting.", img.id,
                     (unsigned)(img.sizeBytes / 1024));
            return true;
        }
        if (outcome == UploadOutcome::STALE_STATE_RESET_NEEDED && !resetDone) {
            resetDone = true;
            if (progressCb)
                progressCb(0, 0, "Resetting stale DFU state...", cbCtx);
            resetStaleBootloader(ble, dfuTarget);
            ble.scanForDfuTarget(target.mac, dfuTarget, 8000);
            continue;
        }
        if (outcome == UploadOutcome::MID_STREAM_DROP && midDropRetries < 2) {
            midDropRetries++;
            prn = RECOVERY_PRN;
            if (progressCb)
                progressCb(lastPct, 0, "Link dropped; retrying (PRN=5)...", cbCtx);
            if (ble.scanForDfuTarget(target.mac, dfuTarget, 15000)) {
                resetStaleBootloader(ble, dfuTarget);
                ble.scanForDfuTarget(target.mac, dfuTarget, 8000);
                continue;
            }
            return false;
        }
        return false;
    }

    snprintf(outMsg, outMsgLen, "ERR_DFU_MAX_RETRIES");
    return false;
}

} // namespace proximityota
#endif
