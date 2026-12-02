#include "FirmwareStore.h"

#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "BleMeshClient.h"
#include "DebugConfiguration.h"
#include <mbedtls/base64.h>
#include <cstdlib>
#include <cstring>

#ifndef PROXIMITY_OTA_FWSTORE_LABEL
#define PROXIMITY_OTA_FWSTORE_LABEL "fwstore"
#endif

namespace proximityota
{

namespace
{
constexpr size_t MAX_LEGACY_DAT_LEN = 256;
constexpr size_t VERIFY_CHUNK_SIZE = 1024;

void trimInPlace(char *s)
{
    if (!s)
        return;
    size_t len = strlen(s);
    while (len > 0 && (s[len - 1] == '\r' || s[len - 1] == '\n' || s[len - 1] == ' ' || s[len - 1] == '\t')) {
        s[--len] = '\0';
    }
    char *start = s;
    while (*start == ' ' || *start == '\t') {
        start++;
    }
    if (start != s) {
        memmove(s, start, strlen(start) + 1);
    }
}
} // namespace

bool FirmwareStore::mount()
{
    if (mounted)
        return true;

    if (!fwFS.begin(false, "/fw", 4, PROXIMITY_OTA_FWSTORE_LABEL)) {
        LOG_WARN("ProximityOta: fwstore mount failed (label=%s)", PROXIMITY_OTA_FWSTORE_LABEL);
        return false;
    }

    mounted = true;
    LOG_INFO("ProximityOta: fwstore mounted (%u/%u bytes used)", (unsigned)fwFS.usedBytes(), (unsigned)fwFS.totalBytes());
    return reload();
}

bool FirmwareStore::reload()
{
    if (!mounted)
        return false;
    loadManifest();
    loadProfiles();
    return true;
}

const StagedImage *FirmwareStore::getImage(size_t oneBasedIndex) const
{
    if (oneBasedIndex == 0 || oneBasedIndex > imageCount)
        return nullptr;
    return &images[oneBasedIndex - 1];
}

const StagedImage *FirmwareStore::findImageById(const char *idOrIdx) const
{
    if (!idOrIdx || !*idOrIdx)
        return nullptr;

    char *end = nullptr;
    unsigned long idx = strtoul(idOrIdx, &end, 10);
    if (end != idOrIdx && *end == '\0' && idx >= 1 && idx <= imageCount) {
        return &images[idx - 1];
    }

    for (size_t i = 0; i < imageCount; i++) {
        if (strcasecmp(images[i].id, idOrIdx) == 0)
            return &images[i];
    }
    return nullptr;
}

const RecoveryProfile *FirmwareStore::getProfile(size_t zeroBasedIndex) const
{
    if (zeroBasedIndex >= profileCount)
        return nullptr;
    return &profiles[zeroBasedIndex];
}

const RecoveryProfile *FirmwareStore::findProfile(const char *nameOrIdx) const
{
    if (!nameOrIdx || !*nameOrIdx)
        return nullptr;

    char *end = nullptr;
    unsigned long idx = strtoul(nameOrIdx, &end, 10);
    if (end != nameOrIdx && *end == '\0' && idx >= 1 && idx <= profileCount) {
        return &profiles[idx - 1];
    }

    for (size_t i = 0; i < profileCount; i++) {
        if (strcasecmp(profiles[i].name, nameOrIdx) == 0)
            return &profiles[i];
    }
    return nullptr;
}

File FirmwareStore::openRead(const char *path)
{
    if (!mounted || !path)
        return File();
    return fwFS.open(path, "r");
}

uint16_t FirmwareStore::crc16Ccitt(uint16_t init, const uint8_t *data, size_t len)
{
    uint16_t crc = init;
    for (size_t i = 0; i < len; i++) {
        uint8_t x = static_cast<uint8_t>((crc >> 8) ^ data[i]);
        x ^= static_cast<uint8_t>(x >> 4);
        crc = static_cast<uint16_t>((crc << 8) ^ (static_cast<uint16_t>(x) << 12) ^ (static_cast<uint16_t>(x) << 5) ^
                                    static_cast<uint16_t>(x));
    }
    return crc;
}

bool FirmwareStore::parseBase64(const char *b64, uint8_t *out, size_t maxOut, size_t *outLen)
{
    if (!b64 || !out || !outLen)
        return false;
    size_t actual = 0;
    int rc = mbedtls_base64_decode(out, maxOut, &actual, reinterpret_cast<const unsigned char *>(b64), strlen(b64));
    if (rc != 0)
        return false;
    *outLen = actual;
    return true;
}

void FirmwareStore::encodeBase64(const uint8_t *in, size_t inLen, char *out, size_t maxOut)
{
    if (!out || maxOut == 0)
        return;
    out[0] = '\0';
    size_t olen = 0;
    if (mbedtls_base64_encode(reinterpret_cast<unsigned char *>(out), maxOut, &olen, in, inLen) == 0 && olen < maxOut) {
        out[olen] = '\0';
    }
}

bool FirmwareStore::loadManifest()
{
    imageCount = 0;
    File f = fwFS.open("/manifest.tsv", "r");
    if (!f) {
        LOG_WARN("ProximityOta: /manifest.tsv not found in fwstore");
        return false;
    }

    char line[320];
    while (f.available() && imageCount < MAX_STAGED_IMAGES) {
        size_t len = f.readBytesUntil('\n', line, sizeof(line) - 1);
        line[len] = '\0';
        trimInPlace(line);
        if (line[0] == '\0' || line[0] == '#')
            continue;

        // Tab-delimited: id, binPath, datPath, size, crc16(hex), hwModel, bleModel, softDevice, sha256, pin
        char *fields[10]{};
        size_t fIdx = 0;
        char *p = line;
        fields[fIdx++] = p;
        while (*p && fIdx < 10) {
            if (*p == '\t') {
                *p = '\0';
                fields[fIdx++] = p + 1;
            }
            p++;
        }
        if (fIdx < 8)
            continue;

        StagedImage &img = images[imageCount];
        memset(&img, 0, sizeof(img));
        img.index = static_cast<uint8_t>(imageCount + 1);
        strncpy(img.id, fields[0], sizeof(img.id) - 1);
        strncpy(img.binPath, fields[1], sizeof(img.binPath) - 1);
        strncpy(img.datPath, fields[2], sizeof(img.datPath) - 1);
        img.sizeBytes = static_cast<uint32_t>(strtoul(fields[3], nullptr, 10));
        img.expectedCrc16 = static_cast<uint16_t>(strtoul(fields[4], nullptr, 16));
        img.hwModel = static_cast<uint16_t>(strtoul(fields[5], nullptr, 10));
        strncpy(img.bleModel, fields[6], sizeof(img.bleModel) - 1);
        strncpy(img.softDevice, fields[7], sizeof(img.softDevice) - 1);
        if (fIdx > 8)
            strncpy(img.sha256, fields[8], sizeof(img.sha256) - 1);
        img.defaultPin = (fIdx > 9 && fields[9][0] != '\0') ? static_cast<uint32_t>(strtoul(fields[9], nullptr, 10))
                                                           : DEFAULT_TARGET_PIN;
        imageCount++;
    }
    f.close();
    LOG_INFO("ProximityOta: loaded %u staged images", (unsigned)imageCount);
    return true;
}

bool FirmwareStore::loadProfiles()
{
    profileCount = 0;
    File dir = fwFS.open("/profiles");
    if (!dir || !dir.isDirectory()) {
        return true;
    }

    File entry = dir.openNextFile();
    while (entry && profileCount < MAX_RECOVERY_PROFILES) {
        if (!entry.isDirectory()) {
            const char *fullName = entry.name();
            const char *base = strrchr(fullName, '/');
            base = base ? base + 1 : fullName;
            char baseCopy[48]{};
            strncpy(baseCopy, base, sizeof(baseCopy) - 1);
            size_t blen = strlen(baseCopy);
            if (blen > 4 && strcmp(baseCopy + blen - 4, ".cfg") == 0) {
                char path[64];
                if (fullName[0] == '/')
                    snprintf(path, sizeof(path), "%s", fullName);
                else
                    snprintf(path, sizeof(path), "/profiles/%s", baseCopy);
                entry.close();
                RecoveryProfile prof{};
                if (parseProfileFile(path, baseCopy, prof)) {
                    profiles[profileCount++] = prof;
                }
                entry = dir.openNextFile();
                continue;
            }
        }
        entry.close();
        entry = dir.openNextFile();
    }
    dir.close();
    LOG_INFO("ProximityOta: loaded %u recovery profiles", (unsigned)profileCount);
    return true;
}

bool FirmwareStore::parseProfileFile(const char *path, const char *filename, RecoveryProfile &out)
{
    File f = fwFS.open(path, "r");
    if (!f)
        return false;

    memset(&out, 0, sizeof(out));
    strncpy(out.name, filename, sizeof(out.name) - 1);
    char *dot = strrchr(out.name, '.');
    if (dot)
        *dot = '\0';

    char line[192];
    while (f.available()) {
        size_t len = f.readBytesUntil('\n', line, sizeof(line) - 1);
        line[len] = '\0';
        trimInPlace(line);
        if (line[0] == '\0' || line[0] == '#')
            continue;

        char *eq = strchr(line, '=');
        if (!eq)
            continue;
        *eq = '\0';
        char *key = line;
        char *val = eq + 1;
        trimInPlace(key);
        trimInPlace(val);

        if (strcmp(key, "lora.region") == 0) {
            out.hasRegion = BleMeshClient::parseRegion(val, out.region);
        } else if (strcmp(key, "lora.preset") == 0) {
            out.hasPreset = BleMeshClient::parsePreset(val, out.preset);
        } else if (strcmp(key, "lora.slot") == 0) {
            out.slot = static_cast<uint16_t>(strtoul(val, nullptr, 10));
            out.hasSlot = true;
        } else if (strcmp(key, "lora.hop") == 0) {
            out.hop = static_cast<uint32_t>(strtoul(val, nullptr, 10));
            out.hasHop = true;
        } else if (strcmp(key, "lora.tx") == 0) {
            out.txEnabled = (strcmp(val, "1") == 0 || strcasecmp(val, "true") == 0);
            out.hasTxEnabled = true;
        } else if (strcmp(key, "lora.txpow") == 0) {
            out.txPower = static_cast<int8_t>(strtol(val, nullptr, 10));
            out.hasTxPower = true;
        } else if (strcmp(key, "lora.ignoremqtt") == 0) {
            out.ignoreMqtt = (strcmp(val, "1") == 0 || strcasecmp(val, "true") == 0);
            out.hasIgnoreMqtt = true;
        } else if (strcmp(key, "ch0.name") == 0) {
            strncpy(out.ch0Name, val, sizeof(out.ch0Name) - 1);
            out.hasCh0Name = true;
        } else if (strcmp(key, "ch0.psk") == 0) {
            size_t decodedLen = 0;
            if (parseBase64(val, out.ch0Psk, sizeof(out.ch0Psk), &decodedLen) &&
                (decodedLen == 0 || decodedLen == 1 || decodedLen == 16 || decodedLen == 32)) {
                out.ch0PskLen = static_cast<uint8_t>(decodedLen);
                out.hasCh0Psk = true;
            }
        } else if (strncmp(key, "admin.key", 9) == 0 && out.adminKeyCount < 3) {
            size_t decodedLen = 0;
            if (parseBase64(val, out.adminKeys[out.adminKeyCount], 32, &decodedLen) && decodedLen == 32) {
                out.adminKeyCount++;
            }
        } else if (strcmp(key, "device.role") == 0) {
            out.hasRole = BleMeshClient::parseRole(val, out.role);
        } else if (strcmp(key, "bt.pin") == 0) {
            out.btPin = static_cast<uint32_t>(strtoul(val, nullptr, 10));
            out.hasBtPin = true;
        }
    }
    f.close();
    return true;
}

bool FirmwareStore::verifyImageIntegrity(const StagedImage &img, uint8_t *datOut, size_t maxDatLen, size_t *datLenOut,
                                         char *errBuf, size_t errLen)
{
    if (!mounted) {
        snprintf(errBuf, errLen, "ERR_STORE_UNMOUNTED");
        return false;
    }

    File datFile = fwFS.open(img.datPath, "r");
    if (!datFile) {
        snprintf(errBuf, errLen, "ERR_MISSING_DAT %s", img.datPath);
        return false;
    }
    size_t datSize = datFile.size();
    if (datSize < 14 || datSize > MAX_LEGACY_DAT_LEN || datSize > maxDatLen) {
        datFile.close();
        snprintf(errBuf, errLen, "ERR_BAD_DAT_SIZE %u", (unsigned)datSize);
        return false;
    }
    size_t datRead = datFile.read(datOut, datSize);
    datFile.close();
    if (datRead != datSize) {
        snprintf(errBuf, errLen, "ERR_READ_DAT");
        return false;
    }
    *datLenOut = datSize;

    File binFile = fwFS.open(img.binPath, "r");
    if (!binFile) {
        snprintf(errBuf, errLen, "ERR_MISSING_BIN %s", img.binPath);
        return false;
    }
    size_t binSize = binFile.size();
    if (binSize == 0 || binSize != img.sizeBytes) {
        binFile.close();
        snprintf(errBuf, errLen, "ERR_BIN_SIZE %u!=%u", (unsigned)binSize, (unsigned)img.sizeBytes);
        return false;
    }

    uint8_t buf[VERIFY_CHUNK_SIZE];
    uint16_t crc = 0xFFFF;
    size_t totalRead = 0;
    while (totalRead < binSize) {
        size_t toRead = binSize - totalRead;
        if (toRead > sizeof(buf))
            toRead = sizeof(buf);
        size_t n = binFile.read(buf, toRead);
        if (n == 0)
            break;
        crc = crc16Ccitt(crc, buf, n);
        totalRead += n;
    }
    binFile.close();

    if (totalRead != binSize) {
        snprintf(errBuf, errLen, "ERR_READ_BIN");
        return false;
    }
    if (crc != img.expectedCrc16) {
        snprintf(errBuf, errLen, "ERR_BIN_CRC 0x%04X!=0x%04X", crc, img.expectedCrc16);
        return false;
    }

    uint16_t datCrc = static_cast<uint16_t>(datOut[datSize - 2]) | (static_cast<uint16_t>(datOut[datSize - 1]) << 8);
    if (datCrc != crc) {
        snprintf(errBuf, errLen, "ERR_DAT_CRC 0x%04X!=0x%04X", datCrc, crc);
        return false;
    }

    return true;
}

} // namespace proximityota
#endif
