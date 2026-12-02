#pragma once

#include "ProximityOtaTypes.h"
#include <LittleFS.h>
#include <cstddef>
#include <cstdint>

namespace proximityota
{

class FirmwareStore
{
  public:
    bool mount();
    bool reload();

    bool isMounted() const { return mounted; }
    size_t getImageCount() const { return imageCount; }
    const StagedImage *getImage(size_t oneBasedIndex) const;
    const StagedImage *findImageById(const char *idOrIdx) const;

    size_t getProfileCount() const { return profileCount; }
    const RecoveryProfile *getProfile(size_t zeroBasedIndex) const;
    const RecoveryProfile *findProfile(const char *nameOrIdx) const;

    // Layer 2 verification: validates .dat <= 256B, .bin size, and CRC-16-CCITT before BLE connect.
    bool verifyImageIntegrity(const StagedImage &img, uint8_t *datOut, size_t maxDatLen, size_t *datLenOut, char *errBuf,
                              size_t errLen);

    File openRead(const char *path);

    static uint16_t crc16Ccitt(uint16_t init, const uint8_t *data, size_t len);
    static bool parseBase64(const char *b64, uint8_t *out, size_t maxOut, size_t *outLen);
    static void encodeBase64(const uint8_t *in, size_t inLen, char *out, size_t maxOut);

  private:
    bool loadManifest();
    bool loadProfiles();
    bool parseProfileFile(const char *path, const char *filename, RecoveryProfile &out);

    fs::LittleFSFS fwFS;
    bool mounted = false;
    StagedImage images[MAX_STAGED_IMAGES]{};
    size_t imageCount = 0;
    RecoveryProfile profiles[MAX_RECOVERY_PROFILES]{};
    size_t profileCount = 0;
};

} // namespace proximityota
