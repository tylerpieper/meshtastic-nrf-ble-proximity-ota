#pragma once

#include "BleMeshClient.h"
#include "ProximityOtaTypes.h"
#include "FirmwareStore.h"
#include "NimbleCentral.h"
#include <cstddef>
#include <cstdint>

namespace proximityota
{

using ProgressCallback = void (*)(uint8_t pct, uint16_t speedKbpsX10, const char *phaseMsg, void *ctx);

class LegacyDfuEngine
{
  public:
    bool executeFlash(NimbleCentral &ble, FirmwareStore &store, BleMeshClient &meshClient, const ScannedTarget &target,
                      const StagedImage &img, uint32_t pin, bool forceVerifyOverride, ProgressCallback progressCb,
                      void *cbCtx, char *outMsg, size_t outMsgLen);

  private:
    enum class UploadOutcome : uint8_t {
        SUCCESS = 0,
        STALE_STATE_RESET_NEEDED,
        MID_STREAM_DROP,
        FATAL_ERR,
    };

    bool verifyAppModeTarget(NimbleCentral &ble, BleMeshClient &meshClient, const ScannedTarget &target,
                             const StagedImage &img, uint32_t pin, bool forceOverride, char *errBuf, size_t errLen);
    bool triggerButtonlessDfu(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, char *errBuf, size_t errLen);
    bool verifyBootloaderIdentity(NimbleCentral &ble, const StagedImage &img, bool forceOverride, char *errBuf,
                                  size_t errLen);
    bool resetStaleBootloader(NimbleCentral &ble, const ScannedTarget &dfuTarget);

    UploadOutcome runBootloaderUpload(NimbleCentral &ble, FirmwareStore &store, const StagedImage &img,
                                      const uint8_t *datBuf, size_t datLen, uint16_t prnInterval,
                                      ProgressCallback progressCb, void *cbCtx, char *errBuf, size_t errLen,
                                      uint8_t &lastPct);

    bool awaitControlResponse(NimbleCentral &ble, uint16_t ctrlHandle, uint8_t expectedOpcode, uint32_t timeoutMs,
                              uint8_t &outStatus, char *errBuf, size_t errLen);
    bool awaitPacketReceipt(NimbleCentral &ble, uint16_t ctrlHandle, uint32_t expectedBytes, uint32_t timeoutMs,
                            char *errBuf, size_t errLen);
};

} // namespace proximityota
