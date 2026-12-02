#pragma once

#include "configuration.h"
#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "BleMeshClient.h"
#include "ProximityOtaTypes.h"
#include "FirmwareStore.h"
#include "LegacyDfuEngine.h"
#include "MeshService.h"
#include "SinglePortModule.h"
#include "concurrency/OSThread.h"
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace proximityota
{

class ProximityOtaModule : public SinglePortModule, public concurrency::OSThread
{
  public:
    ProximityOtaModule();

    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
    int32_t runOnce() override;

  private:
    static constexpr size_t TX_QUEUE_CAP = 12;

    struct PendingDm {
        uint32_t to = 0;
        bool wantAck = true;
        char text[MAX_DM_REPLY_LEN + 1]{};
    };

    struct PendingConfirm {
        bool active = false;
        char token[8]{};
        uint32_t requester = 0;
        uint32_t createdMs = 0;
        WorkerCmd cmd{};
    };

    static void workerTaskEntry(void *arg);
    void workerLoop();
    void pushEvt(const WorkerEvt &evt);
    static void dfuProgressCb(uint8_t pct, uint16_t speedKbpsX10, const char *phaseMsg, void *ctx);

    void handleCommand(uint32_t fromNode, const uint8_t *senderPubKey, size_t keyLen, char *cmdText);
    void enqueueReply(uint32_t toNode, const char *text, bool wantAck = true);
    void drainWorkerEvents();
    void flushTxQueue();

    bool resolveTarget(const char *tok, ScannedTarget &out) const;
    bool parsePinToken(const char *tok, uint32_t &outPin) const;

    FirmwareStore store;
    NimbleCentral ble;
    BleMeshClient meshClient;
    LegacyDfuEngine dfuEngine;

    QueueHandle_t cmdQueue = nullptr;
    QueueHandle_t evtQueue = nullptr;
    TaskHandle_t workerTask = nullptr;

    std::atomic<bool> workerBusy{false};
    std::atomic<bool> abortRequested{false};
    uint32_t activeRequester = 0;

    ScannedTarget lastScan[MAX_SCAN_TARGETS]{};
    size_t lastScanCount = 0;
    PendingConfirm pendingConfirm{};

    WorkerCmd workerCmdScratch{};
    WorkerEvt workerEvtScratch{};

    PendingDm txQueue[TX_QUEUE_CAP]{};
    size_t txHead = 0;
    size_t txCount = 0;
    uint32_t lastTxMs = 0;
};

} // namespace proximityota

#endif
