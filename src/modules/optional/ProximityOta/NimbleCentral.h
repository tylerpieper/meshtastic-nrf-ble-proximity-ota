#pragma once

#include "ProximityOtaTypes.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/queue.h>

namespace proximityota
{

struct NotifyPacket {
    uint16_t attrHandle = 0;
    uint16_t len = 0;
    bool isDisconnect = false;
    uint8_t data[64]{};
};

struct DiscoveredChar {
    uint16_t defHandle = 0;
    uint16_t valHandle = 0;
    uint16_t endHandle = 0;
    uint8_t properties = 0;
    bool found = false;
};

class NimbleCentral
{
  public:
    // Shared UUIDs
    static const ble_uuid128_t UUID_MESH_SERVICE;
    static const ble_uuid128_t UUID_TORADIO;
    static const ble_uuid128_t UUID_FROMRADIO;
    static const ble_uuid128_t UUID_FROMNUM;

    static const ble_uuid128_t UUID_LEGACY_DFU_SERVICE;
    static const ble_uuid128_t UUID_LEGACY_DFU_CONTROL;
    static const ble_uuid128_t UUID_LEGACY_DFU_PACKET;
    static const ble_uuid128_t UUID_LEGACY_DFU_VERSION;

    static const ble_uuid16_t UUID_DIS_SERVICE;
    static const ble_uuid16_t UUID_DIS_MODEL;
    static const ble_uuid16_t UUID_DIS_FW_REV;
    static const ble_uuid16_t UUID_BAS_SERVICE;
    static const ble_uuid16_t UUID_BAS_LEVEL;
    static const ble_uuid16_t UUID_CCCD;

    bool init();
    bool isReady() const { return initialized && synced.load(); }

    void setAbortFlag(std::atomic<bool> *flag) { abortFlag = flag; }
    bool isAbortRequested() const { return abortFlag && abortFlag->load(); }

    // Scanning
    size_t scan(ScannedTarget *outTargets, size_t maxTargets, uint32_t durationMs);
    bool scanForDfuTarget(const uint8_t origMac[6], ScannedTarget &outTarget, uint32_t timeoutMs);

    // Connection & Security
    bool connect(const uint8_t mac[6], uint8_t addrType, uint32_t timeoutMs, bool preserveBondForSameMac);
    void disconnect();
    bool isConnected() const { return connHandle.load() != 0xFFFF; }
    uint16_t getConnHandle() const { return connHandle.load(); }
    int getLastDisconnectReason() const { return lastDisconnectReason.load(); }

    bool initiateSecurity(uint32_t pin, uint32_t timeoutMs);
    void clearAllBonds();

    // Link tuning
    uint16_t exchangeMtu(uint16_t preferredMtu, uint32_t timeoutMs);
    uint16_t getCurrentMtu() const { return currentMtu.load(); }
    bool updateConnParams(uint16_t minItvl, uint16_t maxItvl, uint16_t latency, uint16_t supTimeout);

    // GATT discovery & I/O
    bool discoverService(const ble_uuid_t *uuid, uint16_t &startHandle, uint16_t &endHandle, uint32_t timeoutMs);
    bool discoverChar(uint16_t startHandle, uint16_t endHandle, const ble_uuid_t *uuid, DiscoveredChar &outChr,
                      uint32_t timeoutMs);
    bool discoverCccd(uint16_t charValHandle, uint16_t endHandle, uint16_t &outCccdHandle, uint32_t timeoutMs);
    bool enableNotify(uint16_t cccdHandle, bool indicate = false, uint32_t timeoutMs = 4000);

    bool readChar(uint16_t valHandle, uint8_t *outBuf, size_t maxLen, size_t &outLen, uint32_t timeoutMs = 5000);
    bool writeChar(uint16_t valHandle, const uint8_t *data, size_t len, bool withResponse, uint32_t timeoutMs = 5000);

    void clearNotifyQueue();
    bool waitNotify(NotifyPacket &outPkt, uint32_t timeoutMs, uint16_t expectedHandle = 0);

  private:
    static void hostTask(void *param);
    static void onSync();
    static void onReset(int reason);
    static int gapEventCb(struct ble_gap_event *event, void *arg);
    static int discSvcCb(uint16_t connHdl, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *arg);
    static int discChrCb(uint16_t connHdl, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *arg);
    static int discDscCb(uint16_t connHdl, const struct ble_gatt_error *error, uint16_t chrValHdl,
                         const struct ble_gatt_dsc *dsc, void *arg);
    static int gattReadCb(uint16_t connHdl, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg);
    static int gattWriteCb(uint16_t connHdl, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *arg);
    static int mtuCb(uint16_t connHdl, const struct ble_gatt_error *error, uint16_t mtu, void *arg);

    void handleDiscEvent(const struct ble_gap_disc_desc *disc);
    bool matchesOrigOrPlusOne(const uint8_t advMac[6], const uint8_t origMac[6]) const;

    bool initialized = false;
    std::atomic<bool> synced{false};
    std::atomic<uint8_t> ownAddrType{0};
    std::atomic<uint16_t> connHandle{0xFFFF};
    std::atomic<uint16_t> currentMtu{23};
    std::atomic<int> lastDisconnectReason{0};
    std::atomic<int> lastEncStatus{0};
    std::atomic<uint32_t> activePin{DEFAULT_TARGET_PIN};
    std::atomic<bool> *abortFlag = nullptr;

    bool hasLastTargetMac = false;
    uint8_t lastTargetMac[6]{};

    EventGroupHandle_t evGroup = nullptr;
    QueueHandle_t notifyQueue = nullptr;

    // Scan workspace (guarded by single worker + disc active lifetime)
    ScannedTarget *scanBuf = nullptr;
    size_t scanMax = 0;
    size_t scanCount = 0;
    bool dfuReconnectScan = false;
    uint8_t dfuOrigMac[6]{};

    // Pending GATT operation scratch
    int gattStatus = -1;
    const ble_uuid_t *targetUuid = nullptr;
    uint16_t foundSvcStart = 0;
    uint16_t foundSvcEnd = 0;
    DiscoveredChar foundChr{};
    uint16_t foundCccd = 0;
    uint8_t *readDst = nullptr;
    size_t readMax = 0;
    size_t readLen = 0;
    uint16_t updatedMtu = 23;
};

} // namespace proximityota
