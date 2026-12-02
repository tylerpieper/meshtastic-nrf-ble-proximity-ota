#include "NimbleCentral.h"

#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "DebugConfiguration.h"
#include "mesh/Throttle.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_hs_id.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include <Arduino.h>
#include <algorithm>
#include <cstring>

extern "C" void ble_store_config_init(void);

namespace proximityota
{

namespace
{
constexpr EventBits_t BIT_SYNC = (1 << 0);
constexpr EventBits_t BIT_DISC_DONE = (1 << 1);
constexpr EventBits_t BIT_CONNECTED = (1 << 2);
constexpr EventBits_t BIT_CONNECT_FAIL = (1 << 3);
constexpr EventBits_t BIT_DISCONNECTED = (1 << 4);
constexpr EventBits_t BIT_ENC_DONE = (1 << 5);
constexpr EventBits_t BIT_GATT_DONE = (1 << 6);

NimbleCentral *g_instance = nullptr;
} // namespace

// 6ba1b218-15a8-461f-9fa8-5dcae273eafd
const ble_uuid128_t NimbleCentral::UUID_MESH_SERVICE =
    BLE_UUID128_INIT(0xfd, 0xea, 0x73, 0xe2, 0xca, 0x5d, 0xa8, 0x9f, 0x1f, 0x46, 0xa8, 0x15, 0x18, 0xb2, 0xa1, 0x6b);
// f75c76d2-129e-4dad-a1dd-7866124401e7
const ble_uuid128_t NimbleCentral::UUID_TORADIO =
    BLE_UUID128_INIT(0xe7, 0x01, 0x44, 0x12, 0x66, 0x78, 0xdd, 0xa1, 0xad, 0x4d, 0x9e, 0x12, 0xd2, 0x76, 0x5c, 0xf7);
// 2c55e69e-4993-11ed-b878-0242ac120002
const ble_uuid128_t NimbleCentral::UUID_FROMRADIO =
    BLE_UUID128_INIT(0x02, 0x00, 0x12, 0xac, 0x42, 0x02, 0x78, 0xb8, 0xed, 0x11, 0x93, 0x49, 0x9e, 0xe6, 0x55, 0x2c);
// ed9da18c-a800-4f66-a670-aa7547e34453
const ble_uuid128_t NimbleCentral::UUID_FROMNUM =
    BLE_UUID128_INIT(0x53, 0x44, 0xe3, 0x47, 0x75, 0xaa, 0x70, 0xa6, 0x66, 0x4f, 0x00, 0xa8, 0x8c, 0xa1, 0x9d, 0xed);

// 00001530-1212-efde-1523-785feabcd123
const ble_uuid128_t NimbleCentral::UUID_LEGACY_DFU_SERVICE =
    BLE_UUID128_INIT(0x23, 0xd1, 0xbc, 0xea, 0x5f, 0x78, 0x23, 0x15, 0xde, 0xef, 0x12, 0x12, 0x30, 0x15, 0x00, 0x00);
// 00001531-1212-efde-1523-785feabcd123
const ble_uuid128_t NimbleCentral::UUID_LEGACY_DFU_CONTROL =
    BLE_UUID128_INIT(0x23, 0xd1, 0xbc, 0xea, 0x5f, 0x78, 0x23, 0x15, 0xde, 0xef, 0x12, 0x12, 0x31, 0x15, 0x00, 0x00);
// 00001532-1212-efde-1523-785feabcd123
const ble_uuid128_t NimbleCentral::UUID_LEGACY_DFU_PACKET =
    BLE_UUID128_INIT(0x23, 0xd1, 0xbc, 0xea, 0x5f, 0x78, 0x23, 0x15, 0xde, 0xef, 0x12, 0x12, 0x32, 0x15, 0x00, 0x00);
// 00001534-1212-efde-1523-785feabcd123
const ble_uuid128_t NimbleCentral::UUID_LEGACY_DFU_VERSION =
    BLE_UUID128_INIT(0x23, 0xd1, 0xbc, 0xea, 0x5f, 0x78, 0x23, 0x15, 0xde, 0xef, 0x12, 0x12, 0x34, 0x15, 0x00, 0x00);

const ble_uuid16_t NimbleCentral::UUID_DIS_SERVICE = BLE_UUID16_INIT(0x180A);
const ble_uuid16_t NimbleCentral::UUID_DIS_MODEL = BLE_UUID16_INIT(0x2A24);
const ble_uuid16_t NimbleCentral::UUID_DIS_FW_REV = BLE_UUID16_INIT(0x2A26);
const ble_uuid16_t NimbleCentral::UUID_BAS_SERVICE = BLE_UUID16_INIT(0x180F);
const ble_uuid16_t NimbleCentral::UUID_BAS_LEVEL = BLE_UUID16_INIT(0x2A19);
const ble_uuid16_t NimbleCentral::UUID_CCCD = BLE_UUID16_INIT(0x2902);

bool NimbleCentral::init()
{
    if (initialized)
        return synced.load();

    g_instance = this;
    evGroup = xEventGroupCreate();
    notifyQueue = xQueueCreate(24, sizeof(NotifyPacket));
    if (!evGroup || !notifyQueue) {
        LOG_ERROR("ProximityOta: Failed to create NimbleCentral sync primitives");
        return false;
    }

    esp_err_t rc = nimble_port_init();
    if (rc != ESP_OK) {
        LOG_ERROR("ProximityOta: nimble_port_init failed: %d", (int)rc);
        return false;
    }

    ble_hs_cfg.reset_cb = NimbleCentral::onReset;
    ble_hs_cfg.sync_cb = NimbleCentral::onSync;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_KEYBOARD_ONLY;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_store_config_init();
    nimble_port_freertos_init(NimbleCentral::hostTask);

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_SYNC, pdFALSE, pdTRUE, pdMS_TO_TICKS(5000));
    initialized = (bits & BIT_SYNC) != 0;
    if (!initialized) {
        LOG_ERROR("ProximityOta: NimBLE host sync timeout");
    } else {
        LOG_INFO("ProximityOta: NimBLE Central ready (addrType=%u)", ownAddrType.load());
    }
    return initialized;
}

void NimbleCentral::hostTask(void *)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void NimbleCentral::onReset(int reason)
{
    LOG_WARN("ProximityOta: NimBLE host reset reason=%d", reason);
    if (g_instance)
        g_instance->synced = false;
}

void NimbleCentral::onSync()
{
    uint8_t addrType = 0;
    int rc = ble_hs_id_infer_auto(0, &addrType);
    if (rc != 0) {
        LOG_ERROR("ProximityOta: ble_hs_id_infer_auto rc=%d", rc);
        return;
    }
    if (g_instance) {
        g_instance->ownAddrType = addrType;
        g_instance->synced = true;
        xEventGroupSetBits(g_instance->evGroup, BIT_SYNC);
    }
}

void NimbleCentral::clearAllBonds()
{
    LOG_INFO("ProximityOta: Clearing NimBLE bonds");
    ble_store_clear();
    hasLastTargetMac = false;
}

bool NimbleCentral::matchesOrigOrPlusOne(const uint8_t advMac[6], const uint8_t origMac[6]) const
{
    if (memcmp(advMac, origMac, 6) == 0)
        return true;

    // NimBLE stores MAC little-endian; Nordic bootloader increments LSB (advMac[0]) by 1.
    uint8_t plusOne[6];
    memcpy(plusOne, origMac, 6);
    plusOne[0] = static_cast<uint8_t>(plusOne[0] + 1);
    return memcmp(advMac, plusOne, 6) == 0;
}

void NimbleCentral::handleDiscEvent(const struct ble_gap_disc_desc *disc)
{
    if (!disc || !scanBuf || scanMax == 0)
        return;

    struct ble_hs_adv_fields fields{};
    int rc = ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data);
    if (rc != 0 && disc->length_data > 0)
        return;

    bool hasMesh = false;
    bool hasDfu = false;
    for (uint8_t i = 0; i < fields.num_uuids128; i++) {
        if (ble_uuid_cmp(&fields.uuids128[i].u, &UUID_MESH_SERVICE.u) == 0)
            hasMesh = true;
        if (ble_uuid_cmp(&fields.uuids128[i].u, &UUID_LEGACY_DFU_SERVICE.u) == 0)
            hasDfu = true;
    }
    for (uint8_t i = 0; i < fields.num_uuids16; i++) {
        if (fields.uuids16[i].value == 0x1530)
            hasDfu = true;
    }

    char name[32]{};
    if (fields.name && fields.name_len > 0) {
        size_t copyLen = std::min<size_t>(fields.name_len, sizeof(name) - 1);
        memcpy(name, fields.name, copyLen);
        name[copyLen] = '\0';
    }

    // Update already-discovered targets first so SCAN_RSP packets attach the device name
    for (size_t i = 0; i < scanCount; i++) {
        if (memcmp(scanBuf[i].mac, disc->addr.val, 6) == 0) {
            if (disc->rssi > scanBuf[i].rssi)
                scanBuf[i].rssi = disc->rssi;
            if (name[0] != '\0')
                strncpy(scanBuf[i].name, name, sizeof(scanBuf[i].name) - 1);
            if (hasMesh)
                scanBuf[i].hasMeshService = true;
            if (hasDfu || strstr(name, "AdaDFU") != nullptr || strstr(name, "_DFU") != nullptr)
                scanBuf[i].isDfuBootloader = !scanBuf[i].hasMeshService;
            return;
        }
    }

    bool nameLooksDfu = (strstr(name, "AdaDFU") != nullptr || strstr(name, "_DFU") != nullptr);
    if (dfuReconnectScan) {
        bool macMatch = matchesOrigOrPlusOne(disc->addr.val, dfuOrigMac);
        if (!macMatch && !hasDfu && !nameLooksDfu)
            return;
        if (hasMesh && !hasDfu && !macMatch)
            return;
    } else if (!hasMesh && !hasDfu && !nameLooksDfu) {
        return;
    }

    if (scanCount >= scanMax)
        return;

    ScannedTarget &t = scanBuf[scanCount++];
    memset(&t, 0, sizeof(t));
    memcpy(t.mac, disc->addr.val, 6);
    t.addrType = disc->addr.type;
    t.rssi = disc->rssi;
    strncpy(t.name, name, sizeof(t.name) - 1);
    t.hasMeshService = hasMesh;
    t.isDfuBootloader = (hasDfu || nameLooksDfu) && !hasMesh;
    t.isValid = true;
}

int NimbleCentral::gapEventCb(struct ble_gap_event *event, void *)
{
    if (!g_instance || !event)
        return 0;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        g_instance->handleDiscEvent(&event->disc);
        return 0;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        xEventGroupSetBits(g_instance->evGroup, BIT_DISC_DONE);
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            g_instance->connHandle = event->connect.conn_handle;
            g_instance->currentMtu = 23;
            xEventGroupSetBits(g_instance->evGroup, BIT_CONNECTED);
        } else {
            g_instance->connHandle = 0xFFFF;
            xEventGroupSetBits(g_instance->evGroup, BIT_CONNECT_FAIL);
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT: {
        g_instance->connHandle = 0xFFFF;
        g_instance->lastDisconnectReason = event->disconnect.reason;
        xEventGroupSetBits(g_instance->evGroup, BIT_DISCONNECTED);
        NotifyPacket pkt{};
        pkt.isDisconnect = true;
        xQueueSend(g_instance->notifyQueue, &pkt, 0);
        return 0;
    }

    case BLE_GAP_EVENT_ENC_CHANGE:
        g_instance->lastEncStatus = event->enc_change.status;
        xEventGroupSetBits(g_instance->evGroup, BIT_ENC_DONE);
        return 0;

    case BLE_GAP_EVENT_PASSKEY_ACTION: {
        if (event->passkey.params.action == BLE_SM_IOACT_INPUT) {
            struct ble_sm_io pkey{};
            pkey.action = BLE_SM_IOACT_INPUT;
            pkey.passkey = g_instance->activePin.load();
            int rc = ble_sm_inject_io(event->passkey.conn_handle, &pkey);
            LOG_INFO("ProximityOta: Injected passkey rc=%d", rc);
        }
        return 0;
    }

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        LOG_WARN("ProximityOta: Repeat pairing requested; wiping old bonds");
        g_instance->clearAllBonds();
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    case BLE_GAP_EVENT_MTU:
        g_instance->currentMtu = event->mtu.value;
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        NotifyPacket pkt{};
        pkt.attrHandle = event->notify_rx.attr_handle;
        pkt.isDisconnect = false;
        uint16_t mbufLen = OS_MBUF_PKTLEN(event->notify_rx.om);
        pkt.len = std::min<uint16_t>(mbufLen, sizeof(pkt.data));
        os_mbuf_copydata(event->notify_rx.om, 0, pkt.len, pkt.data);
        xQueueSend(g_instance->notifyQueue, &pkt, 0);
        return 0;
    }

    default:
        return 0;
    }
    return 0;
}

size_t NimbleCentral::scan(ScannedTarget *outTargets, size_t maxTargets, uint32_t durationMs)
{
    if (!isReady() || !outTargets || maxTargets == 0)
        return 0;

    scanBuf = outTargets;
    scanMax = maxTargets;
    scanCount = 0;
    dfuReconnectScan = false;
    xEventGroupClearBits(evGroup, BIT_DISC_DONE);

    struct ble_gap_disc_params params{};
    params.itvl = BLE_GAP_SCAN_FAST_INTERVAL_MIN;
    params.window = BLE_GAP_SCAN_FAST_WINDOW;
    params.filter_duplicates = 0; // Allow scan response updates for name/UUIDs
    params.passive = 0;

    int rc = ble_gap_disc(ownAddrType.load(), static_cast<int32_t>(durationMs), &params, NimbleCentral::gapEventCb, nullptr);
    if (rc != 0) {
        LOG_ERROR("ProximityOta: ble_gap_disc failed rc=%d", rc);
        scanBuf = nullptr;
        return 0;
    }

    uint32_t startMs = millis();
    while (Throttle::isWithinTimespanMs(startMs, durationMs + 1000)) {
        if (isAbortRequested()) {
            ble_gap_disc_cancel();
            break;
        }
        EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_DISC_DONE, pdTRUE, pdTRUE, pdMS_TO_TICKS(150));
        if (bits & BIT_DISC_DONE)
            break;
    }
    ble_gap_disc_cancel();

    std::sort(outTargets, outTargets + scanCount, [](const ScannedTarget &a, const ScannedTarget &b) {
        return a.rssi > b.rssi;
    });
    size_t count = scanCount;
    scanBuf = nullptr;
    return count;
}

bool NimbleCentral::scanForDfuTarget(const uint8_t origMac[6], ScannedTarget &outTarget, uint32_t timeoutMs)
{
    if (!isReady())
        return false;

    ScannedTarget candidates[MAX_SCAN_TARGETS]{};
    uint32_t startMs = millis();
    while (Throttle::isWithinTimespanMs(startMs, timeoutMs) && !isAbortRequested()) {
        scanBuf = candidates;
        scanMax = MAX_SCAN_TARGETS;
        scanCount = 0;
        dfuReconnectScan = true;
        memcpy(dfuOrigMac, origMac, 6);
        xEventGroupClearBits(evGroup, BIT_DISC_DONE);

        struct ble_gap_disc_params params{};
        params.itvl = BLE_GAP_SCAN_FAST_INTERVAL_MIN;
        params.window = BLE_GAP_SCAN_FAST_WINDOW;
        params.filter_duplicates = 0;
        params.passive = 0;

        uint32_t sliceMs = 2000;
        int rc = ble_gap_disc(ownAddrType.load(), static_cast<int32_t>(sliceMs), &params, NimbleCentral::gapEventCb, nullptr);
        if (rc == 0) {
            uint32_t sliceStart = millis();
            while (Throttle::isWithinTimespanMs(sliceStart, sliceMs + 300) && !isAbortRequested()) {
                // Early exit once we see an exact MAC/MAC+1 match with DFU service or name
                for (size_t i = 0; i < scanCount; i++) {
                    if (matchesOrigOrPlusOne(candidates[i].mac, origMac) &&
                        (candidates[i].isDfuBootloader || !candidates[i].hasMeshService)) {
                        ble_gap_disc_cancel();
                        outTarget = candidates[i];
                        scanBuf = nullptr;
                        dfuReconnectScan = false;
                        return true;
                    }
                }
                EventBits_t b = xEventGroupWaitBits(evGroup, BIT_DISC_DONE, pdTRUE, pdTRUE, pdMS_TO_TICKS(150));
                if (b & BIT_DISC_DONE)
                    break;
            }
            ble_gap_disc_cancel();
        }

        // Fall back to strongest DFU advertiser seen in this slice
        if (scanCount > 0) {
            std::sort(candidates, candidates + scanCount, [](const ScannedTarget &a, const ScannedTarget &b) {
                return a.rssi > b.rssi;
            });
            for (size_t i = 0; i < scanCount; i++) {
                if (candidates[i].isDfuBootloader || matchesOrigOrPlusOne(candidates[i].mac, origMac)) {
                    outTarget = candidates[i];
                    scanBuf = nullptr;
                    dfuReconnectScan = false;
                    return true;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    scanBuf = nullptr;
    dfuReconnectScan = false;
    return false;
}

bool NimbleCentral::connect(const uint8_t mac[6], uint8_t addrType, uint32_t timeoutMs, bool preserveBondForSameMac)
{
    if (!isReady())
        return false;

    if (isConnected())
        disconnect();

    if (!preserveBondForSameMac) {
        if (!hasLastTargetMac || !matchesOrigOrPlusOne(mac, lastTargetMac)) {
            clearAllBonds();
        }
    }
    memcpy(lastTargetMac, mac, 6);
    hasLastTargetMac = true;

    ble_addr_t peer{};
    peer.type = addrType;
    memcpy(peer.val, mac, 6);

    xEventGroupClearBits(evGroup, BIT_CONNECTED | BIT_CONNECT_FAIL | BIT_DISCONNECTED);
    clearNotifyQueue();

    struct ble_gap_conn_params params{};
    params.scan_itvl = BLE_GAP_SCAN_FAST_INTERVAL_MIN;
    params.scan_window = BLE_GAP_SCAN_FAST_WINDOW;
    params.itvl_min = 12; // 15 ms initial
    params.itvl_max = 24; // 30 ms initial
    params.latency = 0;
    params.supervision_timeout = 600; // 6 s
    params.min_ce_len = 0;
    params.max_ce_len = 0;

    int rc = ble_gap_connect(ownAddrType.load(), &peer, static_cast<int32_t>(timeoutMs), &params, NimbleCentral::gapEventCb,
                             nullptr);
    if (rc != 0) {
        LOG_ERROR("ProximityOta: ble_gap_connect rc=%d", rc);
        return false;
    }

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_CONNECTED | BIT_CONNECT_FAIL, pdTRUE, pdFALSE,
                                           pdMS_TO_TICKS(timeoutMs + 500));
    if ((bits & BIT_CONNECTED) == 0) {
        ble_gap_conn_cancel();
        return false;
    }
    return isConnected();
}

void NimbleCentral::disconnect()
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF)
        return;

    xEventGroupClearBits(evGroup, BIT_DISCONNECTED);
    int rc = ble_gap_terminate(h, BLE_ERR_REM_USER_CONN_TERM);
    if (rc == 0) {
        xEventGroupWaitBits(evGroup, BIT_DISCONNECTED, pdTRUE, pdTRUE, pdMS_TO_TICKS(2000));
    }
    connHandle = 0xFFFF;
}

bool NimbleCentral::initiateSecurity(uint32_t pin, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF)
        return false;

    activePin = pin;
    lastEncStatus = -1;
    xEventGroupClearBits(evGroup, BIT_ENC_DONE);

    int rc = ble_gap_security_initiate(h);
    if (rc != 0) {
        LOG_WARN("ProximityOta: ble_gap_security_initiate rc=%d", rc);
        return false;
    }

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_ENC_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    if ((bits & BIT_ENC_DONE) == 0 || lastEncStatus.load() != 0) {
        LOG_WARN("ProximityOta: Security failed encStatus=%d", lastEncStatus.load());
        clearAllBonds();
        return false;
    }
    return true;
}

int NimbleCentral::mtuCb(uint16_t, const struct ble_gatt_error *error, uint16_t mtu, void *)
{
    if (!g_instance)
        return 0;
    g_instance->gattStatus = error ? error->status : 0;
    if (g_instance->gattStatus == 0 && mtu >= 23) {
        g_instance->updatedMtu = mtu;
        g_instance->currentMtu = mtu;
    }
    xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    return 0;
}

uint16_t NimbleCentral::exchangeMtu(uint16_t preferredMtu, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF)
        return 23;

    ble_att_set_preferred_mtu(preferredMtu);
    updatedMtu = currentMtu.load();
    gattStatus = -1;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);

    int rc = ble_gattc_exchange_mtu(h, NimbleCentral::mtuCb, nullptr);
    if (rc != 0)
        return currentMtu.load();

    xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    return currentMtu.load();
}

bool NimbleCentral::updateConnParams(uint16_t minItvl, uint16_t maxItvl, uint16_t latency, uint16_t supTimeout)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF)
        return false;

    struct ble_gap_upd_params upd{};
    upd.itvl_min = minItvl;
    upd.itvl_max = maxItvl;
    upd.latency = latency;
    upd.supervision_timeout = supTimeout;
    upd.min_ce_len = 0;
    upd.max_ce_len = 0;
    return ble_gap_update_params(h, &upd) == 0;
}

int NimbleCentral::discSvcCb(uint16_t, const struct ble_gatt_error *error, const struct ble_gatt_svc *svc, void *)
{
    if (!g_instance)
        return 0;
    if (error->status == 0 && svc) {
        if (!g_instance->targetUuid || ble_uuid_cmp(&svc->uuid.u, g_instance->targetUuid) == 0) {
            g_instance->foundSvcStart = svc->start_handle;
            g_instance->foundSvcEnd = svc->end_handle;
            g_instance->gattStatus = 0;
        }
    } else if (error->status == BLE_HS_EDONE) {
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    } else {
        g_instance->gattStatus = error->status;
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    }
    return 0;
}

bool NimbleCentral::discoverService(const ble_uuid_t *uuid, uint16_t &startHandle, uint16_t &endHandle, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF)
        return false;

    targetUuid = uuid;
    foundSvcStart = 0;
    foundSvcEnd = 0;
    gattStatus = BLE_HS_ENOENT;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);

    int rc = ble_gattc_disc_svc_by_uuid(h, uuid, NimbleCentral::discSvcCb, nullptr);
    if (rc != 0)
        return false;

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    if ((bits & BIT_GATT_DONE) == 0 || foundSvcStart == 0)
        return false;

    startHandle = foundSvcStart;
    endHandle = foundSvcEnd;
    return true;
}

int NimbleCentral::discChrCb(uint16_t, const struct ble_gatt_error *error, const struct ble_gatt_chr *chr, void *)
{
    if (!g_instance)
        return 0;
    if (error->status == 0 && chr) {
        if (!g_instance->targetUuid || ble_uuid_cmp(&chr->uuid.u, g_instance->targetUuid) == 0) {
            g_instance->foundChr.defHandle = chr->def_handle;
            g_instance->foundChr.valHandle = chr->val_handle;
            g_instance->foundChr.properties = chr->properties;
            g_instance->foundChr.found = true;
            g_instance->gattStatus = 0;
        }
    } else if (error->status == BLE_HS_EDONE) {
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    } else {
        g_instance->gattStatus = error->status;
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    }
    return 0;
}

bool NimbleCentral::discoverChar(uint16_t startHandle, uint16_t endHandle, const ble_uuid_t *uuid, DiscoveredChar &outChr,
                                 uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF || startHandle == 0 || endHandle < startHandle)
        return false;

    targetUuid = uuid;
    foundChr = DiscoveredChar{};
    foundChr.endHandle = endHandle;
    gattStatus = BLE_HS_ENOENT;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);

    int rc = ble_gattc_disc_all_chrs(h, startHandle, endHandle, NimbleCentral::discChrCb, nullptr);
    if (rc != 0)
        return false;

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    if ((bits & BIT_GATT_DONE) == 0 || !foundChr.found)
        return false;

    outChr = foundChr;
    return true;
}

int NimbleCentral::discDscCb(uint16_t, const struct ble_gatt_error *error, uint16_t, const struct ble_gatt_dsc *dsc, void *)
{
    if (!g_instance)
        return 0;
    if (error->status == 0 && dsc) {
        if (ble_uuid_cmp(&dsc->uuid.u, &UUID_CCCD.u) == 0) {
            g_instance->foundCccd = dsc->handle;
            g_instance->gattStatus = 0;
        }
    } else if (error->status == BLE_HS_EDONE) {
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    } else {
        g_instance->gattStatus = error->status;
        xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    }
    return 0;
}

bool NimbleCentral::discoverCccd(uint16_t charValHandle, uint16_t endHandle, uint16_t &outCccdHandle, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF || charValHandle == 0 || endHandle <= charValHandle)
        return false;

    foundCccd = 0;
    gattStatus = BLE_HS_ENOENT;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);

    int rc = ble_gattc_disc_all_dscs(h, charValHandle, endHandle, NimbleCentral::discDscCb, nullptr);
    if (rc != 0)
        return false;

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    if ((bits & BIT_GATT_DONE) == 0 || foundCccd == 0)
        return false;

    outCccdHandle = foundCccd;
    return true;
}

bool NimbleCentral::enableNotify(uint16_t cccdHandle, bool indicate, uint32_t timeoutMs)
{
    uint8_t val[2] = {static_cast<uint8_t>(indicate ? 0x02 : 0x01), 0x00};
    return writeChar(cccdHandle, val, sizeof(val), true, timeoutMs);
}

int NimbleCentral::gattReadCb(uint16_t, const struct ble_gatt_error *error, struct ble_gatt_attr *attr, void *)
{
    if (!g_instance)
        return 0;
    g_instance->gattStatus = error ? error->status : 0;
    if (g_instance->gattStatus == 0 && attr && attr->om && g_instance->readDst) {
        uint16_t pktLen = OS_MBUF_PKTLEN(attr->om);
        size_t toCopy = std::min<size_t>(pktLen, g_instance->readMax);
        os_mbuf_copydata(attr->om, 0, static_cast<uint16_t>(toCopy), g_instance->readDst);
        g_instance->readLen = toCopy;
    }
    xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    return 0;
}

bool NimbleCentral::readChar(uint16_t valHandle, uint8_t *outBuf, size_t maxLen, size_t &outLen, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF || valHandle == 0 || !outBuf)
        return false;

    readDst = outBuf;
    readMax = maxLen;
    readLen = 0;
    gattStatus = -1;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);

    int rc = ble_gattc_read(h, valHandle, NimbleCentral::gattReadCb, nullptr);
    if (rc != 0)
        return false;

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    if ((bits & BIT_GATT_DONE) == 0 || gattStatus != 0)
        return false;

    outLen = readLen;
    return true;
}

int NimbleCentral::gattWriteCb(uint16_t, const struct ble_gatt_error *error, struct ble_gatt_attr *, void *)
{
    if (!g_instance)
        return 0;
    g_instance->gattStatus = error ? error->status : 0;
    xEventGroupSetBits(g_instance->evGroup, BIT_GATT_DONE);
    return 0;
}

bool NimbleCentral::writeChar(uint16_t valHandle, const uint8_t *data, size_t len, bool withResponse, uint32_t timeoutMs)
{
    uint16_t h = connHandle.load();
    if (h == 0xFFFF || valHandle == 0 || !data || len == 0)
        return false;

    if (!withResponse) {
        int rc = BLE_HS_ENOMEM;
        for (int tries = 0; tries < 10; tries++) {
            if (!isConnected() || isAbortRequested())
                return false;
            rc = ble_gattc_write_no_rsp_flat(h, valHandle, data, static_cast<uint16_t>(len));
            if (rc != BLE_HS_ENOMEM)
                break;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        return rc == 0;
    }

    gattStatus = -1;
    xEventGroupClearBits(evGroup, BIT_GATT_DONE);
    int rc = ble_gattc_write_flat(h, valHandle, data, static_cast<uint16_t>(len), NimbleCentral::gattWriteCb, nullptr);
    if (rc != 0)
        return false;

    EventBits_t bits = xEventGroupWaitBits(evGroup, BIT_GATT_DONE | BIT_DISCONNECTED, pdTRUE, pdFALSE, pdMS_TO_TICKS(timeoutMs));
    return (bits & BIT_GATT_DONE) != 0 && gattStatus == 0;
}

void NimbleCentral::clearNotifyQueue()
{
    if (notifyQueue)
        xQueueReset(notifyQueue);
}

bool NimbleCentral::waitNotify(NotifyPacket &outPkt, uint32_t timeoutMs, uint16_t expectedHandle)
{
    if (!notifyQueue)
        return false;

    uint32_t startMs = millis();
    while (Throttle::isWithinTimespanMs(startMs, timeoutMs)) {
        if (!isConnected() || isAbortRequested())
            return false;

        NotifyPacket pkt{};
        if (xQueueReceive(notifyQueue, &pkt, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (pkt.isDisconnect)
                return false;
            if (expectedHandle == 0 || pkt.attrHandle == expectedHandle) {
                outPkt = pkt;
                return true;
            }
        }
    }
    return false;
}

} // namespace proximityota
#endif
