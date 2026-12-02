#pragma once

#include "configuration.h"
#include "mesh/generated/meshtastic/channel.pb.h"
#include "mesh/generated/meshtastic/config.pb.h"
#include "mesh/generated/meshtastic/mesh.pb.h"
#include <cstdint>
#include <cstring>

namespace proximityota
{

static constexpr size_t MAX_SCAN_TARGETS = 8;
static constexpr size_t MAX_STAGED_IMAGES = 16;
static constexpr size_t MAX_RECOVERY_PROFILES = 8;
static constexpr size_t MAX_DM_REPLY_LEN = 195;
static constexpr uint32_t DEFAULT_TARGET_PIN = 123456;

struct ScannedTarget {
    uint8_t mac[6]{};
    uint8_t addrType = 0;
    int8_t rssi = -127;
    char name[32]{};
    bool isDfuBootloader = false;
    bool hasMeshService = false;
    bool isValid = false;
};

struct StagedImage {
    uint8_t index = 0; // 1-based display index
    char id[28]{};
    char binPath[48]{};
    char datPath[48]{};
    uint32_t sizeBytes = 0;
    uint16_t expectedCrc16 = 0;
    uint16_t hwModel = 0;
    char bleModel[36]{};
    char softDevice[12]{};
    char sha256[65]{};
    uint32_t defaultPin = DEFAULT_TARGET_PIN;
};

struct RecoveryProfile {
    char name[24]{};
    bool hasRegion = false;
    meshtastic_Config_LoRaConfig_RegionCode region = meshtastic_Config_LoRaConfig_RegionCode_UNSET;
    bool hasPreset = false;
    meshtastic_Config_LoRaConfig_ModemPreset preset = meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST;
    bool hasSlot = false;
    uint16_t slot = 0;
    bool hasHop = false;
    uint32_t hop = 3;
    bool hasTxEnabled = false;
    bool txEnabled = true;
    bool hasTxPower = false;
    int8_t txPower = 0;
    bool hasIgnoreMqtt = false;
    bool ignoreMqtt = false;

    bool hasCh0Name = false;
    char ch0Name[12]{};
    bool hasCh0Psk = false;
    uint8_t ch0Psk[32]{};
    uint8_t ch0PskLen = 0;

    uint8_t adminKeyCount = 0;
    uint8_t adminKeys[3][32]{};

    bool hasRole = false;
    meshtastic_Config_DeviceConfig_Role role = meshtastic_Config_DeviceConfig_Role_CLIENT;

    bool hasBtPin = false;
    uint32_t btPin = DEFAULT_TARGET_PIN;
};

struct NodeInfoSnapshot {
    uint32_t nodeNum = 0;
    bool hasMetadata = false;
    meshtastic_DeviceMetadata metadata = meshtastic_DeviceMetadata_init_zero;
    char disModel[36]{};
    char disFwRev[48]{};
    int8_t batteryPct = -1;

    bool hasLora = false;
    meshtastic_Config_LoRaConfig lora = meshtastic_Config_LoRaConfig_init_zero;
    bool hasDevice = false;
    meshtastic_Config_DeviceConfig device = meshtastic_Config_DeviceConfig_init_zero;
    bool hasSecurity = false;
    meshtastic_Config_SecurityConfig security = meshtastic_Config_SecurityConfig_init_zero;
    bool hasBluetooth = false;
    meshtastic_Config_BluetoothConfig bluetooth = meshtastic_Config_BluetoothConfig_init_zero;
    bool hasCh0 = false;
    meshtastic_Channel ch0 = meshtastic_Channel_init_zero;
};

enum class GetSection : uint8_t {
    ALL = 0,
    LORA,
    DEVICE,
    CH0,
    ADMIN,
    BT,
};

enum class SetField : uint8_t {
    LORA_REGION = 0,
    LORA_PRESET,
    LORA_SLOT,
    LORA_HOP,
    LORA_TX,
    LORA_TXPOW,
    LORA_IGNOREMQTT,
    CH0,
    ADMIN_KEY,
    ADMIN_KEY_CLEAR,
    ROLE,
    BT_PIN,
};

enum class WorkerCmdType : uint8_t {
    NONE = 0,
    SCAN,
    INFO,
    GET,
    SET,
    APPLY_PROFILE,
    FLASH,
    REBOOT,
    CLEAR_BONDS,
};

struct WorkerCmd {
    WorkerCmdType type = WorkerCmdType::NONE;
    uint32_t requesterNode = 0;
    ScannedTarget target{};
    uint32_t pin = DEFAULT_TARGET_PIN;
    bool hasExplicitPin = false;
    bool force = false;

    // GET / INFO
    GetSection getSection = GetSection::ALL;

    // SET
    SetField setField = SetField::LORA_REGION;
    uint32_t numVal = 0;
    int32_t signedVal = 0;
    bool boolVal = false;
    char strVal[32]{};
    uint8_t keyBytes[32]{};
    uint8_t keyLen = 0;

    // APPLY_PROFILE
    RecoveryProfile profile{};

    // FLASH
    StagedImage image{};
};

enum class WorkerEvtType : uint8_t {
    NONE = 0,
    SCAN_RESULT,
    TEXT_REPLY,
    PROGRESS,
    DONE_OK,
    DONE_ERR,
};

struct WorkerEvt {
    WorkerEvtType type = WorkerEvtType::NONE;
    uint32_t requesterNode = 0;
    uint8_t progressPct = 0;
    uint16_t speedKbpsX10 = 0;
    size_t targetCount = 0;
    ScannedTarget targets[MAX_SCAN_TARGETS]{};
    char message[768]{};
};

inline void formatMac(const uint8_t mac[6], char *out, size_t outLen)
{
    snprintf(out, outLen, "%02X:%02X:%02X:%02X:%02X:%02X", mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
}

} // namespace proximityota
