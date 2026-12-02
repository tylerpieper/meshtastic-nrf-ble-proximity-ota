#include "BleMeshClient.h"

#if defined(ARCH_ESP32) && defined(PROXIMITY_OTA_ENABLED)

#include "DebugConfiguration.h"
#include "FirmwareStore.h"
#include "mesh/Throttle.h"
#include "mesh/generated/meshtastic/admin.pb.h"
#include "mesh/mesh-pb-constants.h"
#include <Arduino.h>
#include <cstdlib>
#include <cstring>

namespace proximityota
{

namespace
{
struct EnumMapEntry {
    int value;
    const char *name;
};

const EnumMapEntry REGION_MAP[] = {
    {meshtastic_Config_LoRaConfig_RegionCode_UNSET, "UNSET"},
    {meshtastic_Config_LoRaConfig_RegionCode_US, "US"},
    {meshtastic_Config_LoRaConfig_RegionCode_EU_433, "EU_433"},
    {meshtastic_Config_LoRaConfig_RegionCode_EU_868, "EU_868"},
    {meshtastic_Config_LoRaConfig_RegionCode_CN, "CN"},
    {meshtastic_Config_LoRaConfig_RegionCode_JP, "JP"},
    {meshtastic_Config_LoRaConfig_RegionCode_ANZ, "ANZ"},
    {meshtastic_Config_LoRaConfig_RegionCode_KR, "KR"},
    {meshtastic_Config_LoRaConfig_RegionCode_TW, "TW"},
    {meshtastic_Config_LoRaConfig_RegionCode_RU, "RU"},
    {meshtastic_Config_LoRaConfig_RegionCode_IN, "IN"},
    {meshtastic_Config_LoRaConfig_RegionCode_NZ_865, "NZ_865"},
    {meshtastic_Config_LoRaConfig_RegionCode_TH, "TH"},
    {meshtastic_Config_LoRaConfig_RegionCode_LORA_24, "LORA_24"},
    {meshtastic_Config_LoRaConfig_RegionCode_UA_433, "UA_433"},
    {meshtastic_Config_LoRaConfig_RegionCode_UA_868, "UA_868"},
    {meshtastic_Config_LoRaConfig_RegionCode_MY_433, "MY_433"},
    {meshtastic_Config_LoRaConfig_RegionCode_MY_919, "MY_919"},
    {meshtastic_Config_LoRaConfig_RegionCode_SG_923, "SG_923"},
    {meshtastic_Config_LoRaConfig_RegionCode_ANZ_433, "ANZ_433"},
};

const EnumMapEntry PRESET_MAP[] = {
    {meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST, "LONG_FAST"},
    {meshtastic_Config_LoRaConfig_ModemPreset_LONG_SLOW, "LONG_SLOW"},
    {meshtastic_Config_LoRaConfig_ModemPreset_VERY_LONG_SLOW, "VERY_LONG_SLOW"},
    {meshtastic_Config_LoRaConfig_ModemPreset_MEDIUM_SLOW, "MEDIUM_SLOW"},
    {meshtastic_Config_LoRaConfig_ModemPreset_MEDIUM_FAST, "MEDIUM_FAST"},
    {meshtastic_Config_LoRaConfig_ModemPreset_SHORT_SLOW, "SHORT_SLOW"},
    {meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST, "SHORT_FAST"},
    {meshtastic_Config_LoRaConfig_ModemPreset_LONG_MODERATE, "LONG_MODERATE"},
    {meshtastic_Config_LoRaConfig_ModemPreset_SHORT_TURBO, "SHORT_TURBO"},
    {meshtastic_Config_LoRaConfig_ModemPreset_LONG_TURBO, "LONG_TURBO"},
};

const EnumMapEntry ROLE_MAP[] = {
    {meshtastic_Config_DeviceConfig_Role_CLIENT, "CLIENT"},
    {meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE, "CLIENT_MUTE"},
    {meshtastic_Config_DeviceConfig_Role_ROUTER, "ROUTER"},
    {meshtastic_Config_DeviceConfig_Role_ROUTER_CLIENT, "ROUTER_CLIENT"},
    {meshtastic_Config_DeviceConfig_Role_REPEATER, "REPEATER"},
    {meshtastic_Config_DeviceConfig_Role_TRACKER, "TRACKER"},
    {meshtastic_Config_DeviceConfig_Role_SENSOR, "SENSOR"},
    {meshtastic_Config_DeviceConfig_Role_TAK, "TAK"},
    {meshtastic_Config_DeviceConfig_Role_CLIENT_HIDDEN, "CLIENT_HIDDEN"},
    {meshtastic_Config_DeviceConfig_Role_LOST_AND_FOUND, "LOST_AND_FOUND"},
    {meshtastic_Config_DeviceConfig_Role_TAK_TRACKER, "TAK_TRACKER"},
    {meshtastic_Config_DeviceConfig_Role_ROUTER_LATE, "ROUTER_LATE"},
    {meshtastic_Config_DeviceConfig_Role_CLIENT_BASE, "CLIENT_BASE"},
};

template <typename EnumT>
bool lookupEnum(const char *str, const EnumMapEntry *table, size_t count, EnumT &out)
{
    if (!str || !*str)
        return false;
    for (size_t i = 0; i < count; i++) {
        if (strcasecmp(str, table[i].name) == 0) {
            out = static_cast<EnumT>(table[i].value);
            return true;
        }
    }
    char *end = nullptr;
    long num = strtol(str, &end, 10);
    if (end != str && *end == '\0') {
        for (size_t i = 0; i < count; i++) {
            if (table[i].value == num) {
                out = static_cast<EnumT>(num);
                return true;
            }
        }
    }
    return false;
}

const char *lookupName(int val, const EnumMapEntry *table, size_t count, const char *fallback)
{
    for (size_t i = 0; i < count; i++) {
        if (table[i].value == val)
            return table[i].name;
    }
    return fallback;
}
} // namespace

bool BleMeshClient::parseRegion(const char *str, meshtastic_Config_LoRaConfig_RegionCode &out)
{
    return lookupEnum(str, REGION_MAP, sizeof(REGION_MAP) / sizeof(REGION_MAP[0]), out);
}

const char *BleMeshClient::regionName(meshtastic_Config_LoRaConfig_RegionCode r)
{
    return lookupName(r, REGION_MAP, sizeof(REGION_MAP) / sizeof(REGION_MAP[0]), "?");
}

bool BleMeshClient::parsePreset(const char *str, meshtastic_Config_LoRaConfig_ModemPreset &out)
{
    return lookupEnum(str, PRESET_MAP, sizeof(PRESET_MAP) / sizeof(PRESET_MAP[0]), out);
}

const char *BleMeshClient::presetName(meshtastic_Config_LoRaConfig_ModemPreset p)
{
    return lookupName(p, PRESET_MAP, sizeof(PRESET_MAP) / sizeof(PRESET_MAP[0]), "?");
}

bool BleMeshClient::parseRole(const char *str, meshtastic_Config_DeviceConfig_Role &out)
{
    return lookupEnum(str, ROLE_MAP, sizeof(ROLE_MAP) / sizeof(ROLE_MAP[0]), out);
}

const char *BleMeshClient::roleName(meshtastic_Config_DeviceConfig_Role r)
{
    return lookupName(r, ROLE_MAP, sizeof(ROLE_MAP) / sizeof(ROLE_MAP[0]), "?");
}

const char *BleMeshClient::pairingModeName(meshtastic_Config_BluetoothConfig_PairingMode m)
{
    switch (m) {
    case meshtastic_Config_BluetoothConfig_PairingMode_RANDOM_PIN:
        return "RANDOM_PIN";
    case meshtastic_Config_BluetoothConfig_PairingMode_FIXED_PIN:
        return "FIXED_PIN";
    case meshtastic_Config_BluetoothConfig_PairingMode_NO_PIN:
        return "NO_PIN";
    default:
        return "?";
    }
}

const char *BleMeshClient::hwModelName(meshtastic_HardwareModel m)
{
    switch (m) {
    case meshtastic_HardwareModel_T_ECHO:
        return "T_ECHO";
    case meshtastic_HardwareModel_RAK4631:
        return "RAK4631";
    case meshtastic_HardwareModel_T_ECHO_PLUS:
        return "T_ECHO_PLUS";
    case meshtastic_HardwareModel_HELTEC_MESH_NODE_T114:
        return "T114";
    case meshtastic_HardwareModel_SEEED_WIO_TRACKER_L1:
        return "WIO_TRACKER_L1";
    case meshtastic_HardwareModel_SEEED_WIO_TRACKER_L1_EINK:
        return "WIO_TRACKER_L1_EINK";
    case meshtastic_HardwareModel_T_ECHO_LITE:
        return "T_ECHO_LITE";
    case meshtastic_HardwareModel_T_ECHO_CARD:
        return "T_ECHO_CARD";
    case meshtastic_HardwareModel_SEEED_WIO_TRACKER_L1_PRO_1W:
        return "WIO_TRACKER_L1_PRO_1W";
    default:
        return "OTHER";
    }
}

uint32_t BleMeshClient::nextPacketId()
{
    uint32_t id = (millis() << 8) ^ (packetSeq++);
    if (id == 0)
        id = 1;
    return id;
}

bool BleMeshClient::connectAndDiscover(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, MeshHandles &handles,
                                       NodeInfoSnapshot *optionalDisBas, char *errBuf, size_t errLen)
{
    if (!ble.connect(target.mac, target.addrType, 8000, false)) {
        snprintf(errBuf, errLen, "ERR_BLE_CONNECT");
        return false;
    }
    ble.exchangeMtu(512, 3000);

    // Pair with target if secured (no-op if target is NO_PIN)
    ble.initiateSecurity(pin, 8000);
    if (!ble.isConnected()) {
        snprintf(errBuf, errLen, "ERR_AUTH_PIN");
        return false;
    }

    uint16_t svcStart = 0, svcEnd = 0;
    if (!ble.discoverService(&NimbleCentral::UUID_MESH_SERVICE.u, svcStart, svcEnd, 5000)) {
        snprintf(errBuf, errLen, "ERR_NO_MESH_SVC");
        ble.disconnect();
        return false;
    }

    DiscoveredChar toChr{}, fromChr{}, numChr{};
    if (!ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_TORADIO.u, toChr, 3000) ||
        !ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_FROMRADIO.u, fromChr, 3000)) {
        snprintf(errBuf, errLen, "ERR_NO_MESH_CHRS");
        ble.disconnect();
        return false;
    }

    handles.toRadioVal = toChr.valHandle;
    handles.fromRadioVal = fromChr.valHandle;
    if (ble.discoverChar(svcStart, svcEnd, &NimbleCentral::UUID_FROMNUM.u, numChr, 3000)) {
        handles.fromNumVal = numChr.valHandle;
        if (ble.discoverCccd(numChr.valHandle, svcEnd, handles.fromNumCccd, 2000)) {
            ble.enableNotify(handles.fromNumCccd, false, 2000);
        }
    }

    if (optionalDisBas) {
        uint16_t disStart = 0, disEnd = 0;
        if (ble.discoverService(&NimbleCentral::UUID_DIS_SERVICE.u, disStart, disEnd, 2500)) {
            DiscoveredChar c{};
            size_t len = 0;
            if (ble.discoverChar(disStart, disEnd, &NimbleCentral::UUID_DIS_MODEL.u, c, 2000) &&
                ble.readChar(c.valHandle, reinterpret_cast<uint8_t *>(optionalDisBas->disModel),
                             sizeof(optionalDisBas->disModel) - 1, len, 2000)) {
                optionalDisBas->disModel[len] = '\0';
            }
            if (ble.discoverChar(disStart, disEnd, &NimbleCentral::UUID_DIS_FW_REV.u, c, 2000) &&
                ble.readChar(c.valHandle, reinterpret_cast<uint8_t *>(optionalDisBas->disFwRev),
                             sizeof(optionalDisBas->disFwRev) - 1, len, 2000)) {
                optionalDisBas->disFwRev[len] = '\0';
            }
        }
        uint16_t basStart = 0, basEnd = 0;
        if (ble.discoverService(&NimbleCentral::UUID_BAS_SERVICE.u, basStart, basEnd, 2000)) {
            DiscoveredChar c{};
            uint8_t lvl = 0;
            size_t len = 0;
            if (ble.discoverChar(basStart, basEnd, &NimbleCentral::UUID_BAS_LEVEL.u, c, 2000) &&
                ble.readChar(c.valHandle, &lvl, 1, len, 2000) && len == 1) {
                optionalDisBas->batteryPct = static_cast<int8_t>(lvl);
            }
        }
    }
    return true;
}

bool BleMeshClient::drainFromRadio(NimbleCentral &ble, const MeshHandles &handles, uint32_t expectedConfigId,
                                   NodeInfoSnapshot &snap, uint32_t timeoutMs)
{
    static uint8_t buf[meshtastic_FromRadio_size + 16];
    static meshtastic_FromRadio fr;
    uint32_t startMs = millis();
    bool gotComplete = false;

    while (Throttle::isWithinTimespanMs(startMs, timeoutMs) && ble.isConnected() && !ble.isAbortRequested()) {
        size_t len = 0;
        if (!ble.readChar(handles.fromRadioVal, buf, sizeof(buf), len, 3000)) {
            break;
        }
        if (len == 0) {
            if (gotComplete || expectedConfigId == 0)
                break;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        fr = meshtastic_FromRadio_init_zero;
        if (!pb_decode_from_bytes(buf, len, &meshtastic_FromRadio_msg, &fr))
            continue;

        switch (fr.which_payload_variant) {
        case meshtastic_FromRadio_my_info_tag:
            snap.nodeNum = fr.my_info.my_node_num;
            break;
        case meshtastic_FromRadio_metadata_tag:
            snap.metadata = fr.metadata;
            snap.hasMetadata = true;
            break;
        case meshtastic_FromRadio_config_tag:
            switch (fr.config.which_payload_variant) {
            case meshtastic_Config_lora_tag:
                snap.lora = fr.config.payload_variant.lora;
                snap.hasLora = true;
                break;
            case meshtastic_Config_device_tag:
                snap.device = fr.config.payload_variant.device;
                snap.hasDevice = true;
                break;
            case meshtastic_Config_security_tag:
                snap.security = fr.config.payload_variant.security;
                snap.hasSecurity = true;
                break;
            case meshtastic_Config_bluetooth_tag:
                snap.bluetooth = fr.config.payload_variant.bluetooth;
                snap.hasBluetooth = true;
                break;
            default:
                break;
            }
            break;
        case meshtastic_FromRadio_channel_tag:
            if (fr.channel.index == 0) {
                snap.ch0 = fr.channel;
                snap.hasCh0 = true;
            }
            break;
        case meshtastic_FromRadio_config_complete_id_tag:
            if (fr.config_complete_id == expectedConfigId) {
                gotComplete = true;
            }
            break;
        default:
            break;
        }

        if (gotComplete)
            break;
    }
    return gotComplete || snap.nodeNum != 0;
}

bool BleMeshClient::sendAdmin(NimbleCentral &ble, const MeshHandles &handles, uint32_t destNodeNum,
                              const meshtastic_AdminMessage &admin, bool wantResponse, char *errBuf, size_t errLen)
{
    static meshtastic_ToRadio tr;
    static uint8_t toBuf[meshtastic_ToRadio_size + 16];
    tr = meshtastic_ToRadio_init_zero;
    tr.which_payload_variant = meshtastic_ToRadio_packet_tag;
    meshtastic_MeshPacket &pkt = tr.packet;
    pkt.to = destNodeNum;
    pkt.from = 0;
    pkt.id = nextPacketId();
    pkt.want_ack = true;
    pkt.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
    pkt.decoded.portnum = meshtastic_PortNum_ADMIN_APP;
    pkt.decoded.want_response = wantResponse;

    size_t adminLen = pb_encode_to_bytes(pkt.decoded.payload.bytes, sizeof(pkt.decoded.payload.bytes),
                                         &meshtastic_AdminMessage_msg, &admin);
    if (adminLen == 0) {
        snprintf(errBuf, errLen, "ERR_ENCODE_ADMIN");
        return false;
    }
    pkt.decoded.payload.size = static_cast<pb_size_t>(adminLen);

    size_t toLen = pb_encode_to_bytes(toBuf, sizeof(toBuf), &meshtastic_ToRadio_msg, &tr);
    if (toLen == 0) {
        snprintf(errBuf, errLen, "ERR_ENCODE_TORADIO");
        return false;
    }

    if (!ble.writeChar(handles.toRadioVal, toBuf, toLen, true, 4000)) {
        snprintf(errBuf, errLen, "ERR_WRITE_TORADIO");
        return false;
    }
    return true;
}

bool BleMeshClient::fetchSnapshot(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, NodeInfoSnapshot &out,
                                  char *errBuf, size_t errLen)
{
    memset(&out, 0, sizeof(out));
    out.batteryPct = -1;

    MeshHandles handles{};
    if (!connectAndDiscover(ble, target, pin, handles, &out, errBuf, errLen))
        return false;

    uint32_t nonce = nextPacketId();
    meshtastic_ToRadio tr = meshtastic_ToRadio_init_zero;
    tr.which_payload_variant = meshtastic_ToRadio_want_config_id_tag;
    tr.want_config_id = nonce;

    uint8_t toBuf[32];
    size_t toLen = pb_encode_to_bytes(toBuf, sizeof(toBuf), &meshtastic_ToRadio_msg, &tr);
    if (toLen == 0 || !ble.writeChar(handles.toRadioVal, toBuf, toLen, true, 4000)) {
        snprintf(errBuf, errLen, "ERR_WANT_CONFIG");
        ble.disconnect();
        return false;
    }

    bool ok = drainFromRadio(ble, handles, nonce, out, 10000);
    ble.disconnect();
    if (!ok) {
        snprintf(errBuf, errLen, "ERR_SNAPSHOT_TIMEOUT");
        return false;
    }
    return true;
}

void BleMeshClient::formatGetResponse(GetSection section, const NodeInfoSnapshot &snap, char *out, size_t outLen)
{
    size_t pos = 0;
    auto append = [&](const char *fmt, ...) {
        if (pos >= outLen)
            return;
        va_list ap;
        va_start(ap, fmt);
        int n = vsnprintf(out + pos, outLen - pos, fmt, ap);
        va_end(ap);
        if (n > 0)
            pos = std::min(outLen - 1, pos + static_cast<size_t>(n));
    };

    if (section == GetSection::ALL) {
        const char *hw = snap.hasMetadata ? hwModelName(snap.metadata.hw_model)
                                          : (snap.disModel[0] ? snap.disModel : "?");
        const char *fw = snap.hasMetadata ? snap.metadata.firmware_version
                                          : (snap.disFwRev[0] ? snap.disFwRev : "?");
        append("Node !%08x %s fw=%s bat=%d%%\n", (unsigned)snap.nodeNum, hw, fw, (int)snap.batteryPct);
    }

    if ((section == GetSection::ALL || section == GetSection::LORA) && snap.hasLora) {
        append("LoRa: reg=%s preset=%s slot=%u hop=%u tx=%u pwr=%d ignMqtt=%u\n", regionName(snap.lora.region),
               presetName(snap.lora.modem_preset), (unsigned)snap.lora.channel_num, (unsigned)snap.lora.hop_limit,
               snap.lora.tx_enabled ? 1u : 0u, (int)snap.lora.tx_power, snap.lora.ignore_mqtt ? 1u : 0u);
    }

    if ((section == GetSection::ALL || section == GetSection::DEVICE) && snap.hasDevice) {
        append("Dev: role=%s rebroadcast=%u\n", roleName(snap.device.role), (unsigned)snap.device.rebroadcast_mode);
    }

    if ((section == GetSection::ALL || section == GetSection::CH0) && snap.hasCh0) {
        char pskB64[48]{};
        FirmwareStore::encodeBase64(snap.ch0.settings.psk.bytes, snap.ch0.settings.psk.size, pskB64, sizeof(pskB64));
        append("Ch0: name='%s' psk=%s\n", snap.ch0.settings.name, pskB64[0] ? pskB64 : "<none>");
    }

    if ((section == GetSection::ALL || section == GetSection::ADMIN) && snap.hasSecurity) {
        append("AdminKeys(%u) managed=%u:\n", (unsigned)snap.security.admin_key_count,
               snap.security.is_managed ? 1u : 0u);
        for (pb_size_t i = 0; i < snap.security.admin_key_count && i < 3; i++) {
            char keyB64[52]{};
            FirmwareStore::encodeBase64(snap.security.admin_key[i].bytes, snap.security.admin_key[i].size, keyB64,
                                        sizeof(keyB64));
            if (section == GetSection::ADMIN) {
                append(" [%u] %s\n", (unsigned)i, keyB64);
            } else {
                append(" [%u] %.12s...\n", (unsigned)i, keyB64);
            }
        }
    }

    if ((section == GetSection::ALL || section == GetSection::BT) && snap.hasBluetooth) {
        append("BT: en=%u mode=%s pin=%06lu\n", snap.bluetooth.enabled ? 1u : 0u,
               pairingModeName(snap.bluetooth.mode), (unsigned long)snap.bluetooth.fixed_pin);
    }

    if (pos == 0) {
        snprintf(out, outLen, "No data for section");
    }
}

bool BleMeshClient::applySingleSetting(NimbleCentral &ble, const ScannedTarget &target, const WorkerCmd &cmd, char *replyBuf,
                                       size_t replyLen)
{
    static NodeInfoSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.batteryPct = -1;
    char errBuf[96]{};
    MeshHandles handles{};

    if (!connectAndDiscover(ble, target, cmd.pin, handles, &snap, errBuf, sizeof(errBuf))) {
        snprintf(replyBuf, replyLen, "%s", errBuf);
        return false;
    }

    uint32_t nonce = nextPacketId();
    meshtastic_ToRadio tr = meshtastic_ToRadio_init_zero;
    tr.which_payload_variant = meshtastic_ToRadio_want_config_id_tag;
    tr.want_config_id = nonce;
    uint8_t toBuf[32];
    size_t toLen = pb_encode_to_bytes(toBuf, sizeof(toBuf), &meshtastic_ToRadio_msg, &tr);
    if (toLen == 0 || !ble.writeChar(handles.toRadioVal, toBuf, toLen, true, 4000) ||
        !drainFromRadio(ble, handles, nonce, snap, 10000)) {
        ble.disconnect();
        snprintf(replyBuf, replyLen, "ERR_READ_CURRENT_CFG");
        return false;
    }

    meshtastic_AdminMessage admin = meshtastic_AdminMessage_init_zero;
    bool ok = true;

    switch (cmd.setField) {
    case SetField::LORA_REGION:
    case SetField::LORA_PRESET:
    case SetField::LORA_SLOT:
    case SetField::LORA_HOP:
    case SetField::LORA_TX:
    case SetField::LORA_TXPOW:
    case SetField::LORA_IGNOREMQTT:
        if (!snap.hasLora) {
            ok = false;
            snprintf(replyBuf, replyLen, "ERR_NO_LORA_CFG");
            break;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        admin.set_config.which_payload_variant = meshtastic_Config_lora_tag;
        admin.set_config.payload_variant.lora = snap.lora;
        if (cmd.setField == SetField::LORA_REGION)
            admin.set_config.payload_variant.lora.region =
                static_cast<meshtastic_Config_LoRaConfig_RegionCode>(cmd.numVal);
        else if (cmd.setField == SetField::LORA_PRESET) {
            admin.set_config.payload_variant.lora.use_preset = true;
            admin.set_config.payload_variant.lora.modem_preset =
                static_cast<meshtastic_Config_LoRaConfig_ModemPreset>(cmd.numVal);
        } else if (cmd.setField == SetField::LORA_SLOT)
            admin.set_config.payload_variant.lora.channel_num = static_cast<uint16_t>(cmd.numVal);
        else if (cmd.setField == SetField::LORA_HOP)
            admin.set_config.payload_variant.lora.hop_limit = cmd.numVal;
        else if (cmd.setField == SetField::LORA_TX)
            admin.set_config.payload_variant.lora.tx_enabled = cmd.boolVal;
        else if (cmd.setField == SetField::LORA_TXPOW)
            admin.set_config.payload_variant.lora.tx_power = static_cast<int8_t>(cmd.signedVal);
        else if (cmd.setField == SetField::LORA_IGNOREMQTT)
            admin.set_config.payload_variant.lora.ignore_mqtt = cmd.boolVal;
        break;

    case SetField::CH0:
        if (!snap.hasCh0) {
            snap.ch0 = meshtastic_Channel_init_zero;
            snap.ch0.index = 0;
            snap.ch0.role = meshtastic_Channel_Role_PRIMARY;
            snap.ch0.has_settings = true;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_channel_tag;
        admin.set_channel = snap.ch0;
        admin.set_channel.index = 0;
        admin.set_channel.has_settings = true;
        strncpy(admin.set_channel.settings.name, cmd.strVal, sizeof(admin.set_channel.settings.name) - 1);
        admin.set_channel.settings.name[sizeof(admin.set_channel.settings.name) - 1] = '\0';
        admin.set_channel.settings.psk.size = cmd.keyLen;
        if (cmd.keyLen > 0)
            memcpy(admin.set_channel.settings.psk.bytes, cmd.keyBytes, cmd.keyLen);
        break;

    case SetField::ADMIN_KEY:
        if (!snap.hasSecurity) {
            ok = false;
            snprintf(replyBuf, replyLen, "ERR_NO_SEC_CFG");
            break;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        admin.set_config.which_payload_variant = meshtastic_Config_security_tag;
        admin.set_config.payload_variant.security = snap.security;
        {
            auto &sec = admin.set_config.payload_variant.security;
            bool exists = false;
            for (pb_size_t i = 0; i < sec.admin_key_count; i++) {
                if (sec.admin_key[i].size == 32 && memcmp(sec.admin_key[i].bytes, cmd.keyBytes, 32) == 0) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                pb_size_t slot = (sec.admin_key_count < 3) ? sec.admin_key_count++ : 2;
                sec.admin_key[slot].size = 32;
                memcpy(sec.admin_key[slot].bytes, cmd.keyBytes, 32);
            }
        }
        break;

    case SetField::ADMIN_KEY_CLEAR:
        if (!snap.hasSecurity) {
            ok = false;
            snprintf(replyBuf, replyLen, "ERR_NO_SEC_CFG");
            break;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        admin.set_config.which_payload_variant = meshtastic_Config_security_tag;
        admin.set_config.payload_variant.security = snap.security;
        admin.set_config.payload_variant.security.admin_key_count = 0;
        break;

    case SetField::ROLE:
        if (!snap.hasDevice) {
            ok = false;
            snprintf(replyBuf, replyLen, "ERR_NO_DEV_CFG");
            break;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        admin.set_config.which_payload_variant = meshtastic_Config_device_tag;
        admin.set_config.payload_variant.device = snap.device;
        admin.set_config.payload_variant.device.role =
            static_cast<meshtastic_Config_DeviceConfig_Role>(cmd.numVal);
        break;

    case SetField::BT_PIN:
        if (!snap.hasBluetooth) {
            ok = false;
            snprintf(replyBuf, replyLen, "ERR_NO_BT_CFG");
            break;
        }
        admin.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        admin.set_config.which_payload_variant = meshtastic_Config_bluetooth_tag;
        admin.set_config.payload_variant.bluetooth = snap.bluetooth;
        admin.set_config.payload_variant.bluetooth.enabled = true;
        admin.set_config.payload_variant.bluetooth.mode = meshtastic_Config_BluetoothConfig_PairingMode_FIXED_PIN;
        admin.set_config.payload_variant.bluetooth.fixed_pin = cmd.numVal;
        break;
    }

    if (ok) {
        ok = sendAdmin(ble, handles, snap.nodeNum, admin, false, errBuf, sizeof(errBuf));
        if (!ok) {
            snprintf(replyBuf, replyLen, "%s", errBuf);
        } else {
            vTaskDelay(pdMS_TO_TICKS(500));
            snprintf(replyBuf, replyLen, "OK: setting sent to !%08x", (unsigned)snap.nodeNum);
        }
    }

    ble.disconnect();
    return ok;
}

bool BleMeshClient::applyProfile(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, const RecoveryProfile &prof,
                                 char *replyBuf, size_t replyLen)
{
    static NodeInfoSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.batteryPct = -1;
    char errBuf[96]{};
    MeshHandles handles{};

    if (!connectAndDiscover(ble, target, pin, handles, &snap, errBuf, sizeof(errBuf))) {
        snprintf(replyBuf, replyLen, "%s", errBuf);
        return false;
    }

    uint32_t nonce = nextPacketId();
    meshtastic_ToRadio tr = meshtastic_ToRadio_init_zero;
    tr.which_payload_variant = meshtastic_ToRadio_want_config_id_tag;
    tr.want_config_id = nonce;
    uint8_t toBuf[32];
    size_t toLen = pb_encode_to_bytes(toBuf, sizeof(toBuf), &meshtastic_ToRadio_msg, &tr);
    if (toLen == 0 || !ble.writeChar(handles.toRadioVal, toBuf, toLen, true, 4000) ||
        !drainFromRadio(ble, handles, nonce, snap, 10000)) {
        ble.disconnect();
        snprintf(replyBuf, replyLen, "ERR_READ_CURRENT_CFG");
        return false;
    }

    meshtastic_AdminMessage beginMsg = meshtastic_AdminMessage_init_zero;
    beginMsg.which_payload_variant = meshtastic_AdminMessage_begin_edit_settings_tag;
    beginMsg.begin_edit_settings = true;
    if (!sendAdmin(ble, handles, snap.nodeNum, beginMsg, false, errBuf, sizeof(errBuf))) {
        ble.disconnect();
        snprintf(replyBuf, replyLen, "%s", errBuf);
        return false;
    }

    bool ok = true;
    if (snap.hasLora && (prof.hasRegion || prof.hasPreset || prof.hasSlot || prof.hasHop || prof.hasTxEnabled ||
                         prof.hasTxPower || prof.hasIgnoreMqtt)) {
        meshtastic_AdminMessage msg = meshtastic_AdminMessage_init_zero;
        msg.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        msg.set_config.which_payload_variant = meshtastic_Config_lora_tag;
        msg.set_config.payload_variant.lora = snap.lora;
        auto &l = msg.set_config.payload_variant.lora;
        if (prof.hasRegion)
            l.region = prof.region;
        if (prof.hasPreset) {
            l.use_preset = true;
            l.modem_preset = prof.preset;
        }
        if (prof.hasSlot)
            l.channel_num = prof.slot;
        if (prof.hasHop)
            l.hop_limit = prof.hop;
        if (prof.hasTxEnabled)
            l.tx_enabled = prof.txEnabled;
        if (prof.hasTxPower)
            l.tx_power = prof.txPower;
        if (prof.hasIgnoreMqtt)
            l.ignore_mqtt = prof.ignoreMqtt;
        ok = sendAdmin(ble, handles, snap.nodeNum, msg, false, errBuf, sizeof(errBuf));
    }

    if (ok && (prof.hasCh0Name || prof.hasCh0Psk)) {
        meshtastic_AdminMessage msg = meshtastic_AdminMessage_init_zero;
        msg.which_payload_variant = meshtastic_AdminMessage_set_channel_tag;
        if (snap.hasCh0)
            msg.set_channel = snap.ch0;
        msg.set_channel.index = 0;
        msg.set_channel.role = meshtastic_Channel_Role_PRIMARY;
        msg.set_channel.has_settings = true;
        if (prof.hasCh0Name)
            strncpy(msg.set_channel.settings.name, prof.ch0Name, sizeof(msg.set_channel.settings.name) - 1);
        if (prof.hasCh0Psk) {
            msg.set_channel.settings.psk.size = prof.ch0PskLen;
            if (prof.ch0PskLen > 0)
                memcpy(msg.set_channel.settings.psk.bytes, prof.ch0Psk, prof.ch0PskLen);
        }
        ok = sendAdmin(ble, handles, snap.nodeNum, msg, false, errBuf, sizeof(errBuf));
    }

    if (ok && snap.hasSecurity && prof.adminKeyCount > 0) {
        meshtastic_AdminMessage msg = meshtastic_AdminMessage_init_zero;
        msg.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        msg.set_config.which_payload_variant = meshtastic_Config_security_tag;
        msg.set_config.payload_variant.security = snap.security;
        msg.set_config.payload_variant.security.admin_key_count = prof.adminKeyCount;
        for (uint8_t i = 0; i < prof.adminKeyCount && i < 3; i++) {
            msg.set_config.payload_variant.security.admin_key[i].size = 32;
            memcpy(msg.set_config.payload_variant.security.admin_key[i].bytes, prof.adminKeys[i], 32);
        }
        ok = sendAdmin(ble, handles, snap.nodeNum, msg, false, errBuf, sizeof(errBuf));
    }

    if (ok && snap.hasDevice && prof.hasRole) {
        meshtastic_AdminMessage msg = meshtastic_AdminMessage_init_zero;
        msg.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        msg.set_config.which_payload_variant = meshtastic_Config_device_tag;
        msg.set_config.payload_variant.device = snap.device;
        msg.set_config.payload_variant.device.role = prof.role;
        ok = sendAdmin(ble, handles, snap.nodeNum, msg, false, errBuf, sizeof(errBuf));
    }

    if (ok && snap.hasBluetooth && prof.hasBtPin) {
        meshtastic_AdminMessage msg = meshtastic_AdminMessage_init_zero;
        msg.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        msg.set_config.which_payload_variant = meshtastic_Config_bluetooth_tag;
        msg.set_config.payload_variant.bluetooth = snap.bluetooth;
        msg.set_config.payload_variant.bluetooth.enabled = true;
        msg.set_config.payload_variant.bluetooth.mode = meshtastic_Config_BluetoothConfig_PairingMode_FIXED_PIN;
        msg.set_config.payload_variant.bluetooth.fixed_pin = prof.btPin;
        ok = sendAdmin(ble, handles, snap.nodeNum, msg, false, errBuf, sizeof(errBuf));
    }

    if (ok) {
        meshtastic_AdminMessage commitMsg = meshtastic_AdminMessage_init_zero;
        commitMsg.which_payload_variant = meshtastic_AdminMessage_commit_edit_settings_tag;
        commitMsg.commit_edit_settings = true;
        ok = sendAdmin(ble, handles, snap.nodeNum, commitMsg, false, errBuf, sizeof(errBuf));
    }

    if (ok) {
        vTaskDelay(pdMS_TO_TICKS(600));
        snprintf(replyBuf, replyLen, "OK: profile '%s' applied to !%08x", prof.name, (unsigned)snap.nodeNum);
    } else {
        snprintf(replyBuf, replyLen, "%s", errBuf);
    }
    ble.disconnect();
    return ok;
}

bool BleMeshClient::rebootTarget(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, char *replyBuf, size_t replyLen)
{
    static NodeInfoSnapshot snap;
    memset(&snap, 0, sizeof(snap));
    snap.batteryPct = -1;
    char errBuf[96]{};
    MeshHandles handles{};
    if (!connectAndDiscover(ble, target, pin, handles, &snap, errBuf, sizeof(errBuf))) {
        snprintf(replyBuf, replyLen, "%s", errBuf);
        return false;
    }

    uint32_t nonce = nextPacketId();
    meshtastic_ToRadio tr = meshtastic_ToRadio_init_zero;
    tr.which_payload_variant = meshtastic_ToRadio_want_config_id_tag;
    tr.want_config_id = nonce;
    uint8_t toBuf[32];
    size_t toLen = pb_encode_to_bytes(toBuf, sizeof(toBuf), &meshtastic_ToRadio_msg, &tr);
    if (toLen == 0 || !ble.writeChar(handles.toRadioVal, toBuf, toLen, true, 4000) ||
        !drainFromRadio(ble, handles, nonce, snap, 8000)) {
        ble.disconnect();
        snprintf(replyBuf, replyLen, "ERR_READ_NODEINFO");
        return false;
    }

    meshtastic_AdminMessage admin = meshtastic_AdminMessage_init_zero;
    admin.which_payload_variant = meshtastic_AdminMessage_reboot_seconds_tag;
    admin.reboot_seconds = 2;
    bool ok = sendAdmin(ble, handles, snap.nodeNum, admin, false, errBuf, sizeof(errBuf));
    vTaskDelay(pdMS_TO_TICKS(300));
    ble.disconnect();
    if (ok)
        snprintf(replyBuf, replyLen, "OK: !%08x rebooting in 2s", (unsigned)snap.nodeNum);
    else
        snprintf(replyBuf, replyLen, "%s", errBuf);
    return ok;
}

} // namespace proximityota
#endif
