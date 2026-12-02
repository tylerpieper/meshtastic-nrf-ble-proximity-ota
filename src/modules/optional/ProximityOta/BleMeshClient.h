#pragma once

#include "ProximityOtaTypes.h"
#include "NimbleCentral.h"
#include <cstddef>
#include <cstdint>

namespace proximityota
{

class BleMeshClient
{
  public:
    bool fetchSnapshot(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, NodeInfoSnapshot &out,
                       char *errBuf, size_t errLen);

    bool applySingleSetting(NimbleCentral &ble, const ScannedTarget &target, const WorkerCmd &cmd, char *replyBuf,
                            size_t replyLen);

    bool applyProfile(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, const RecoveryProfile &prof,
                      char *replyBuf, size_t replyLen);

    bool rebootTarget(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, char *replyBuf, size_t replyLen);

    static void formatGetResponse(GetSection section, const NodeInfoSnapshot &snap, char *out, size_t outLen);

    static bool parseRegion(const char *str, meshtastic_Config_LoRaConfig_RegionCode &out);
    static const char *regionName(meshtastic_Config_LoRaConfig_RegionCode r);

    static bool parsePreset(const char *str, meshtastic_Config_LoRaConfig_ModemPreset &out);
    static const char *presetName(meshtastic_Config_LoRaConfig_ModemPreset p);

    static bool parseRole(const char *str, meshtastic_Config_DeviceConfig_Role &out);
    static const char *roleName(meshtastic_Config_DeviceConfig_Role r);

    static const char *pairingModeName(meshtastic_Config_BluetoothConfig_PairingMode m);
    static const char *hwModelName(meshtastic_HardwareModel m);

  private:
    struct MeshHandles {
        uint16_t toRadioVal = 0;
        uint16_t fromRadioVal = 0;
        uint16_t fromNumVal = 0;
        uint16_t fromNumCccd = 0;
    };

    bool connectAndDiscover(NimbleCentral &ble, const ScannedTarget &target, uint32_t pin, MeshHandles &handles,
                            NodeInfoSnapshot *optionalDisBas, char *errBuf, size_t errLen);
    bool drainFromRadio(NimbleCentral &ble, const MeshHandles &handles, uint32_t expectedConfigId, NodeInfoSnapshot &snap,
                        uint32_t timeoutMs);
    bool sendAdmin(NimbleCentral &ble, const MeshHandles &handles, uint32_t destNodeNum,
                   const meshtastic_AdminMessage &admin, bool wantResponse, char *errBuf, size_t errLen);

    uint32_t nextPacketId();
    uint32_t packetSeq = 1;
};

} // namespace proximityota
