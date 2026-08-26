#pragma once

#include "drone_link.h"
#include "interfaces/mission_interfaces.h"

class UartConfigLoader : public IConfigLoader {
public:
    void feedAmmo(const dlink::AmmoCfg& cfg);
    void feedConfig(const dlink::DroneCfg& cfg);
    void feedTelemetry(const dlink::Telemetry& telem);

    bool isReady() const;

    bool load(const std::string& config_source) override;
    const DroneConfig& getConfig() const override;
    const AmmoParams& getAmmoParams() const override;

private:
    DroneConfig config{};
    AmmoParams ammo{};
    bool have_ammo_ = false;
    bool have_config_ = false;
    bool have_telem_ = false;
};
