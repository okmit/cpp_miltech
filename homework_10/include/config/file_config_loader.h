#pragma once

#include "interfaces/mission_interfaces.h"

class FileConfigLoader : public IConfigLoader {
public:
    bool load(const std::string& config_source) override;
    const DroneConfig& getConfig() const override;
    const AmmoParams& getAmmoParams() const override;

private:
    DroneConfig config{};
    AmmoParams ammo{};
};
