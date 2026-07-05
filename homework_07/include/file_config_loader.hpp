#pragma once

#include "mission_interfaces.hpp"

class FileConfigLoader : public IConfigLoader {
public:
    bool load(const char* config_source) override;
    const DroneConfig& getConfig() const override;
    const AmmoParams& getAmmoParams() const override;

private:
    DroneConfig config{};
    AmmoParams ammo{};
};
