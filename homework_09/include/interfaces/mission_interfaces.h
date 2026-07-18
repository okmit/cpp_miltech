#pragma once

#include "mission_types.h"
#include <string>

class ITargetProvider {
public:
    virtual int getTargetCount() const = 0;
    virtual int getTimeSteps() const = 0;
    virtual const TargetTrack& getTarget(int index) const = 0;
    virtual ~ITargetProvider() = default;
};

class IBallisticSolver {
public:
    virtual BallisticSolution solve(const DroneConfig& config,
                                    const AmmoParams& ammo) const = 0;
    virtual ~IBallisticSolver() = default;
};

class IConfigLoader {
public:
    virtual bool load(const std::string& config_source) = 0;
    virtual const DroneConfig& getConfig() const = 0;
    virtual const AmmoParams& getAmmoParams() const = 0;
    virtual ~IConfigLoader() = default;
};

