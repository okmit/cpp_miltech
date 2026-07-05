#pragma once

#include "mission_interfaces.hpp"

class AnalyticalSolver : public IBallisticSolver {
public:
    BallisticSolution solve(const DroneConfig& config,
                            const AmmoParams& ammo) const override;
};
