#pragma once

#include "interfaces/mission_interfaces.h"

class AnalyticalSolver : public IBallisticSolver {
public:
    BallisticSolution solve(const DroneConfig& config,
                            const AmmoParams& ammo) const override;
};
