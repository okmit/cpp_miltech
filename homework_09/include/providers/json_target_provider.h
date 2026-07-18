#pragma once

#include "interfaces/mission_interfaces.h"
#include <string>
#include <vector>

class JsonTargetProvider : public ITargetProvider {
public:
    bool load(const std::string& source);

    int getTargetCount() const override;
    int getTimeSteps() const override;
    const TargetTrack& getTarget(int index) const override;

    std::vector<TargetTrack> targets;
    int time_steps = 0;
};
