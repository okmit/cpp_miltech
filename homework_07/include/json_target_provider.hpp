#pragma once

#include "mission_interfaces.hpp"

class JsonTargetProvider : public ITargetProvider {
public:
    JsonTargetProvider();
    ~JsonTargetProvider() override;

    bool load(const char* source);

    int getTargetCount() const override;
    int getTimeSteps() const override;
    const TargetTrack& getTarget(int index) const override;

private:
    void clear();

    TargetTrack* targets = nullptr;
    int target_count = 0;
    int time_steps = 0;
};
