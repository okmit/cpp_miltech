#pragma once

#include <cstdint>

struct Device {
    unsigned period_ms;
    char mode[8];
    unsigned last_t;
    unsigned dt;
    unsigned dt_min;
    unsigned dt_max;
    int n_ticks;
};

void device_init(Device* d);
bool device_command(Device* d, const char* line, char* reply);
void device_tick(Device* d, unsigned now_ms);
void device_report(const Device* d, unsigned now_ms, float ax, float ay, float az, char* out);
