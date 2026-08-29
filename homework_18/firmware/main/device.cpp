#include "device.h"

#include <cstdio>
#include <cstring>

void device_init(Device* d)
{
    d->period_ms = 200;
    strcpy(d->mode, "fast");
    d->last_t = 0;
    d->dt = 0;
    d->dt_min = 0;
    d->dt_max = 0;
    d->n_ticks = 0;
}

bool device_command(Device* d, const char* line, char* reply)
{
    int ms = 0;
    if (sscanf(line, "p %d", &ms) == 1) {
        if (ms < 50) {
            ms = 50;
        }
        if (ms > 2000) {
            ms = 2000;
        }
        d->period_ms = (unsigned)ms;
        if (d->period_ms <= 200) {
            strcpy(d->mode, "fast");
        } else {
            strcpy(d->mode, "slow");
        }
        sprintf(reply, "ok period=%u\n", d->period_ms);
        return true;
    }

    sprintf(reply, "err unknown\n");
    return false;
}

void device_tick(Device* d, unsigned now_ms)
{
    if (d->n_ticks > 0) {
        d->dt = now_ms - d->last_t;
        if (d->n_ticks == 1) {
            d->dt_min = d->dt;
            d->dt_max = d->dt;
        } else {
            if (d->dt < d->dt_min) {
                d->dt_min = d->dt;
            }
            if (d->dt > d->dt_max) {
                d->dt_max = d->dt;
            }
        }
    }
    d->last_t = now_ms;
    d->n_ticks++;
}

void device_report(const Device* d, unsigned now_ms, float ax, float ay, float az, char* out)
{
    sprintf(out,
            "t=%u ms ax=%.2f ay=%.2f az=%.2f mode=%s dt=%u min=%u max=%u\n",
            now_ms,
            ax,
            ay,
            az,
            d->mode,
            d->dt,
            d->dt_min,
            d->dt_max);
}
