#include "device.h"

#include <cstdio>
#include <cstring>

int main()
{
    Device d;
    device_init(&d);

    char reply[80];
    device_command(&d, "p 500", reply);
    printf("%s", reply);

    if (d.period_ms != 500) {
        printf("fail: period\n");
        return 1;
    }
    if (strcmp(d.mode, "slow") != 0) {
        printf("fail: mode\n");
        return 1;
    }

    device_command(&d, "p 100", reply);
    printf("%s", reply);

    device_tick(&d, 1000);
    device_tick(&d, 1100);

    char line[160];
    device_report(&d, 1100, 0.02f, -0.01f, 1.00f, line);
    printf("%s", line);
    return 0;
}
