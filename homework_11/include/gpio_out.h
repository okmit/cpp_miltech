#pragma once

#include <string>

struct gpiod_chip;
struct gpiod_line;

class GpioOut {
public:
    GpioOut() = default;
    ~GpioOut();

    GpioOut(const GpioOut&) = delete;
    GpioOut& operator=(const GpioOut&) = delete;

    bool open(const std::string& chip_name, unsigned start_line, unsigned drop_line);
    void close();

    bool setStart(bool high);

    bool dropPulse(int duration_us = 100000);

    bool dropDone() const;

private:
    gpiod_chip* chip_ = nullptr;
    gpiod_line* start_ = nullptr;
    gpiod_line* drop_ = nullptr;
    bool drop_done_ = false;
};
