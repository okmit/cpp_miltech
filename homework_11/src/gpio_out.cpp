#include "gpio_out.h"

#include <gpiod.h>
#include <unistd.h>

GpioOut::~GpioOut()
{
    close();
}

bool GpioOut::open(const std::string& chip_name, unsigned start_line, unsigned drop_line)
{
    close();

    std::string name = chip_name;
    if (name.rfind("/dev/", 0) == 0) {
        name = name.substr(5);
    }

    chip_ = gpiod_chip_open_by_name(name.c_str());
    if (chip_ == nullptr) {
        return false;
    }

    start_ = gpiod_chip_get_line(chip_, start_line);
    drop_ = gpiod_chip_get_line(chip_, drop_line);
    if (start_ == nullptr || drop_ == nullptr) {
        close();
        return false;
    }

    if (gpiod_line_request_output(start_, "drone", 0) < 0 ||
        gpiod_line_request_output(drop_, "drone", 0) < 0) {
        close();
        return false;
    }

    return true;
}

void GpioOut::close()
{
    if (start_ != nullptr) {
        gpiod_line_release(start_);
        start_ = nullptr;
    }
    if (drop_ != nullptr) {
        gpiod_line_release(drop_);
        drop_ = nullptr;
    }
    if (chip_ != nullptr) {
        gpiod_chip_close(chip_);
        chip_ = nullptr;
    }
}

bool GpioOut::setStart(bool high)
{
    if (start_ == nullptr) {
        return false;
    }
    return gpiod_line_set_value(start_, high ? 1 : 0) == 0;
}

bool GpioOut::dropPulse(int duration_us)
{
    if (drop_done_ || drop_ == nullptr) {
        return false;
    }

    if (gpiod_line_set_value(drop_, 1) != 0) {
        return false;
    }
    drop_done_ = true;
    usleep(static_cast<useconds_t>(duration_us));
    gpiod_line_set_value(drop_, 0);
    return true;
}

bool GpioOut::dropDone() const
{
    return drop_done_;
}
