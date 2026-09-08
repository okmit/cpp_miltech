#pragma once

#include "drone_link.h"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>

class UartLink {
public:
    using PacketHandler = std::function<void(uint8_t type, const uint8_t* payload, uint8_t len)>;

    UartLink() = default;
    ~UartLink();

    UartLink(const UartLink&) = delete;
    UartLink& operator=(const UartLink&) = delete;

    bool open(const char* device);
    void close();
    bool isOpen() const;

    // Non-blocking read; invokes handler for each complete valid frame.
    int poll(const PacketHandler& handler);

    bool sendControl(float accel, float turn_rate);
    bool send(uint8_t type, const void* payload, uint8_t payload_len);

private:
    int fd_ = -1;
    dlink::Parser parser_{};
    mutable std::mutex io_mutex_{};
};
