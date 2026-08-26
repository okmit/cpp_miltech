#pragma once

#include "drone_link.h"

#include <atomic>
#include <cstdint>
#include <netinet/in.h>
#include <string>

class MavlinkUdp {
public:
    MavlinkUdp() = default;
    ~MavlinkUdp();

    MavlinkUdp(const MavlinkUdp&) = delete;
    MavlinkUdp& operator=(const MavlinkUdp&) = delete;

    bool open(const std::string& host, uint16_t port);
    void close();

    void sendHeartbeat();
    void sendTelemetry(const dlink::Telemetry& t);
    void sendDrop(float x, float y, float alt);
    void poll();

    bool dropAck() const { return drop_ack_.load(); }
    bool dropFail() const { return drop_fail_.load(); }

private:
    void sendDropOnce();

    int fd_ = -1;
    sockaddr_in dest_{};

    bool dropping_ = false;
    std::atomic<bool> drop_ack_{false};
    std::atomic<bool> drop_fail_{false};
    int drop_tries_ = 0;
    uint64_t drop_t_ms_ = 0;
    float drop_lat_ = 0;
    float drop_lon_ = 0;
    float drop_alt_ = 0;
};
