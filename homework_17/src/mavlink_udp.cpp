#include "mavlink_udp.h"

#include <common/mavlink.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>

static const uint8_t kSys = 1;
static const uint8_t kComp = MAV_COMP_ID_AUTOPILOT1;
static const double kLat0 = 50.4501;
static const double kLon0 = 30.5234;
static const double kPi = 3.14159265358979323846;

static uint64_t nowMs()
{
    return (uint64_t)std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

static void xyToGps(float x, float y, double& lat, double& lon)
{
    lat = kLat0 + (y / 111320.0);
    lon = kLon0 + (x / (111320.0 * std::cos(kLat0 * kPi / 180.0)));
}

MavlinkUdp::~MavlinkUdp()
{
    close();
}

void MavlinkUdp::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool MavlinkUdp::open(const std::string& host, uint16_t port)
{
    close();

    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
        return false;
    }

    int flags = ::fcntl(fd_, F_GETFL, 0);
    ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port = htons(0);
    if (::bind(fd_, (sockaddr*)&local, sizeof(local)) < 0) {
        close();
        return false;
    }

    std::memset(&dest_, 0, sizeof(dest_));
    dest_.sin_family = AF_INET;
    dest_.sin_port = htons(port);
    if (::inet_pton(AF_INET, host.c_str(), &dest_.sin_addr) != 1) {
        close();
        return false;
    }
    return true;
}

void MavlinkUdp::sendHeartbeat()
{
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack(kSys, kComp, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, 0, 0,
                               MAV_STATE_ACTIVE);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    ::sendto(fd_, buf, n, 0, (sockaddr*)&dest_, sizeof(dest_));
}

void MavlinkUdp::sendTelemetry(const dlink::Telemetry& t)
{
    double lat = 0;
    double lon = 0;
    xyToGps(t.x, t.y, lat, lon);

    float deg = t.dir * 180.0f / (float)kPi;
    while (deg < 0) {
        deg += 360;
    }
    while (deg >= 360) {
        deg -= 360;
    }
    uint16_t hdg = (uint16_t)(deg * 100);
    if (hdg >= 36000) {
        hdg = 0;
    }

    mavlink_message_t pos{};
    mavlink_msg_global_position_int_pack(kSys, kComp, &pos, t.t_ms, (int32_t)(lat * 1e7),
                                         (int32_t)(lon * 1e7), (int32_t)(t.z * 1000),
                                         (int32_t)(t.z * 1000), (int16_t)(t.vy * 100),
                                         (int16_t)(t.vx * 100), 0, hdg);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, &pos);
    ::sendto(fd_, buf, n, 0, (sockaddr*)&dest_, sizeof(dest_));

    mavlink_message_t att{};
    mavlink_msg_attitude_pack(kSys, kComp, &att, t.t_ms, 0, 0, t.dir, 0, 0, 0);
    n = mavlink_msg_to_send_buffer(buf, &att);
    ::sendto(fd_, buf, n, 0, (sockaddr*)&dest_, sizeof(dest_));
}

void MavlinkUdp::sendDropOnce()
{
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack(kSys, kComp, &msg, 255, 0, MAV_CMD_USER_1, (uint8_t)drop_tries_, 0,
                                  0, 0, 0, drop_lat_, drop_lon_, drop_alt_);
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    uint16_t n = mavlink_msg_to_send_buffer(buf, &msg);
    ::sendto(fd_, buf, n, 0, (sockaddr*)&dest_, sizeof(dest_));
    drop_tries_++;
    drop_t_ms_ = nowMs();
}

void MavlinkUdp::sendDrop(float x, float y, float alt)
{
    if (dropping_) {
        return;
    }
    double lat = 0;
    double lon = 0;
    xyToGps(x, y, lat, lon);
    drop_lat_ = (float)lat;
    drop_lon_ = (float)lon;
    drop_alt_ = alt;
    dropping_ = true;
    drop_ack_.store(false);
    drop_fail_.store(false);
    drop_tries_ = 0;
    sendDropOnce();
}

void MavlinkUdp::poll()
{
    if (fd_ < 0) {
        return;
    }

    uint8_t buf[512];
    ssize_t n = ::recvfrom(fd_, buf, sizeof(buf), 0, nullptr, nullptr);
    while (n > 0) {
        mavlink_message_t msg{};
        mavlink_status_t status{};
        for (ssize_t i = 0; i < n; i++) {
            if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
                if (msg.msgid == MAVLINK_MSG_ID_COMMAND_ACK) {
                    mavlink_command_ack_t ack{};
                    mavlink_msg_command_ack_decode(&msg, &ack);
                    if (ack.command == MAV_CMD_USER_1 && ack.result == MAV_RESULT_ACCEPTED) {
                        drop_ack_.store(true);
                        dropping_ = false;
                    }
                }
            }
        }
        n = ::recvfrom(fd_, buf, sizeof(buf), 0, nullptr, nullptr);
    }

    if (dropping_ && !drop_ack_ && nowMs() - drop_t_ms_ >= 250) {
        if (drop_tries_ >= 5) {
            dropping_ = false;
            drop_fail_.store(true);
            std::cout << "ACK not received\n";
        } else {
            sendDropOnce();
        }
    }
}
