#include "uart.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

UartLink::~UartLink()
{
    close();
}

bool UartLink::open(const char* device)
{
    close();

    fd_ = ::open(device, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        return false;
    }

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
        close();
        return false;
    }

    cfmakeraw(&tio);
    cfsetispeed(&tio, B115200);
    cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
        close();
        return false;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
}

void UartLink::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool UartLink::isOpen() const
{
    return fd_ >= 0;
}

int UartLink::poll(const PacketHandler& handler)
{
    if (fd_ < 0) {
        return -1;
    }

    std::lock_guard<std::mutex> lock(io_mutex_);

    uint8_t buf[256];
    const int n = static_cast<int>(::read(fd_, buf, sizeof(buf)));
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            return 0;
        }
        return -1;
    }

    uint8_t type = 0;
    uint8_t len = 0;
    uint8_t payload[260];
    int frames = 0;
    for (int i = 0; i < n; ++i) {
        if (parser_.feed(buf[i], type, payload, len)) {
            if (handler) {
                handler(type, payload, len);
            }
            ++frames;
        }
    }
    return frames;
}

bool UartLink::sendControl(float accel, float turn_rate)
{
    if (fd_ < 0) {
        return false;
    }

    std::lock_guard<std::mutex> lock(io_mutex_);

    dlink::Control control{accel, turn_rate};
    uint8_t out[64];
    const size_t m = dlink::encode(dlink::PKT_CONTROL, &control, sizeof(control), out);

    size_t written = 0;
    while (written < m) {
        const ssize_t n = ::write(fd_, out + written, m - written);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            return false;
        }
        written += static_cast<size_t>(n);
    }
    return true;
}
