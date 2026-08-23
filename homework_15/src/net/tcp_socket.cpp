#include "net/tcp_socket.h"

#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>

namespace {

// Чекаємо POLLIN або POLLOUT. rc==0 означає таймаут.
IoStatus waitPoll(int fd, short events, std::chrono::milliseconds timeout)
{
    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = events;

    const int rc = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
    if (rc == 0) {
        return IoStatus::Timeout;
    }
    if (rc < 0) {
        return IoStatus::Error;
    }
    if (pfd.revents & events) {
        return IoStatus::Ok;
    }
    return IoStatus::Error;
}

}  // namespace

TcpSocket::~TcpSocket()
{
    close();
}

TcpSocket::TcpSocket(TcpSocket&& other) noexcept
    : fd_(other.fd_)
{
    other.fd_ = -1;
}

void TcpSocket::close()
{
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

IoStatus TcpSocket::connect(const std::string& host,
                            const std::string& port,
                            std::chrono::milliseconds timeout)
{
    close();

    addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    addrinfo* info = nullptr;
    if (::getaddrinfo(host.c_str(), port.c_str(), &hints, &info) != 0 || info == nullptr) {
        return IoStatus::Error;
    }

    fd_ = ::socket(info->ai_family, info->ai_socktype, info->ai_protocol);
    if (fd_ < 0) {
        ::freeaddrinfo(info);
        return IoStatus::Error;
    }

    // неблок, інакше poll на connect не спрацює
    const int flags = ::fcntl(fd_, F_GETFL, 0);
    ::fcntl(fd_, F_SETFL, flags | O_NONBLOCK);

    const int rc = ::connect(fd_, info->ai_addr, info->ai_addrlen);
    ::freeaddrinfo(info);

    if (rc == 0) {
        return IoStatus::Ok;
    }
    if (errno != EINPROGRESS) {
        close();
        return IoStatus::Error;
    }

    const IoStatus waited = waitPoll(fd_, POLLOUT, timeout);
    if (waited != IoStatus::Ok) {
        close();
        return waited;
    }

    int so_error = 0;
    socklen_t len = sizeof(so_error);
    if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &so_error, &len) < 0 || so_error != 0) {
        close();
        return IoStatus::Error;
    }
    return IoStatus::Ok;
}

IoStatus TcpSocket::sendAll(const std::string& data, std::chrono::milliseconds timeout)
{
    if (fd_ < 0) {
        return IoStatus::Error;
    }

    std::size_t sent = 0;
    while (sent < data.size()) {
        const IoStatus waited = waitPoll(fd_, POLLOUT, timeout);
        if (waited != IoStatus::Ok) {
            return waited;
        }

        // MSG_NOSIGNAL — щоб при обриві не зловити SIGPIPE
        const ssize_t n = ::send(fd_, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                continue;
            }
            return IoStatus::Error;
        }
        if (n == 0) {
            return IoStatus::Closed;
        }
        sent += static_cast<std::size_t>(n);
    }
    return IoStatus::Ok;
}

IoStatus TcpSocket::recvSome(std::string& buffer, std::chrono::milliseconds timeout)
{
    if (fd_ < 0) {
        return IoStatus::Error;
    }

    const IoStatus waited = waitPoll(fd_, POLLIN, timeout);
    if (waited != IoStatus::Ok) {
        return waited;
    }

    char buf[4096];
    const ssize_t n = ::recv(fd_, buf, sizeof(buf), 0);
    if (n < 0) {
        return IoStatus::Error;
    }
    if (n == 0) {
        return IoStatus::Closed;
    }
    buffer.append(buf, static_cast<std::size_t>(n));
    return IoStatus::Ok;
}
