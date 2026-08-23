#pragma once

#include <chrono>
#include <string>

// Ok / таймаут / сервер закрив / помилка.
enum class IoStatus { Ok, Timeout, Closed, Error };

// TCP-сокет, close в деструкторі.
// poll щоб connect і recv не висіли довше 2с.
class TcpSocket {
public:
    TcpSocket() = default;
    ~TcpSocket();

    TcpSocket(const TcpSocket&) = delete;
    TcpSocket& operator=(const TcpSocket&) = delete;
    TcpSocket(TcpSocket&& other) noexcept;

    // timeout на connect і на кожен send/recv
    IoStatus connect(const std::string& host,
                     const std::string& port,
                     std::chrono::milliseconds timeout);

    IoStatus sendAll(const std::string& data, std::chrono::milliseconds timeout);
    IoStatus recvSome(std::string& buffer, std::chrono::milliseconds timeout);

    void close();

private:
    int fd_ = -1;
};
