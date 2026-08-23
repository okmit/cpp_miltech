#pragma once

#include "net/tcp_socket.h"

#include <chrono>
#include <string>
#include <utility>
#include <vector>

struct HttpResult {
    IoStatus transport = IoStatus::Error;
    int status_code = 0;
    std::string body;
};

class HttpClient {
public:
    HttpClient(std::string host, std::string port, std::chrono::milliseconds timeout);

    HttpResult get(const std::string& path,
                   const std::vector<std::pair<std::string, std::string>>& headers) const;
    HttpResult post(const std::string& path,
                    const std::vector<std::pair<std::string, std::string>>& headers,
                    const std::string& body) const;

private:
    HttpResult request(const std::string& method,
                       const std::string& path,
                       const std::vector<std::pair<std::string, std::string>>& headers,
                       const std::string& body) const;

    std::string host_;
    std::string port_;
    std::chrono::milliseconds timeout_{};
};
