#include "net/http_client.h"

#include <sstream>
#include <string>

namespace {

// Перший рядок відповіді: HTTP/1.1 201 Created
int parseStatusCode(const std::string& headers)
{
    const std::size_t a = headers.find(' ');
    if (a == std::string::npos) {
        return 0;
    }
    const std::size_t b = headers.find(' ', a + 1);
    const std::string code = headers.substr(a + 1, (b == std::string::npos ? headers.size() : b) - a - 1);
    try {
        return std::stoi(code);
    } catch (...) {
        return 0;
    }
}

// скільки байт у тілі (якщо сервер написав Content-Length)
int parseContentLength(const std::string& headers)
{
    const std::string key = "Content-Length:";
    const std::size_t pos = headers.find(key);
    if (pos == std::string::npos) {
        return -1;
    }
    const std::size_t start = pos + key.size();
    const std::size_t end = headers.find("\r\n", start);
    try {
        return std::stoi(headers.substr(start, end - start));
    } catch (...) {
        return -1;
    }
}

}  // namespace

HttpClient::HttpClient(std::string host, std::string port, std::chrono::milliseconds timeout)
    : host_(std::move(host))
    , port_(std::move(port))
    , timeout_(timeout)
{
}

HttpResult HttpClient::get(const std::string& path,
                           const std::vector<std::pair<std::string, std::string>>& headers) const
{
    return request("GET", path, headers, "");
}

HttpResult HttpClient::post(const std::string& path,
                            const std::vector<std::pair<std::string, std::string>>& headers,
                            const std::string& body) const
{
    return request("POST", path, headers, body);
}

HttpResult HttpClient::request(const std::string& method,
                               const std::string& path,
                               const std::vector<std::pair<std::string, std::string>>& headers,
                               const std::string& body) const
{
    TcpSocket socket;
    HttpResult result;
    result.transport = socket.connect(host_, port_, timeout_);
    if (result.transport != IoStatus::Ok) {
        return result;
    }

    std::ostringstream req;
    req << method << " " << path << " HTTP/1.1\r\n";
    req << "Host: " << host_ << "\r\n";
    for (const auto& h : headers) {
        req << h.first << ": " << h.second << "\r\n";
    }
    req << "Content-Length: " << body.size() << "\r\n";
    req << "Connection: close\r\n\r\n";  // щоб не парсити keep-alive
    req << body;

    result.transport = socket.sendAll(req.str(), timeout_);
    if (result.transport != IoStatus::Ok) {
        return result;
    }

    std::string raw;
    while (raw.find("\r\n\r\n") == std::string::npos) {
        result.transport = socket.recvSome(raw, timeout_);
        if (result.transport == IoStatus::Closed) {
            break;
        }
        if (result.transport != IoStatus::Ok) {
            return result;
        }
    }

    const std::size_t sep = raw.find("\r\n\r\n");
    if (sep == std::string::npos) {
        result.transport = IoStatus::Error;
        return result;
    }

    result.transport = IoStatus::Ok;
    result.status_code = parseStatusCode(raw.substr(0, sep));
    if (result.status_code < 100) {
        result.transport = IoStatus::Error;
        return result;
    }

    std::string body_part = raw.substr(sep + 4);
    const int length = parseContentLength(raw.substr(0, sep));
    if (length >= 0) {
        while (static_cast<int>(body_part.size()) < length) {
            result.transport = socket.recvSome(body_part, timeout_);
            if (result.transport == IoStatus::Closed) {
                break;
            }
            if (result.transport != IoStatus::Ok) {
                return result;
            }
        }
        result.transport = IoStatus::Ok;
        result.body = body_part.substr(0, static_cast<std::size_t>(length));
        return result;
    }

    // немає Content-Length — читаємо поки сервер не закриє
    while (true) {
        result.transport = socket.recvSome(body_part, timeout_);
        if (result.transport == IoStatus::Closed) {
            break;
        }
        if (result.transport != IoStatus::Ok) {
            return result;
        }
    }
    result.transport = IoStatus::Ok;
    result.body = body_part;
    return result;
}
