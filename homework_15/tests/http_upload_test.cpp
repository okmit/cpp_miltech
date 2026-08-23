#include "net/result_uploader.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

namespace {

// Локальний сервер для тестів: віддає відповіді по черзі.
class FakeServer {
public:
    ~FakeServer() { stop(); }

    void add(int status, const std::string& body) { replies_.push_back({status, body}); }

    int start()
    {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (listen_fd_ < 0) {
            return 0;
        }

        int yes = 1;
        ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = 0;
        if (::bind(listen_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
            stop();
            return 0;
        }
        if (::listen(listen_fd_, 8) < 0) {
            stop();
            return 0;
        }

        socklen_t len = sizeof(addr);
        if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&addr), &len) < 0) {
            stop();
            return 0;
        }

        running_ = true;
        thread_ = std::thread([this]() { serve(); });
        return ntohs(addr.sin_port);
    }

    void stop()
    {
        running_ = false;
        if (listen_fd_ >= 0) {
            ::shutdown(listen_fd_, SHUT_RDWR);
            ::close(listen_fd_);
            listen_fd_ = -1;
        }
        if (thread_.joinable()) {
            thread_.join();
        }
    }

private:
    struct Reply {
        int status;
        std::string body;
    };

    void serve()
    {
        std::size_t next = 0;
        while (running_) {
            pollfd pfd{listen_fd_, POLLIN, 0};
            if (::poll(&pfd, 1, 50) <= 0) {
                continue;
            }

            const int client = ::accept(listen_fd_, nullptr, nullptr);
            if (client < 0) {
                continue;
            }

            std::string raw;
            while (raw.find("\r\n\r\n") == std::string::npos) {
                char buf[1024];
                const ssize_t n = ::recv(client, buf, sizeof(buf), 0);
                if (n <= 0) {
                    break;
                }
                raw.append(buf, static_cast<std::size_t>(n));
            }

            Reply reply{500, "{}"};
            if (next < replies_.size()) {
                reply = replies_[next++];
            }

            const std::string resp = "HTTP/1.1 " + std::to_string(reply.status) + " X\r\n" +
                "Content-Length: " + std::to_string(reply.body.size()) + "\r\n" +
                "Connection: close\r\n\r\n" + reply.body;
            ::send(client, resp.data(), resp.size(), MSG_NOSIGNAL);
            ::close(client);
        }
    }

    int listen_fd_ = -1;
    bool running_ = false;
    std::thread thread_;
    std::vector<Reply> replies_;
};

std::string writeSim(const std::filesystem::path& dir)
{
    std::filesystem::create_directories(dir);
    const std::filesystem::path path = dir / "simulation.json";
    nlohmann::json payload = {{"totalSteps", 1}, {"steps", nlohmann::json::array({nlohmann::json::object()})}};
    std::ofstream out(path);
    out << payload.dump();
    return path.string();
}

}  // namespace

TEST(Homework15Http, ClassifyStatusCodes)
{
    EXPECT_EQ(classifyStatus(200), AttemptOutcome::Success);
    EXPECT_EQ(classifyStatus(201), AttemptOutcome::Success);
    EXPECT_EQ(classifyStatus(400), AttemptOutcome::Fatal);
    EXPECT_EQ(classifyStatus(401), AttemptOutcome::Fatal);
    EXPECT_EQ(classifyStatus(503), AttemptOutcome::Retryable);
    EXPECT_EQ(classifyTransport(IoStatus::Timeout), AttemptOutcome::Retryable);
}

TEST(Homework15Http, PostThenGetOk)
{
    FakeServer server;
    server.add(201, "{\"ok\":true}");
    server.add(200, "{\"found\":true}");
    const int port = server.start();
    ASSERT_GT(port, 0);

    UploadConfig config;
    config.host = "127.0.0.1";
    config.port = std::to_string(port);
    config.timeout = std::chrono::milliseconds(500);
    config.retry_pause = std::chrono::milliseconds(10);

    ResultUploader uploader(config);
    const TestReport report = uploader.uploadTest("T01", writeSim("/tmp/hw15_ok"));
    EXPECT_EQ(report.status, "OK");
    EXPECT_EQ(report.attempts, 1);
}

TEST(Homework15Http, RetryAfter503)
{
    FakeServer server;
    server.add(503, "{\"error\":\"busy\"}");
    server.add(201, "{\"ok\":true}");
    server.add(200, "{\"found\":true}");
    const int port = server.start();
    ASSERT_GT(port, 0);

    UploadConfig config;
    config.host = "127.0.0.1";
    config.port = std::to_string(port);
    config.timeout = std::chrono::milliseconds(500);
    config.retry_pause = std::chrono::milliseconds(10);

    ResultUploader uploader(config);
    const TestReport report = uploader.uploadTest("T02", writeSim("/tmp/hw15_503"));
    EXPECT_EQ(report.status, "OK");
    EXPECT_EQ(report.attempts, 2);
}

TEST(Homework15Http, NoRetryOn400)
{
    FakeServer server;
    server.add(400, "{\"error\":\"bad\"}");
    server.add(201, "{\"ok\":true}");
    const int port = server.start();
    ASSERT_GT(port, 0);

    UploadConfig config;
    config.host = "127.0.0.1";
    config.port = std::to_string(port);
    config.timeout = std::chrono::milliseconds(500);
    config.retry_pause = std::chrono::milliseconds(10);

    ResultUploader uploader(config);
    const TestReport report = uploader.uploadTest("T03", writeSim("/tmp/hw15_400"));
    EXPECT_EQ(report.status, "FAIL");
    EXPECT_EQ(report.attempts, 1);
}

TEST(Homework15Http, SkipIfNoFile)
{
    ResultUploader uploader(UploadConfig{});
    const TestReport report = uploader.uploadTest("T05", "/tmp/hw15_no_such/simulation.json");
    EXPECT_EQ(report.status, "SKIP");
    EXPECT_EQ(report.attempts, 0);
}
