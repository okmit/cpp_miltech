#pragma once

#include "net/http_client.h"

#include <chrono>
#include <string>
#include <vector>

const char* const kStudentId = "1075";

const char* const kApiKey = "dz12-vX7mK4qT9r2w";
const char* const kServerHost = "cppmiltech.com.ua";
const char* const kServerPort = "80";

// Success — 2xx і GET підтвердив.
// Fatal — 400/401, повторювати немає сенсу.
// Retryable — 503 або таймаут.
enum class AttemptOutcome { Success, Fatal, Retryable };

struct UploadConfig {
    std::string host = kServerHost;
    std::string port = kServerPort;
    std::string student_id = kStudentId;
    std::string api_key = kApiKey;
    std::string results_dir;
    int max_attempts = 5;
    std::chrono::milliseconds retry_pause{1000};
    std::chrono::milliseconds timeout{2000};
};

struct TestReport {
    std::string test_id;
    std::string status;
    int attempts = 0;
    std::string detail;
};

AttemptOutcome classifyStatus(int status_code);
AttemptOutcome classifyTransport(IoStatus transport);

class ResultUploader {
public:
    explicit ResultUploader(UploadConfig config);

    std::vector<TestReport> uploadAll() const;
    TestReport uploadTest(const std::string& test_id, const std::string& simulation_path) const;

private:
    AttemptOutcome checkOnServer(const HttpClient& client, const std::string& test_id) const;

    UploadConfig config_;
};
