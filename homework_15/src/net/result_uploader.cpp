#include "net/result_uploader.h"

#include <fstream>
#include <thread>

#include <nlohmann/json.hpp>

namespace {

const char* kTests[] = {"T01", "T02", "T03", "T04", "T05", "T06", "T07", "T08", "T09", "T10"};

bool readJsonFile(const std::string& path, nlohmann::json& out)
{
    std::ifstream input(path);
    if (!input.is_open()) {
        return false;
    }
    out = nlohmann::json::parse(input, nullptr, false);
    return !out.is_discarded();
}

}  // namespace

AttemptOutcome classifyTransport(IoStatus transport)
{
    if (transport == IoStatus::Ok) {
        return AttemptOutcome::Success;
    }
    return AttemptOutcome::Retryable;
}

AttemptOutcome classifyStatus(int status_code)
{
    if (status_code == 200 || status_code == 201) {
        return AttemptOutcome::Success;
    }
    if (status_code == 400 || status_code == 401) {
        return AttemptOutcome::Fatal;  // тіло криве або ключ — ще раз той самий запит не допоможе
    }
    return AttemptOutcome::Retryable;  // 503 і все інше дивне
}

ResultUploader::ResultUploader(UploadConfig config)
    : config_(std::move(config))
{
}

AttemptOutcome ResultUploader::checkOnServer(const HttpClient& client, const std::string& test_id) const
{
    const std::string path = "/api/dz12/results/" + test_id + "/" + config_.student_id;
    const std::vector<std::pair<std::string, std::string>> headers = {{"x-api-key", config_.api_key}};
    const HttpResult got = client.get(path, headers);
    if (got.transport != IoStatus::Ok) {
        return AttemptOutcome::Retryable;
    }
    if (got.status_code != 200) {
        return AttemptOutcome::Retryable;
    }

    const nlohmann::json payload = nlohmann::json::parse(got.body, nullptr, false);
    if (payload.is_discarded() || !payload.contains("found")) {
        return AttemptOutcome::Retryable;
    }
    return payload["found"].get<bool>() ? AttemptOutcome::Success : AttemptOutcome::Retryable;
}

TestReport ResultUploader::uploadTest(const std::string& test_id, const std::string& simulation_path) const
{
    TestReport report;
    report.test_id = test_id;
    report.status = "FAIL";

    nlohmann::json simulation;
    if (!readJsonFile(simulation_path, simulation)) {
        report.status = "SKIP";
        report.detail = "немає файлу";
        return report;
    }

    const nlohmann::json body = {
        {"studentId", config_.student_id},
        {"testId", test_id},
        {"simulation", simulation},
    };
    const std::string payload = body.dump();
    const std::vector<std::pair<std::string, std::string>> headers = {
        {"Content-Type", "application/json"},
        {"x-api-key", config_.api_key},
    };

    HttpClient client(config_.host, config_.port, config_.timeout);
    AttemptOutcome last = AttemptOutcome::Retryable;

    for (int attempt = 1; attempt <= config_.max_attempts; ++attempt) {
        report.attempts = attempt;

        const HttpResult posted = client.post("/api/dz12/results", headers, payload);
        if (posted.transport != IoStatus::Ok) {
            last = AttemptOutcome::Retryable;
            report.detail = "таймаут/мережа";
        } else {
            last = classifyStatus(posted.status_code);
            report.detail = "HTTP " + std::to_string(posted.status_code);
            if (last == AttemptOutcome::Success) {
                last = checkOnServer(client, test_id);
                report.detail = (last == AttemptOutcome::Success) ? "ok" : "POST ок, GET не знайшов";
            }
        }

        if (last != AttemptOutcome::Retryable) {
            break;
        }
        if (attempt < config_.max_attempts) {
            std::this_thread::sleep_for(config_.retry_pause);
        }
    }

    report.status = (last == AttemptOutcome::Success) ? "OK" : "FAIL";
    return report;
}

std::vector<TestReport> ResultUploader::uploadAll() const
{
    std::vector<TestReport> reports;
    for (const char* test_id : kTests) {
        const std::string path = config_.results_dir + "/" + test_id + "/simulation.json";
        reports.push_back(uploadTest(test_id, path));
    }
    return reports;
}
