#include "net/result_uploader.h"

#include <iostream>
#include <string>

#ifndef DEFAULT_RESULTS_DIR
#define DEFAULT_RESULTS_DIR "data"
#endif

int main(int argc, char** argv)
{
    UploadConfig config;
    config.results_dir = DEFAULT_RESULTS_DIR;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--student-id" && i + 1 < argc) {
            config.student_id = argv[++i];
        } else if (arg == "--results-dir" && i + 1 < argc) {
            config.results_dir = argv[++i];
        } else {
            std::cerr << "usage: " << argv[0] << " [--student-id ID] [--results-dir DIR]\n";
            return 1;
        }
    }

    ResultUploader uploader(config);
    const std::vector<TestReport> reports = uploader.uploadAll();

    int failed = 0;
    std::cout << "test\tstatus\tattempts\tdetail\n";
    for (const TestReport& report : reports) {
        std::cout << report.test_id << '\t' << report.status << '\t' << report.attempts << '\t'
                  << report.detail << '\n';
        if (report.status == "FAIL") {
            ++failed;
        }
    }
    return failed == 0 ? 0 : 1;
}
