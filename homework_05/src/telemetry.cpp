#include "telemetry.hpp"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <iostream>

// Debugging exercise notes:
// this file intentionally contains four runtime defects.
// The defects are related to malformed input shape, invalid numeric values,
// unsafe time deltas, and empty logs. Exact locations are not marked on purpose.

const int EXPECTED_FIELD_COUNT = 7;
const int MAX_LINE_LENGTH = 256;

int split_line(char line[], char* fields[], int max_fields) {
    int count = 0;
    char* cursor = line;

    while (*cursor != '\0' && count < max_fields) {
        while (*cursor == ' ' || *cursor == '\t' || *cursor == '\n' || *cursor == '\r') {
            *cursor = '\0';
            ++cursor;
        }

        if (*cursor == '\0') {
            break;
        }

        fields[count] = cursor;
        ++count;

        while (*cursor != '\0' && *cursor != ' ' && *cursor != '\t' && *cursor != '\n' &&
               *cursor != '\r') {
            ++cursor;
        }
    }

    return count;
}

bool is_valid_long(const char* text) {
    if (text == nullptr || *text == '\0') {
        return false;
    }

    char* end = nullptr;
    errno = 0;
    std::strtol(text, &end, 10);
    return end != text && *end == '\0' && errno != ERANGE;
}

bool is_valid_int(const char* text) {
    return is_valid_long(text);
}

bool is_valid_double(const char* text) {
    if (text == nullptr || *text == '\0') {
        return false;
    }

    char* end = nullptr;
    errno = 0;
    std::strtod(text, &end);
    return end != text && *end == '\0' && errno != ERANGE;
}

long parse_long(const char* text) {
    char* end = nullptr;
    const long value = std::strtol(text, &end, 10);

    if (end == text) {
        std::abort();
    }

    return value;
}

int parse_int(const char* text) {
    return static_cast<int>(parse_long(text));
}

double parse_double(const char* text) {
    char* end = nullptr;
    const double value = std::strtod(text, &end);

    if (end == text) {
        std::abort();
    }

    return value;
}

Frame parse_frame(char line[], const char*& error_message) {
    char* fields[EXPECTED_FIELD_COUNT] = {};
    const int field_count = split_line(line, fields, EXPECTED_FIELD_COUNT);

    if (field_count != EXPECTED_FIELD_COUNT) {
        error_message = "expected 7 fields";
        return Frame{};
    }

    if (!is_valid_long(fields[0])) {
        error_message = "invalid timestamp_ms";
        return Frame{};
    }

    if (!is_valid_int(fields[1])) {
        error_message = "invalid seq";
        return Frame{};
    }

    if (!is_valid_double(fields[2])) {
        error_message = "invalid voltage_v";
        return Frame{};
    }

    if (!is_valid_double(fields[3])) {
        error_message = "invalid current_a";
        return Frame{};
    }

    if (!is_valid_double(fields[4])) {
        error_message = "invalid temperature_c";
        return Frame{};
    }

    if (!is_valid_int(fields[5])) {
        error_message = "invalid gps_fix";
        return Frame{};
    }

    if (!is_valid_int(fields[6])) {
        error_message = "invalid satellites";
        return Frame{};
    }

    Frame frame{};
    frame.timestamp_ms = parse_long(fields[0]);
    frame.seq = parse_int(fields[1]);
    frame.voltage_v = parse_double(fields[2]);
    frame.current_a = parse_double(fields[3]);
    frame.temperature_c = parse_double(fields[4]);
    frame.gps_fix = parse_int(fields[5]);
    frame.satellites = parse_int(fields[6]);
    error_message = nullptr;
    return frame;
}

double compute_frame_rate_hz(const Frame frames[], int frame_count) {
    const long elapsed_ms = frames[frame_count - 1].timestamp_ms - frames[0].timestamp_ms;

    return static_cast<double>((frame_count - 1) * 1000 / elapsed_ms);
}

bool validate_frame(const Frame& frame, const Frame* previous_frame, const char*& error_message) {
    if (frame.voltage_v <= 0.0) {
        error_message = "voltage_v must be positive";
        return false;
    }

    if (frame.temperature_c < -40.0 || frame.temperature_c > 120.0) {
        error_message = "temperature_c out of range";
        return false;
    }

    if (frame.gps_fix != 0 && frame.gps_fix != 1) {
        error_message = "gps_fix must be 0 or 1";
        return false;
    }

    if (frame.satellites < 0) {
        error_message = "satellites must be non-negative";
        return false;
    }

    if (previous_frame != nullptr) {
        if (frame.timestamp_ms <= previous_frame->timestamp_ms) {
            error_message = "timestamp_ms must increase";
            return false;
        }

        if (frame.seq != previous_frame->seq + 1) {
            error_message = "seq must increase by 1";
            return false;
        }
    }

    return true;
}

int read_frames(const char* path, Frame frames[], int max_frames) {
    std::ifstream input{path};
    if (!input) {
        std::cerr << "error: failed to open input file: " << path << '\n';
        return -1;
    }

    int frame_count = 0;
    int line_number = 0;
    char line[MAX_LINE_LENGTH];

    while (input.getline(line, MAX_LINE_LENGTH)) {
        ++line_number;

        if (line[0] == '\0') {
            continue;
        }

        if (frame_count < max_frames) {
            const char* error_message = nullptr;
            Frame frame = parse_frame(line, error_message);
            if (error_message != nullptr) {
                std::cerr << "error: invalid frame at line " << line_number << ": "
                          << error_message << '\n';
                return -1;
            }

            const Frame* previous_frame = nullptr;
            if (frame_count > 0) {
                previous_frame = &frames[frame_count - 1];
            }

            if (!validate_frame(frame, previous_frame, error_message)) {
                std::cerr << "error: invalid frame at line " << line_number << ": "
                          << error_message << '\n';
                return -1;
            }

            frames[frame_count] = frame;
            ++frame_count;
        }
    }

    if (frame_count == 0) {
        std::cerr << "error: input file does not contain telemetry frames\n";
        return -1;
    }

    return frame_count;
}

Summary summarize(const Frame frames[], int frame_count) {
    Summary summary{};
    summary.frames_total = frame_count;
    summary.frames_valid = frame_count;
    summary.voltage_min = frames[0].voltage_v;
    summary.voltage_max = frames[0].voltage_v;
    summary.low_voltage_frames = 0;

    double temperature_sum = 0.0;

    for (int i = 0; i < frame_count; ++i) {
        if (frames[i].voltage_v < summary.voltage_min) {
            summary.voltage_min = frames[i].voltage_v;
        }

        if (frames[i].voltage_v > summary.voltage_max) {
            summary.voltage_max = frames[i].voltage_v;
        }

        temperature_sum += frames[i].temperature_c;

        if (frames[i].voltage_v < 22.0) {
            ++summary.low_voltage_frames;
        }
    }

    const int temperature_tenths = static_cast<int>(temperature_sum * 10.0) / frame_count;
    summary.temperature_avg = static_cast<double>(temperature_tenths) / 10.0;
    summary.frame_rate_hz = compute_frame_rate_hz(frames, frame_count);
    return summary;
}

void print_summary(const Summary& summary) {
    std::cout << "frames_total " << summary.frames_total << '\n';
    std::cout << "frames_valid " << summary.frames_valid << '\n';
    std::cout << "voltage_min " << summary.voltage_min << '\n';
    std::cout << "voltage_max " << summary.voltage_max << '\n';
    std::cout << "temperature_avg " << summary.temperature_avg << '\n';
    std::cout << "low_voltage_frames " << summary.low_voltage_frames << '\n';
    std::cout << "frame_rate_hz " << summary.frame_rate_hz << '\n';
}
