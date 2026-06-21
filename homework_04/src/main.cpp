#define _USE_MATH_DEFINES
#include <cmath>
#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: ugv_odometry <input_path>\n";
        return 1;
    }

    double ticksPerRevolution = 1024.0;
    double wheelRadiusM = 0.3;
    double wheelbaseM = 1.0;
    double metersPerTick = 2.0 * M_PI * wheelRadiusM / ticksPerRevolution;

    std::ifstream input(argv[1]);
    if (!input) {
        std::cerr << "failed to open input file: " << argv[1] << '\n';
        return 1;
    }

    long prevFrontLeftTicks, prevFrontRightTicks, prevBackLeftTicks, prevBackRightTicks;
    long startTime;
    input >> startTime;
    input >> prevFrontLeftTicks;
    input >> prevFrontRightTicks;
    input >> prevBackLeftTicks;
    input >> prevBackRightTicks;

    if (!input) {
        if (input.eof()) {
            return 0;
        }

        std::cerr << "failed to read the first telemetry sample\n";
        return 1;
    }

    double positionX = 0.0;
    double positionY = 0.0;
    double headingTheta = 0.0;

    long timeMs, frontLeftTicks, frontRightTicks, backLeftTicks, backRightTicks;
    while (true) {
        input >> timeMs;
        input >> frontLeftTicks;
        input >> frontRightTicks;
        input >> backLeftTicks;
        input >> backRightTicks;

        if (!input) {
            break;
        }

        double leftTicks =
            ((frontLeftTicks - prevFrontLeftTicks) + (backLeftTicks - prevBackLeftTicks)) / 2.0;
        double rightTicks =
            ((frontRightTicks - prevFrontRightTicks) + (backRightTicks - prevBackRightTicks)) /
            2.0;

        double leftDistance = leftTicks * metersPerTick;
        double rightDistance = rightTicks * metersPerTick;
        double distanceStep = (leftDistance + rightDistance) / 2.0;
        double deltaTheta = (rightDistance - leftDistance) / wheelbaseM;

        positionX += distanceStep * std::cos(headingTheta + deltaTheta / 2.0);
        positionY += distanceStep * std::sin(headingTheta + deltaTheta / 2.0);
        headingTheta += deltaTheta;

        std::cout << timeMs << ' ' << positionX << ' ' << positionY << ' ' << headingTheta << '\n';

        prevFrontLeftTicks = frontLeftTicks;
        prevFrontRightTicks = frontRightTicks;
        prevBackLeftTicks = backLeftTicks;
        prevBackRightTicks = backRightTicks;
    }

    if (!input.eof()) {
        std::cerr << "failed to parse telemetry samples\n";
        return 1;
    }

    return 0;
}
