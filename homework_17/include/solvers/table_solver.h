#pragma once

#include "interfaces/mission_interfaces.h"
#include <cstddef>
#include <string>
#include <vector>

class TableSolver : public IBallisticSolver {
public:
    bool load(const std::string& path);

    BallisticSolution solve(const DroneConfig& config,
                            const AmmoParams& ammo) const override;

private:
    struct Result {
        float time = 0.0f;
        float horizontal_distance = 0.0f;
    };

    struct Interp {
        int lo = 0;
        float frac = 0.0f;
    };

    std::size_t index(int iz, int iv, int im, int id, int il) const;
    const Result& at(int iz, int iv, int im, int id, int il) const;
    Interp findInterp(float value, const std::vector<float>& axis) const;
    Result lookup(float z0, float v0, float mass, float drag, float lift) const;
    static Result lerp(const Result& a, const Result& b, float t);

    std::vector<float> axis_z0;
    std::vector<float> axis_v0;
    std::vector<float> axis_m;
    std::vector<float> axis_d;
    std::vector<float> axis_l;
    std::vector<Result> data;
};
