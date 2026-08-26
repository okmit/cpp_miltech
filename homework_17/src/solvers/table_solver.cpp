#include "solvers/table_solver.h"

#include <algorithm>
#include <fstream>

bool TableSolver::load(const std::string& path)
{
    std::ifstream input(path);
    if (!input.is_open()) {
        return false;
    }

    int nz = 0;
    int nv = 0;
    int nm = 0;
    int nd = 0;
    int nl = 0;
    input >> nz >> nv >> nm >> nd >> nl;
    if (!input || nz <= 0 || nv <= 0 || nm <= 0 || nd <= 0 || nl <= 0) {
        return false;
    }

    axis_z0.resize(nz);
    axis_v0.resize(nv);
    axis_m.resize(nm);
    axis_d.resize(nd);
    axis_l.resize(nl);

    for (float& value : axis_z0) {
        input >> value;
    }
    for (float& value : axis_v0) {
        input >> value;
    }
    for (float& value : axis_m) {
        input >> value;
    }
    for (float& value : axis_d) {
        input >> value;
    }
    for (float& value : axis_l) {
        input >> value;
    }

    const std::size_t total =
        static_cast<std::size_t>(nz) * nv * nm * nd * nl;
    data.resize(total);

    for (Result& value : data) {
        input >> value.time >> value.horizontal_distance;
    }

    return static_cast<bool>(input);
}

BallisticSolution TableSolver::solve(const DroneConfig& config, const AmmoParams& ammo) const
{
    if (data.empty()) {
        return {};
    }

    const Result result = lookup(
        config.altitude, config.attack_speed, ammo.mass, ammo.drag, ammo.lift);
    return {result.time, result.horizontal_distance};
}

std::size_t TableSolver::index(int iz, int iv, int im, int id, int il) const
{
    return ((((static_cast<std::size_t>(iz) * axis_v0.size()) + static_cast<std::size_t>(iv)) *
              axis_m.size() +
              static_cast<std::size_t>(im)) *
                 axis_d.size() +
             static_cast<std::size_t>(id)) *
                axis_l.size() +
            static_cast<std::size_t>(il);
}

const TableSolver::Result& TableSolver::at(int iz, int iv, int im, int id, int il) const
{
    return data[index(iz, iv, im, id, il)];
}

TableSolver::Interp TableSolver::findInterp(float value, const std::vector<float>& axis) const
{
    if (axis.size() == 1) {
        return {0, 0.0f};
    }

    if (value <= axis.front()) {
        return {0, 0.0f};
    }

    if (value >= axis.back()) {
        return {static_cast<int>(axis.size()) - 2, 1.0f};
    }

    const auto it = std::lower_bound(axis.begin(), axis.end(), value);
    int lo = static_cast<int>(it - axis.begin()) - 1;
    if (lo < 0) {
        lo = 0;
    }

    const float left = axis[lo];
    const float right = axis[lo + 1];
    const float frac = (value - left) / (right - left);
    return {lo, frac};
}

TableSolver::Result TableSolver::lookup(float z0, float v0, float mass, float drag, float lift) const
{
    const Interp iz = findInterp(z0, axis_z0);
    const Interp iv = findInterp(v0, axis_v0);
    const Interp im = findInterp(mass, axis_m);
    const Interp id = findInterp(drag, axis_d);
    const Interp il = findInterp(lift, axis_l);

    Result values_l[16];
    for (int a = 0; a < 2; ++a) {
        for (int b = 0; b < 2; ++b) {
            for (int c = 0; c < 2; ++c) {
                for (int e = 0; e < 2; ++e) {
                    const Result& lo = at(iz.lo + a, iv.lo + b, im.lo + c, id.lo + e, il.lo);
                    const Result& hi = at(iz.lo + a, iv.lo + b, im.lo + c, id.lo + e, il.lo + 1);
                    values_l[a * 8 + b * 4 + c * 2 + e] = lerp(lo, hi, il.frac);
                }
            }
        }
    }

    Result values_d[8];
    for (int a = 0; a < 2; ++a) {
        for (int b = 0; b < 2; ++b) {
            for (int c = 0; c < 2; ++c) {
                values_d[a * 4 + b * 2 + c] =
                    lerp(values_l[a * 8 + b * 4 + c * 2], values_l[a * 8 + b * 4 + c * 2 + 1], id.frac);
            }
        }
    }

    Result values_m[4];
    for (int a = 0; a < 2; ++a) {
        for (int b = 0; b < 2; ++b) {
            values_m[a * 2 + b] = lerp(values_d[a * 4 + b * 2], values_d[a * 4 + b * 2 + 1], im.frac);
        }
    }

    Result values_v[2];
    for (int a = 0; a < 2; ++a) {
        values_v[a] = lerp(values_m[a * 2], values_m[a * 2 + 1], iv.frac);
    }

    return lerp(values_v[0], values_v[1], iz.frac);
}

TableSolver::Result TableSolver::lerp(const Result& a, const Result& b, float t)
{
    return {
        a.time + (b.time - a.time) * t,
        a.horizontal_distance + (b.horizontal_distance - a.horizontal_distance) * t,
    };
}
