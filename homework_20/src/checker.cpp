#include "guidance.h"
#include "solvers/analytical_solver.h"
#include "uart.h"

#include <cstdio>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

namespace {

struct TargetState {
    std::vector<Coord> path;
    float health = 100.0f;
    float health_max = 100.0f;
};

Coord lerp_path(const std::vector<Coord>& path, float time, float step)
{
    if (path.empty() || step <= 0.0f) {
        return {};
    }
    const float scaled = time / step;
    int node = static_cast<int>(std::floor(scaled)) % static_cast<int>(path.size());
    if (node < 0) {
        node += static_cast<int>(path.size());
    }
    const int next = (node + 1) % static_cast<int>(path.size());
    const float frac = scaled - std::floor(scaled);
    const Coord a = path[node];
    const Coord b = path[next];
    return {a.x + (b.x - a.x) * frac, a.y + (b.y - a.y) * frac};
}

float dist(Coord a, Coord b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3) {
        std::cerr << "usage: " << argv[0] << " <data_dir> <uart>\n";
        return 1;
    }

    const std::string data_dir = argv[1];
    const char* uart_dev = argv[2];

    nlohmann::json config_json;
    nlohmann::json targets_json;
    nlohmann::json ammo_json;
    {
        std::ifstream cf(data_dir + "/config.json");
        std::ifstream tf(data_dir + "/targets.json");
        std::ifstream af(data_dir + "/ammo.json");
        if (!cf || !tf || !af) {
            std::cerr << "cannot open config/targets/ammo in " << data_dir << '\n';
            return 1;
        }
        cf >> config_json;
        tf >> targets_json;
        af >> ammo_json;
    }

    const auto& drone_json = config_json["drone"];
    DroneConfig drone_cfg{};
    drone_cfg.start_pos.x = drone_json["position"]["x"].get<float>();
    drone_cfg.start_pos.y = drone_json["position"]["y"].get<float>();
    drone_cfg.altitude = drone_json["altitude"].get<float>();
    drone_cfg.initial_dir = drone_json["initialDirection"].get<float>();
    drone_cfg.attack_speed = drone_json["attackSpeed"].get<float>();
    drone_cfg.accel_path = drone_json["accelerationPath"].get<float>();
    drone_cfg.angular_speed = drone_json["angularSpeed"].get<float>();
    drone_cfg.turn_threshold = drone_json["turnThreshold"].get<float>();
    drone_cfg.sim_time_step = config_json["simulation"]["timeStep"].get<float>();
    drone_cfg.hit_radius = config_json["simulation"]["hitRadius"].get<float>();
    drone_cfg.time_scale = config_json["simulation"].value("timeScale", 10.0f);
    drone_cfg.array_time_step = config_json["targetArrayTimeStep"].get<float>();
    drone_cfg.ammo_name = config_json["ammo"].get<std::string>();

    AmmoParams ammo{};
    for (const auto& item : ammo_json) {
        if (item["name"].get<std::string>() == drone_cfg.ammo_name) {
            ammo.name = drone_cfg.ammo_name;
            ammo.mass = item["mass"].get<float>();
            ammo.drag = item["drag"].get<float>();
            ammo.lift = item["lift"].get<float>();
            break;
        }
    }
    if (ammo.mass <= 0.0f) {
        std::cerr << "unknown ammo " << drone_cfg.ammo_name << '\n';
        return 1;
    }

    std::vector<TargetState> targets;
    for (const auto& t : targets_json["targets"]) {
        TargetState ts;
        ts.health = t.value("health", 100.0f);
        ts.health_max = ts.health;
        for (const auto& p : t["positions"]) {
            ts.path.push_back({p["x"].get<float>(), p["y"].get<float>()});
        }
        targets.push_back(std::move(ts));
    }
    if (targets.empty()) {
        std::cerr << "no targets\n";
        return 1;
    }

    AnalyticalSolver solver;
    const BallisticSolution ball = solver.solve(drone_cfg, ammo);

    UartLink uart;
    if (!uart.open(uart_dev)) {
        std::cerr << "cannot open " << uart_dev << '\n';
        return 1;
    }

    dlink::AmmoCfg ammo_pkt{};
    std::snprintf(ammo_pkt.name, sizeof(ammo_pkt.name), "%s", ammo.name.c_str());
    ammo_pkt.mass = ammo.mass;
    ammo_pkt.drag = ammo.drag;
    ammo_pkt.lift = ammo.lift;
    ammo_pkt.hitRadius = drone_cfg.hit_radius;
    ammo_pkt.nTargets = static_cast<uint8_t>(targets.size());

    dlink::DroneCfg cfg_pkt{};
    cfg_pkt.attackSpeed = drone_cfg.attack_speed;
    cfg_pkt.accelerationPath = drone_cfg.accel_path;
    cfg_pkt.angularSpeed = drone_cfg.angular_speed;
    cfg_pkt.turnThreshold = drone_cfg.turn_threshold;
    cfg_pkt.timeStep = drone_cfg.sim_time_step;
    cfg_pkt.timeScale = drone_cfg.time_scale;

    auto send_handshake = [&]() {
        uart.send(dlink::PKT_AMMO, &ammo_pkt, sizeof(ammo_pkt));
        uart.send(dlink::PKT_CONFIG, &cfg_pkt, sizeof(cfg_pkt));
    };
    send_handshake();

    float x = drone_cfg.start_pos.x;
    float y = drone_cfg.start_pos.y;
    float dir = drone_cfg.initial_dir;
    float speed = 0.0f;
    uint8_t state = 0;
    float time_sec = 0.0f;
    dlink::Control last_ctrl{};
    int drops = 0;
    float last_drop_time = -100.0f;
    const float accel = (drone_cfg.attack_speed * drone_cfg.attack_speed) /
                        (2.0f * drone_cfg.accel_path);

    auto send_world = [&]() {
        dlink::Telemetry telem{};
        telem.t_ms = static_cast<uint32_t>(time_sec * 1000.0f);
        telem.x = x;
        telem.y = y;
        telem.z = drone_cfg.altitude;
        telem.vx = std::cos(dir) * speed;
        telem.vy = std::sin(dir) * speed;
        telem.speed = speed;
        telem.dir = dir;
        telem.state = state;
        uart.send(dlink::PKT_TELEMETRY, &telem, sizeof(telem));

        for (size_t i = 0; i < targets.size(); ++i) {
            const Coord p = lerp_path(targets[i].path, time_sec, drone_cfg.array_time_step);
            dlink::TargetPos tp{};
            tp.id = static_cast<uint8_t>(i);
            tp.x = p.x;
            tp.y = p.y;
            tp.health = targets[i].health;
            tp.healthMax = targets[i].health_max;
            uart.send(dlink::PKT_TARGET, &tp, sizeof(tp));
        }
    };

    send_world();

    const auto wall0 = std::chrono::steady_clock::now();
    bool drop_now = false;
    dlink::DropEvent drop_ev{};

    while (drops < kMaxDrops) {
        const auto wall = std::chrono::steady_clock::now();
        if (std::chrono::duration<float>(wall - wall0).count() > 180.0f) {
            std::cerr << "timeout\n";
            break;
        }

        uart.poll([&](uint8_t type, const uint8_t* payload, uint8_t len) {
            if (type == dlink::PKT_CONTROL && len >= sizeof(dlink::Control)) {
                std::memcpy(&last_ctrl, payload, sizeof(last_ctrl));
            } else if (type == dlink::PKT_DROP && len >= sizeof(dlink::DropEvent)) {
                std::memcpy(&drop_ev, payload, sizeof(drop_ev));
                drop_now = true;
            }
        });

        if (std::fabs(last_ctrl.turnRate) > 0.1f) {
            state = 1;
            speed = 0.0f;
            dir += last_ctrl.turnRate * drone_cfg.angular_speed * drone_cfg.sim_time_step;
        } else if (last_ctrl.accel > 0.5f) {
            state = 2;
            speed = std::min(drone_cfg.attack_speed, speed + accel * drone_cfg.sim_time_step);
        } else if (last_ctrl.accel < -0.5f) {
            state = 3;
            speed = std::max(0.0f, speed - accel * drone_cfg.sim_time_step);
        } else if (speed >= drone_cfg.attack_speed * 0.98f) {
            state = 4;
            speed = drone_cfg.attack_speed;
        } else if (speed <= 0.01f) {
            state = 0;
            speed = 0.0f;
        }

        if (state == 2 || state == 4) {
            x += std::cos(dir) * speed * drone_cfg.sim_time_step;
            y += std::sin(dir) * speed * drone_cfg.sim_time_step;
        }

        time_sec += drone_cfg.sim_time_step;

        if (drop_now && (time_sec - last_drop_time) >= kReloadSec) {
            drop_now = false;
            last_drop_time = time_sec;
            const int id = drop_ev.targetId;
            dlink::Result result{};
            result.targetId = drop_ev.targetId;
            result.drop_t_ms = static_cast<uint32_t>(time_sec * 1000.0f);
            if (id >= 0 && id < static_cast<int>(targets.size())) {
                const Coord actual =
                    lerp_path(targets[id].path, time_sec + ball.flight_time, drone_cfg.array_time_step);
                result.miss_m = dist({drop_ev.x, drop_ev.y}, actual);
                result.damage = dropDamage(result.miss_m, drone_cfg.hit_radius);
                targets[id].health = std::max(0.0f, targets[id].health - result.damage);
                result.healthLeft = targets[id].health;
                result.healthMax = targets[id].health_max;
                result.hit = result.damage > 0.0f ? 1 : 0;
                ++drops;
                std::cout << "RESULT target=" << id << " miss=" << result.miss_m
                          << " damage=" << result.damage << " hp=" << result.healthLeft << "/"
                          << result.healthMax
                          << (targetDown(result.healthLeft, result.healthMax) ? " DOWN" : "")
                          << '\n';
            }
            uart.send(dlink::PKT_RESULT, &result, sizeof(result));
        } else {
            drop_now = false;
        }

        send_world();
        if (time_sec < 8.0f) {
            send_handshake();
        }

        bool all_down = true;
        for (const TargetState& t : targets) {
            if (!targetDown(t.health, t.health_max)) {
                all_down = false;
                break;
            }
        }
        if (all_down) {
            std::cout << "all targets below 30% health\n";
            break;
        }

        const float scale = drone_cfg.time_scale > 0.0f ? drone_cfg.time_scale : 1.0f;
        std::this_thread::sleep_for(
            std::chrono::duration<float>(drone_cfg.sim_time_step / scale));
    }

    std::cout << "drops=" << drops << "/" << kMaxDrops << '\n';
    return 0;
}
