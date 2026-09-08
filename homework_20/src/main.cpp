#include "config/factories.h"
#include "config/uart_config_loader.h"
#include "drone_physics.h"
#include "guidance.h"
#include "mission_processor.h"
#include "uart.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    std::string uart_dev = "/tmp/ttyA";
    std::string output = "simulation.json";
    bool verbose = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--uart" && i + 1 < argc) {
            uart_dev = argv[++i];
        } else if (arg == "--output" && i + 1 < argc) {
            output = argv[++i];
        } else if (arg == "-v") {
            verbose = true;
        } else {
            std::cerr << "usage: " << argv[0] << " [--uart DEV] [--output FILE] [-v]\n";
            return 1;
        }
    }

#ifndef BALLISTIC_TABLE_PATH
#define BALLISTIC_TABLE_PATH "data/ballistic_table.txt"
#endif

    UartLink uart;
    if (!uart.open(uart_dev.c_str())) {
        std::cerr << "failed to open UART " << uart_dev << '\n';
        return 1;
    }

    auto provider = createProvider(ProviderType::UART);
    auto solver = createSolver(SolverType::TABLE, BALLISTIC_TABLE_PATH);
    auto loader = createLoader(LoaderType::UART);
    if (provider == nullptr || solver == nullptr || loader == nullptr) {
        return 1;
    }

    auto* uart_loader = dynamic_cast<UartConfigLoader*>(loader.get());
    if (uart_loader == nullptr) {
        return 1;
    }

    DronePhysics physics;
    physics.setUart(&uart);
    provider->setSimClock(physics.simTimeClock());

    MissionProcessor mission(provider.get(), &physics, std::move(solver), std::move(loader));

    const auto wait_until =
        std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while ((!uart_loader->isReady() || provider->getTargetCount() <= 0) &&
           std::chrono::steady_clock::now() < wait_until) {
        uart.poll([&](uint8_t type, const uint8_t* payload, uint8_t len) {
            if (type == dlink::PKT_AMMO && len >= sizeof(dlink::AmmoCfg)) {
                dlink::AmmoCfg cfg{};
                std::memcpy(&cfg, payload, sizeof(cfg));
                uart_loader->feedAmmo(cfg);
                provider->setTargetCount(cfg.nTargets);
            } else if (type == dlink::PKT_CONFIG && len >= sizeof(dlink::DroneCfg)) {
                dlink::DroneCfg cfg{};
                std::memcpy(&cfg, payload, sizeof(cfg));
                uart_loader->feedConfig(cfg);
            } else if (type == dlink::PKT_TELEMETRY && len >= sizeof(dlink::Telemetry)) {
                dlink::Telemetry telem{};
                std::memcpy(&telem, payload, sizeof(telem));
                uart_loader->feedTelemetry(telem);
                physics.feedTelemetry(telem);
            } else if (type == dlink::PKT_TARGET && len >= 9) {
                dlink::TargetPos tp{};
                std::memcpy(&tp, payload, std::min(len, static_cast<uint8_t>(sizeof(tp))));
                const float t = physics.getTelemetry().timeSecSinceStart;
                float hp = 100.0f;
                float hp_max = 100.0f;
                if (len >= sizeof(dlink::TargetPos)) {
                    hp = tp.health;
                    hp_max = tp.healthMax;
                }
                provider->feedTarget(tp.id, tp.x, tp.y, t, hp, hp_max);
            }
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    if (!uart_loader->isReady() || provider->getTargetCount() <= 0) {
        std::cerr << "timeout waiting for UART config\n";
        return 1;
    }

    if (!mission.init("")) {
        std::cerr << "mission init failed\n";
        return 1;
    }

    std::thread provider_thread(&ThreadSafeTargetProvider::run, provider.get());
    std::thread physics_thread(&DronePhysics::run, &physics);
    std::thread mission_thread(&MissionProcessor::run, &mission);

    while (!provider->isThreadReady() || !mission.isThreadReady() || !physics.isThreadReady()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    provider->start();
    physics.start();
    mission.start();

    auto last_rx = std::chrono::steady_clock::now();
    while (mission.isThreadReady()) {
        const int frames = uart.poll([&](uint8_t type, const uint8_t* payload, uint8_t len) {
            if (type == dlink::PKT_TELEMETRY && len >= sizeof(dlink::Telemetry)) {
                dlink::Telemetry telem{};
                std::memcpy(&telem, payload, sizeof(telem));
                physics.feedTelemetry(telem);
            } else if (type == dlink::PKT_TARGET && len >= 9) {
                dlink::TargetPos tp{};
                std::memcpy(&tp, payload, std::min(len, static_cast<uint8_t>(sizeof(tp))));
                const float t = physics.getTelemetry().timeSecSinceStart;
                float hp = -1.0f;
                float hp_max = 0.0f;
                if (len >= sizeof(dlink::TargetPos)) {
                    hp = tp.health;
                    hp_max = tp.healthMax;
                }
                provider->feedTarget(tp.id, tp.x, tp.y, t, hp, hp_max);
            } else if (type == dlink::PKT_RESULT && len >= 10) {
                dlink::Result result{};
                std::memcpy(&result, payload, std::min(len, static_cast<uint8_t>(sizeof(result))));
                mission.feedResult(result);
                std::cout << (result.hit ? "HIT" : "MISS") << " target=" << int(result.targetId)
                          << " miss=" << result.miss_m << "m damage=" << result.damage
                          << " hp=" << result.healthLeft << '\n';
            }
        });
        if (frames > 0) {
            last_rx = std::chrono::steady_clock::now();
        } else if (std::chrono::steady_clock::now() - last_rx > std::chrono::seconds(20)) {
            std::cerr << "UART silent, stop\n";
            mission.stop();
            break;
        }

        dlink::DropEvent drop{};
        if (mission.consumeDropRequest(drop)) {
            uart.send(dlink::PKT_DROP, &drop, sizeof(drop));
            if (verbose) {
                std::cerr << "drop target=" << int(drop.targetId) << '\n';
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    mission.stop();
    physics.stop();
    provider->stop();
    mission_thread.join();
    physics_thread.join();
    provider_thread.join();

    if (!mission.writeSimulation(output)) {
        std::cerr << "failed to write " << output << '\n';
        return 1;
    }

    std::cout << "ammo used " << mission.drops().size() << "/" << kMaxDrops << " -> " << output
              << '\n';
    return 0;
}
