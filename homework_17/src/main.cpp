#include "config/factories.h"
#include "config/uart_config_loader.h"
#include "drone_link.h"
#include "drone_physics.h"
#include "gpio_out.h"
#include "mavlink_udp.h"
#include "mission_processor.h"
#include "uart.h"

#include <chrono>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    std::string uart_dev = "/tmp/ttyA";
    std::string gpiochip = "gpiochip1";
    unsigned start_line = 24;
    unsigned drop_line = 23;
    std::string output;
    std::string dest_host = "127.0.0.1";
    int dest_port = 14550;
    bool verbose = false;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--uart" && i + 1 < argc) {
            uart_dev = argv[++i];
        } else if (arg == "--gpiochip" && i + 1 < argc) {
            gpiochip = argv[++i];
        } else if (arg == "--start-line" && i + 1 < argc) {
            start_line = static_cast<unsigned>(std::stoul(argv[++i]));
        } else if (arg == "--drop-line" && i + 1 < argc) {
            drop_line = static_cast<unsigned>(std::stoul(argv[++i]));
        } else if (arg == "--output" && i + 1 < argc) {
            output = argv[++i];
        } else if (arg == "--dest" && i + 1 < argc) {
            std::string dest = argv[++i];
            auto p = dest.find(':');
            if (p != std::string::npos) {
                dest_host = dest.substr(0, p);
                dest_port = std::stoi(dest.substr(p + 1));
            }
        } else if (arg == "-v") {
            verbose = true;
        } else {
            std::cerr << "usage: " << argv[0]
                      << " [--dest HOST:PORT] [--uart DEV] [--gpiochip NAME] [--start-line N]"
                      << " [--drop-line N] [--output FILE] [-v]\n";
            return 1;
        }
    }

#ifndef BALLISTIC_TABLE_PATH
#define BALLISTIC_TABLE_PATH "data/ballistic_table.txt"
#endif
#ifndef DEFAULT_SIMULATION_PATH
#define DEFAULT_SIMULATION_PATH "data/simulation.json"
#endif
    if (output.empty()) {
        output = DEFAULT_SIMULATION_PATH;
    }

    MavlinkUdp mav;
    if (!mav.open(dest_host, (uint16_t)dest_port)) {
        std::cerr << "failed to open UDP: " << std::strerror(errno) << '\n';
        return 1;
    }

    UartLink uart;
    if (!uart.open(uart_dev.c_str())) {
        std::cerr << "failed to open UART: " << std::strerror(errno) << '\n';
        return 1;
    }

    GpioOut gpio;
    if (!gpio.open(gpiochip, start_line, drop_line)) {
        std::cerr << "failed to open GPIO\n";
        return 1;
    }
    if (!gpio.setStart(true)) {
        std::cerr << "failed to raise START\n";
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
    physics.setMavlink(&mav);
    provider->setSimClock(physics.simTimeClock());

    MissionProcessor mission(provider.get(), &physics, std::move(solver), std::move(loader));

    using clock = std::chrono::steady_clock;

    if (verbose) {
        std::cerr << "waiting for AMMO/CONFIG/TELEMETRY...\n";
    }

    dlink::Telemetry last_telem{};

    const auto wait_until = clock::now() + std::chrono::seconds(120);
    while ((!uart_loader->isReady() || provider->getTargetCount() <= 0) &&
           clock::now() < wait_until) {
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
                last_telem = telem;
            } else if (type == dlink::PKT_TARGET && len >= sizeof(dlink::TargetPos)) {
                dlink::TargetPos tp{};
                std::memcpy(&tp, payload, sizeof(tp));
                const float t = physics.getTelemetry().timeSecSinceStart;
                provider->feedTarget(tp.id, tp.x, tp.y, t);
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

    bool got_result = false;
    bool drop_sent = false;
    const auto t0 = clock::now();

    while (std::chrono::duration_cast<std::chrono::seconds>(clock::now() - t0).count() < 95) {
        uart.poll([&](uint8_t type, const uint8_t* payload, uint8_t len) {
            if (type == dlink::PKT_RESULT && len >= sizeof(dlink::Result)) {
                dlink::Result result{};
                std::memcpy(&result, payload, sizeof(result));
                std::cout << (result.hit ? "HIT" : "MISS") << " target=" << int(result.targetId)
                          << " miss=" << result.miss_m << "m\n";
                got_result = true;
                return;
            }

            if (type == dlink::PKT_TELEMETRY && len >= sizeof(dlink::Telemetry)) {
                dlink::Telemetry telem{};
                std::memcpy(&telem, payload, sizeof(telem));
                physics.feedTelemetry(telem);
                last_telem = telem;
            } else if (type == dlink::PKT_TARGET && len >= sizeof(dlink::TargetPos)) {
                dlink::TargetPos tp{};
                std::memcpy(&tp, payload, sizeof(tp));
                const float t = physics.getTelemetry().timeSecSinceStart;
                provider->feedTarget(tp.id, tp.x, tp.y, t);
            }
        });

        if (mission.targetHit() && !drop_sent) {
            physics.requestDrop(last_telem.x, last_telem.y, last_telem.z);
            drop_sent = true;
        }

        if (mission.targetHit() && !gpio.dropDone()) {
            gpio.dropPulse(100000);
        }

        if (got_result && (mav.dropAck() || mav.dropFail() || !drop_sent)) {
            break;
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

    if (verbose) {
        std::cerr << "wrote " << mission.getStepCount() << " steps to " << output << '\n';
    }

    return 0;
}
