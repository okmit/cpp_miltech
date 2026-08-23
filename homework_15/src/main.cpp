#include "config/factories.h"
#include "drone_physics.h"
#include "mission_processor.h"

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv)
{
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: " << argv[0] << " <data_dir> [output_path]\n";
        return 1;
    }

    const std::string data_dir = argv[1];
    const std::string config_path = data_dir + "/config.json";
    const std::string targets_path = data_dir + "/targets.json";
    const std::string table_path = data_dir + "/ballistic_table.txt";
    const std::string output_path =
        argc == 3 ? argv[2] : data_dir + "/simulation.json";

    auto provider = createProvider(ProviderType::JSON, targets_path);
    auto solver = createSolver(SolverType::TABLE, table_path);
    auto loader = createLoader(LoaderType::FILE);
    DronePhysics physics;

    if (provider == nullptr || solver == nullptr || loader == nullptr) {
        return 1;
    }

    provider->setSimClock(physics.simTimeClock());

    MissionProcessor mission(provider.get(), &physics, std::move(solver), std::move(loader));
    if (!mission.init(config_path)) {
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

    mission_thread.join();

    physics.stop();
    provider->stop();

    provider_thread.join();
    physics_thread.join();

    if (!mission.writeSimulation(output_path)) {
        std::cerr << "failed to write simulation to " << output_path << '\n';
        return 1;
    }

    return 0;
}
