#include "config/factories.h"
#include "mission_processor.h"

#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    if (argc < 2 || argc > 3) {
        std::cerr << "usage: " << argv[0] << " <data_dir> [output_path]\n";
        return 1;
    }

    const std::string data_dir = argv[1];
    const std::string config_path = data_dir + "/config.json";
    const std::string targets_path = data_dir + "/targets.json";
    const std::string output_path =
        argc == 3 ? argv[2] : data_dir + "/simulation.json";

    ITargetProvider* provider = createProvider(ProviderType::JSON, targets_path);
    IBallisticSolver* solver = createSolver(SolverType::ANALYTICAL);
    IConfigLoader* loader = createLoader(LoaderType::FILE);

    if (provider == nullptr || solver == nullptr || loader == nullptr) {
        delete provider;
        delete solver;
        delete loader;
        return 1;
    }

    MissionProcessor mission(provider, solver, loader);
    if (!mission.init(config_path)) {
        delete provider;
        delete solver;
        delete loader;
        return 1;
    }

    while (mission.hasNext()) {
        mission.step();
    }

    if (!mission.writeSimulation(output_path)) {
        std::cerr << "failed to write simulation to " << output_path << '\n';
        delete provider;
        delete solver;
        delete loader;
        return 1;
    }

    delete provider;
    delete solver;
    delete loader;
    return 0;
}
