#include "factories.hpp"
#include "mission_processor.hpp"

#include <cstdio>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

const std::string data_dir = TEST_DATA_DIR;

TEST(Homework07, AnalyticalSolverHandlesZeroAltitude)
{
    IConfigLoader* loader = createLoader(LoaderType::FILE);
    ASSERT_NE(loader, nullptr);

    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(loader->load(config_path.c_str()));

    IBallisticSolver* solver = createSolver(SolverType::ANALYTICAL);
    ASSERT_NE(solver, nullptr);

    const BallisticSolution solution =
        solver->solve(loader->getConfig(), loader->getAmmoParams());

    EXPECT_NEAR(solution.flight_time, 0.000995636f, 1e-7f);
    EXPECT_NEAR(solution.horizontal_distance, 0.009955369f, 1e-7f);

    delete solver;
    delete loader;
}

TEST(Homework07, MissionProcessorSimulatesAndWritesOutput)
{
    ITargetProvider* provider =
        createProvider(ProviderType::JSON, (data_dir + "/targets.json").c_str());
    IBallisticSolver* solver = createSolver(SolverType::ANALYTICAL);
    IConfigLoader* loader = createLoader(LoaderType::FILE);

    ASSERT_NE(provider, nullptr);
    ASSERT_NE(solver, nullptr);
    ASSERT_NE(loader, nullptr);

    MissionProcessor mission(provider, solver, loader);
    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(mission.init(config_path.c_str()));

    const BallisticSolution expected_solution =
        solver->solve(loader->getConfig(), loader->getAmmoParams());

    while (mission.hasNext()) {
        mission.step();
    }

    ASSERT_TRUE(mission.targetHit());
    ASSERT_EQ(mission.getStepCount(), 1);
    EXPECT_EQ(mission.getStep(0).target_idx, 0);
    EXPECT_NEAR(mission.getStep(0).aim_point.x,
                expected_solution.horizontal_distance,
                1e-7f);
    EXPECT_FLOAT_EQ(mission.getStep(0).aim_point.y, 0.0f);

    const std::string output_path = data_dir + "/test_simulation.json";
    ASSERT_TRUE(mission.writeSimulation(output_path.c_str()));

    std::ifstream input(output_path);
    ASSERT_TRUE(input.is_open());

    nlohmann::json payload = nlohmann::json::parse(input, nullptr, false);
    ASSERT_FALSE(payload.is_discarded());
    EXPECT_EQ(payload["totalSteps"].get<int>(), 1);
    ASSERT_TRUE(payload.contains("steps"));
    ASSERT_EQ(payload["steps"].size(), 1U);
    EXPECT_EQ(payload["steps"][0]["targetIndex"].get<int>(), 0);

    std::remove(output_path.c_str());

    delete provider;
    delete solver;
    delete loader;
}
