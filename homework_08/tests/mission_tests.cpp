#include "config/factories.h"
#include "mission_processor.h"

#include <cstdio>
#include <fstream>
#include <string>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

const std::string data_dir = TEST_DATA_DIR;

TEST(Homework08, AnalyticalSolverHandlesZeroAltitude)
{
    IConfigLoader* loader = createLoader(LoaderType::FILE);
    ASSERT_NE(loader, nullptr);

    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(loader->load(config_path));

    IBallisticSolver* solver = createSolver(SolverType::ANALYTICAL);
    ASSERT_NE(solver, nullptr);

    const BallisticSolution solution =
        solver->solve(loader->getConfig(), loader->getAmmoParams());

    EXPECT_NEAR(solution.flight_time, 5.749755859375f, 1e-6f);
    EXPECT_NEAR(solution.horizontal_distance, 37.110210418701172f, 1e-5f);

    delete solver;
    delete loader;
}

TEST(Homework08, MissionProcessorSimulatesAndWritesOutput)
{
    ITargetProvider* provider = createProvider(ProviderType::JSON, data_dir + "/targets.json");
    IBallisticSolver* solver = createSolver(SolverType::ANALYTICAL);
    IConfigLoader* loader = createLoader(LoaderType::FILE);

    ASSERT_NE(provider, nullptr);
    ASSERT_NE(solver, nullptr);
    ASSERT_NE(loader, nullptr);

    MissionProcessor mission(provider, solver, loader);
    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(mission.init(config_path));

    const BallisticSolution expected_solution =
        solver->solve(loader->getConfig(), loader->getAmmoParams());

    while (mission.hasNext()) {
        mission.step();
    }

    ASSERT_TRUE(mission.targetHit());
    ASSERT_EQ(mission.getStepCount(), 113);
    ASSERT_GT(mission.getStepCount(), 0);

    const SimStep& first_step = mission.getStep(0);
    const SimStep& last_step = mission.getStep(mission.getStepCount() - 1);

    EXPECT_EQ(first_step.target_idx, 2);
    EXPECT_EQ(last_step.target_idx, 2);
    EXPECT_EQ(first_step.state, DroneState::STOPPED);
    EXPECT_EQ(last_step.state, DroneState::MOVING);
    EXPECT_NEAR(mission.getStep(0).aim_point.x,
                loader->getConfig().start_pos.x + expected_solution.horizontal_distance,
                1e-5f);
    EXPECT_FLOAT_EQ(mission.getStep(0).aim_point.y, loader->getConfig().start_pos.y);

    const std::string output_path = data_dir + "/test_simulation.json";
    ASSERT_TRUE(mission.writeSimulation(output_path));

    std::ifstream input(output_path);
    ASSERT_TRUE(input.is_open());

    nlohmann::json payload = nlohmann::json::parse(input, nullptr, false);
    ASSERT_FALSE(payload.is_discarded());
    EXPECT_EQ(payload["totalSteps"].get<int>(), mission.getStepCount());
    ASSERT_TRUE(payload.contains("steps"));
    ASSERT_EQ(payload["steps"].size(), static_cast<std::size_t>(mission.getStepCount()));
    EXPECT_EQ(payload["steps"][0]["targetIndex"].get<int>(), first_step.target_idx);
    EXPECT_EQ(payload["steps"][0]["state"].get<int>(), static_cast<int>(first_step.state));
    EXPECT_EQ(payload["steps"].back()["targetIndex"].get<int>(), last_step.target_idx);
    EXPECT_EQ(payload["steps"].back()["state"].get<int>(), static_cast<int>(last_step.state));

    std::remove(output_path.c_str());

    delete provider;
    delete solver;
    delete loader;
}
