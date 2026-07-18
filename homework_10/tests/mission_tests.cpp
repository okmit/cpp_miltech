#include "config/factories.h"
#include "drone_physics.h"
#include "mission_processor.h"

#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <thread>

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

const std::string data_dir = TEST_DATA_DIR;

TEST(Homework10, AnalyticalSolverProducesPositiveSolution)
{
    auto loader = createLoader(LoaderType::FILE);
    ASSERT_NE(loader, nullptr);

    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(loader->load(config_path));

    auto solver = createSolver(SolverType::ANALYTICAL);
    ASSERT_NE(solver, nullptr);

    const BallisticSolution solution =
        solver->solve(loader->getConfig(), loader->getAmmoParams());

    EXPECT_GT(solution.flight_time, 0.0f);
    EXPECT_GT(solution.horizontal_distance, 0.0f);
}

TEST(Homework10, TableSolverClampsOutsideAxisRange)
{
    auto solver = createSolver(SolverType::TABLE, data_dir + "/ballistic_table.txt");
    ASSERT_NE(solver, nullptr);

    DroneConfig low_config{};
    low_config.altitude = 10.0f;
    low_config.attack_speed = 0.5f;

    DroneConfig clamped_config{};
    clamped_config.altitude = 50.0f;
    clamped_config.attack_speed = 1.0f;

    AmmoParams ammo{};
    ammo.mass = 0.35f;
    ammo.drag = 0.004f;
    ammo.lift = 0.0f;

    const BallisticSolution low_solution = solver->solve(low_config, ammo);
    const BallisticSolution clamped_solution = solver->solve(clamped_config, ammo);

    EXPECT_FLOAT_EQ(low_solution.flight_time, clamped_solution.flight_time);
    EXPECT_FLOAT_EQ(low_solution.horizontal_distance, clamped_solution.horizontal_distance);
}

TEST(Homework10, TableSolverReturnsExactNodeValue)
{
    auto solver = createSolver(SolverType::TABLE, data_dir + "/ballistic_table.txt");
    ASSERT_NE(solver, nullptr);

    DroneConfig config{};
    config.altitude = 50.0f;
    config.attack_speed = 1.0f;

    AmmoParams ammo{};
    ammo.mass = 0.35f;
    ammo.drag = 0.004f;
    ammo.lift = 0.0f;

    const BallisticSolution solution = solver->solve(config, ammo);

    EXPECT_FLOAT_EQ(solution.flight_time, 3.5045080212366058f);
    EXPECT_FLOAT_EQ(solution.horizontal_distance, 2.8938155146905893f);
}

TEST(Homework10, CreateTableSolverFailsForMissingFile)
{
    auto solver = createSolver(SolverType::TABLE, data_dir + "/missing_ballistic_table.txt");
    EXPECT_EQ(solver, nullptr);
}

TEST(Homework10, MissionProcessorSimulatesAndWritesOutput)
{
    auto provider = createProvider(ProviderType::JSON, data_dir + "/targets.json");
    auto solver = createSolver(SolverType::TABLE, data_dir + "/ballistic_table.txt");
    auto loader = createLoader(LoaderType::FILE);
    DronePhysics physics;

    ASSERT_NE(provider, nullptr);
    ASSERT_NE(solver, nullptr);
    ASSERT_NE(loader, nullptr);

    provider->setSimClock(physics.simTimeClock());

    MissionProcessor mission(provider.get(), &physics, std::move(solver), std::move(loader));
    const std::string config_path = data_dir + "/config.json";
    ASSERT_TRUE(mission.init(config_path));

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

    ASSERT_TRUE(mission.targetHit());
    ASSERT_GT(mission.getStepCount(), 0);

    const SimStep& first_step = mission.getStep(0);
    const SimStep& last_step = mission.getStep(mission.getStepCount() - 1);

    EXPECT_GE(first_step.target_idx, 0);
    EXPECT_GE(last_step.target_idx, 0);
    EXPECT_FALSE(first_step.state.empty());
    EXPECT_FALSE(last_step.state.empty());
    EXPECT_GE(first_step.time_sec_since_start, 0.0f);

    const std::string output_path = data_dir + "/test_simulation.json";
    ASSERT_TRUE(mission.writeSimulation(output_path));

    std::ifstream input(output_path);
    ASSERT_TRUE(input.is_open());

    nlohmann::json payload = nlohmann::json::parse(input, nullptr, false);
    ASSERT_FALSE(payload.is_discarded());
    EXPECT_EQ(payload["totalSteps"].get<int>(), mission.getStepCount());
    ASSERT_TRUE(payload.contains("steps"));
    ASSERT_EQ(payload["steps"].size(), static_cast<std::size_t>(mission.getStepCount()));
    EXPECT_TRUE(payload["steps"][0].contains("timeSecSinceStart"));
    EXPECT_EQ(payload["steps"][0]["targetIndex"].get<int>(), first_step.target_idx);
    EXPECT_EQ(payload["steps"][0]["state"].get<std::string>(), first_step.state);
    EXPECT_EQ(payload["steps"].back()["targetIndex"].get<int>(), last_step.target_idx);
    EXPECT_EQ(payload["steps"].back()["state"].get<std::string>(), last_step.state);

    std::remove(output_path.c_str());
}
