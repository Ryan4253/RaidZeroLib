#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Chassis/Chassis.hpp"
#include "RaidZeroLib/api/Runtime/Robot.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using rz::CompetitionMode;

/// Counts the ticks its loop has run.
class CountingComponent final : public rz::Component {
  public:
    CountingComponent() : Component("CountingComponent") {}
    int ticks = 0;
    rz::Task<> loop() override {
        for (;;) {
            co_await rz::sensorsReady();
            ++ticks;
        }
    }
};

class RecordingChassis final : public rz::Chassis<int> {
  public:
    RecordingChassis() : Chassis("RecordingChassis") {}
    std::vector<std::string> log;

  protected:
    void apply(const int& command) override { log.push_back(std::to_string(command)); }
    void stop() override { log.push_back("stop"); }
};

class RobotTest : public ::testing::Test {
  protected:
    /// Runs the robot alongside `script` until the script finishes.
    template <class Script>
    void runWith(rz::RobotConfig config, Script script) {
        auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::robot(std::move(config)), script()); };
        runtime.run(both());
    }

    rz::Task<> ticks(int count) {
        for (int i = 0; i < count; ++i) {
            co_await rz::nextTick();
        }
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
};

}  // namespace

TEST_F(RobotTest, ComponentLoopsRunThroughModeChanges) {
    CountingComponent counter;
    std::vector<std::string> modes;
    platform.setCompetitionMode(CompetitionMode::Autonomous);
    runWith({.components = {counter},
             .autonomous = [&]() -> rz::Task<> {
                 modes.push_back("autonomous");
                 co_await rz::suspendForever;
             },
             .driver = [&]() -> rz::Task<> {
                 modes.push_back("driver");
                 co_await rz::suspendForever;
             }},
            [&]() -> rz::Task<> {
                co_await ticks(5);
                platform.setCompetitionMode(CompetitionMode::Driver);
                co_await ticks(5);
            });
    EXPECT_EQ(modes, (std::vector<std::string>{"autonomous", "driver"}));
    EXPECT_EQ(counter.ticks, 10);  // never interrupted by the mode change
}

TEST_F(RobotTest, ComponentNotPassedToStartIsAnError) {
    CountingComponent listed;
    CountingComponent forgotten;
    EXPECT_THROW(runtime.run(rz::robot({.components = {listed}})), std::logic_error);
}

TEST_F(RobotTest, ComponentPassedTwiceIsAnError) {
    CountingComponent counter;
    EXPECT_THROW(runtime.run(rz::robot({.components = {counter, counter}})), std::logic_error);
}

TEST_F(RobotTest, NeverEndingActionInAModeStopsWithTheMode) {
    RecordingChassis chassis;
    platform.setCompetitionMode(CompetitionMode::Driver);
    runWith({.components = {chassis},
             .driver = [&]() -> rz::Task<> {
                 // like driver control: a command from the joystick every tick, never done
                 co_await chassis.run([]() -> std::optional<int> { return 5; });
             }},
            [&]() -> rz::Task<> {
                co_await ticks(2);
                platform.setCompetitionMode(CompetitionMode::Disabled);
                co_await ticks(2);
            });
    ASSERT_GE(chassis.log.size(), 2u);
    EXPECT_EQ(chassis.log.front(), "5");
    EXPECT_EQ(chassis.log.back(), "stop");
}
