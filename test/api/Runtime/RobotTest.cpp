#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Runtime/Robot.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationMotor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using rz::CompetitionMode;

/// Counts the ticks its loop has run.
class CountingComponent final : public rz::Component {
  public:
    CountingComponent() : Component("CountingComponent") {}
    int ticks = 0;

  private:
    rz::Task<> loop() override {
        for (;;) {
            co_await rz::sensorsUpdated();
            ++ticks;
        }
    }
};

/// Writes its name to `log` every tick at `sensorsUpdated`.
class LoggingEstimator final : public rz::Component {
  public:
    LoggingEstimator(std::string_view name, std::vector<std::string>& log) : Component(name), log(log) {}

  private:
    rz::Task<> loop() override {
        for (;;) {
            co_await rz::sensorsUpdated();
            log.emplace_back(name());
        }
    }
    std::vector<std::string>& log;
};

/// A device that writes "poll" to `log` every time it polls.
class LoggingDevice final : public rz::Device {
  public:
    LoggingDevice(std::uint8_t port, std::vector<std::string>& log) : Device(port, "LoggingDevice"), log(log) {}

  private:
    bool poll() override {
        log.emplace_back("poll");
        return true;
    }
    std::vector<std::string>& log;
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
            co_await rz::estimatorsUpdated();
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
    runWith({.autonomous = [&]() -> rz::Task<> {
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

TEST_F(RobotTest, ComponentsInAStageRunInConstructionOrder) {
    std::vector<std::string> log;
    LoggingEstimator first{"first", log};
    LoggingEstimator second{"second", log};
    LoggingEstimator third{"third", log};
    runWith({}, [&]() -> rz::Task<> { co_await ticks(2); });
    EXPECT_EQ(log, (std::vector<std::string>{"first", "second", "third", "first", "second", "third"}));
}

TEST_F(RobotTest, DevicesPollBeforeEstimatorsWhateverTheConstructionOrder) {
    std::vector<std::string> log;
    LoggingEstimator estimator{"estimate", log};
    LoggingDevice device{1, log};  // constructed after the estimator, as if from another file
    runWith({}, [&]() -> rz::Task<> { co_await ticks(2); });
    // Connecting polls twice: once to detect the device, once more after configuring it.
    EXPECT_EQ(log, (std::vector<std::string>{"poll", "poll", "estimate", "poll", "estimate"}));
}

TEST_F(RobotTest, DuplicatePortsAreAnError) {
    std::vector<std::string> log;
    LoggingDevice a{1, log};
    LoggingDevice b{1, log};
    EXPECT_THROW(runtime.run(rz::robot({})), std::runtime_error);
}

TEST_F(RobotTest, NeverEndingMotionInAModeStopsWithTheMode) {
    rz::SimulationMotor left;
    rz::SimulationMotor right;
    rz::SkidSteerChassis chassis{left, right};
    double duringDriver = 0.0;
    platform.setCompetitionMode(CompetitionMode::Driver);
    runWith({.driver = [&]() -> rz::Task<> {
                // like driver control: drives every tick, never done
                rz::SkidSteerChassis::Lease drive = chassis.take();
                for (;;) {
                    drive.apply({.left = au::volts(5.0), .right = au::volts(5.0)});
                    co_await rz::estimatorsUpdated();
                }
            }},
            [&]() -> rz::Task<> {
                co_await ticks(2);
                duringDriver = left.appliedVoltage().in(au::volts);
                platform.setCompetitionMode(CompetitionMode::Disabled);
                co_await ticks(2);
            });
    EXPECT_DOUBLE_EQ(duringDriver, 5.0);
    EXPECT_DOUBLE_EQ(left.appliedVoltage().in(au::volts), 0.0);
    EXPECT_DOUBLE_EQ(right.appliedVoltage().in(au::volts), 0.0);
}
