#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Chassis/Chassis.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

/// Records what it was told to do each tick: a command, or "stop".
class RecordingChassis final : public rz::Chassis<int> {
  public:
    RecordingChassis() : Chassis("RecordingChassis") {}
    std::vector<std::string> log;

  protected:
    void apply(const int& command) override { log.push_back(std::to_string(command)); }
    void stop() override { log.push_back("stop"); }
};

/// Commands 1, 2, …, `count`, one per tick, then finishes with `result`.
rz::Action<int> countTo(int count) {
    return [next = 1, count]() mutable -> std::optional<int> {
        if (next > count) {
            return std::nullopt;
        }
        return next++;
    };
}

/// Commands 1, 2, 3, … forever: never done by itself.
rz::Action<int> countForever() {
    return [next = 1]() mutable -> std::optional<int> { return next++; };
}

class ChassisTest : public ::testing::Test {
  protected:
    /// Runs the chassis alongside `script` until the script finishes.
    template <class Script>
    void runWith(Script script) {
        auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::Component::runAll(), script()); };
        runtime.run(both());
    }

    rz::Task<> ticks(int count) {
        for (int i = 0; i < count; ++i) {
            co_await rz::estimatorsUpdated();
        }
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    RecordingChassis chassis;
};

}  // namespace

TEST_F(ChassisTest, StepsTheActionOncePerTickUntilDone) {
    bool returned = false;
    runWith([&]() -> rz::Task<> {
        co_await chassis.run(countTo(3));
        returned = true;
        co_await ticks(1);
    });
    EXPECT_TRUE(returned);
    // ticks 1-3 step the action; tick 4 it finishes (last command held); tick 5 stops
    EXPECT_EQ(chassis.log, (std::vector<std::string>{"1", "2", "3", "stop"}));
}

TEST_F(ChassisTest, SecondActionWhileBusyThrows) {
    auto conflicting = [&]() -> rz::Task<> { co_await rz::allOf(chassis.run(countTo(2)), chassis.run(countTo(5))); };
    EXPECT_THROW(runWith(conflicting), std::logic_error);
    EXPECT_FALSE(chassis.busy());  // the first action was cancelled along with everything else
}

TEST_F(ChassisTest, ExternalConditionEndsAnActionThatNeverFinishes) {
    bool ballInPlace = false;
    runWith([&]() -> rz::Task<> {
        auto loadBall = [&]() -> rz::Task<> {
            co_await ticks(3);
            ballInPlace = true;  // e.g. a sensor sees the game piece
        };
        co_await rz::allOf(loadBall(), rz::anyOf(chassis.run(countForever()), rz::until([&] { return ballInPlace; })));
        co_await ticks(1);
    });
    EXPECT_FALSE(chassis.busy());
    EXPECT_EQ(chassis.log.back(), "stop");  // back to stopped once the condition stopped it
}

TEST_F(ChassisTest, CancellingTheCallerStopsTheAction) {
    runWith([&]() -> rz::Task<> {
        co_await rz::anyOf(chassis.run(countTo(1000)), rz::sleepFor(au::milli(au::seconds)(25.0)));
        EXPECT_FALSE(chassis.busy());
        co_await ticks(2);
    });
    // ticks at 0, 10, 20 ms step the action; the 25 ms timer cancels it at the 30 ms tick
    EXPECT_EQ(chassis.log, (std::vector<std::string>{"1", "2", "3", "stop", "stop"}));
}

TEST_F(ChassisTest, NextActionCanStartRightAfterOneFinishes) {
    runWith([&]() -> rz::Task<> {
        co_await chassis.run(countTo(1));
        co_await chassis.run(countTo(2));
        co_await ticks(1);
    });
    // the first action finishes on tick 2 (last command held, no stop); the second takes over on tick 3
    EXPECT_EQ(chassis.log, (std::vector<std::string>{"1", "1", "2", "stop"}));
}
