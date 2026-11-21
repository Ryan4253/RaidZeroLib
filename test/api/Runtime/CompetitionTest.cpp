#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "RaidZeroLib/api/Runtime/Competition.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using rz::CompetitionMode;

class CompetitionTest : public ::testing::Test {
  protected:
    /// Runs the supervisor alongside `script`, which changes modes; stops when the script finishes.
    template <class Script>
    void runWith(rz::CompetitionModes modes, Script script) {
        auto supervised = [&]() -> rz::Task<> { co_await rz::anyOf(rz::competition(std::move(modes)), script()); };
        rz::run(runtime, supervised());
    }

    rz::Task<> ticks(int count) {
        for (int i = 0; i < count; ++i) {
            co_await rz::nextTick();
        }
    }

    /// Records when a mode starts, and when it ends (normally or by cancellation).
    rz::Task<> recordingMode(std::string name, int lengthInTicks = 1000) {
        struct Recorder {
            std::vector<std::string>& log;
            std::string name;
            ~Recorder() { log.push_back(name + " end"); }
        } recorder{log, name};
        log.push_back(name + " start");
        co_await ticks(lengthInTicks);
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    std::vector<std::string> log;
};

}  // namespace

TEST_F(CompetitionTest, RunsTheCurrentModeAndCancelsItOnChange) {
    platform.setCompetitionMode(CompetitionMode::Autonomous);
    runWith({.autonomous = [&] { return recordingMode("autonomous"); },
             .driver = [&] { return recordingMode("driver"); },
             .disabled = [&] { return recordingMode("disabled"); }},
            [&]() -> rz::Task<> {
                co_await ticks(5);
                platform.setCompetitionMode(CompetitionMode::Disabled);
                co_await ticks(5);
                platform.setCompetitionMode(CompetitionMode::Driver);
                co_await ticks(5);
            });
    EXPECT_EQ(log, (std::vector<std::string>{"autonomous start", "autonomous end", "disabled start", "disabled end",
                                             "driver start", "driver end"}));
}

TEST_F(CompetitionTest, ModeThatFinishesEarlyIsNotRestarted) {
    platform.setCompetitionMode(CompetitionMode::Autonomous);
    runWith({.autonomous = [&] { return recordingMode("autonomous", 2); }},
            [&]() -> rz::Task<> { co_await ticks(20); });
    EXPECT_EQ(log, (std::vector<std::string>{"autonomous start", "autonomous end"}));
}

TEST_F(CompetitionTest, ReenteringAModeStartsItFresh) {
    platform.setCompetitionMode(CompetitionMode::Driver);
    runWith({.driver = [&] { return recordingMode("driver"); }}, [&]() -> rz::Task<> {
        co_await ticks(3);
        platform.setCompetitionMode(CompetitionMode::Disabled);
        co_await ticks(3);
        platform.setCompetitionMode(CompetitionMode::Driver);
        co_await ticks(3);
    });
    EXPECT_EQ(log, (std::vector<std::string>{"driver start", "driver end", "driver start", "driver end"}));
}

TEST_F(CompetitionTest, ChangeTakesEffectAtTheStartOfTheNextTick) {
    platform.setCompetitionMode(CompetitionMode::Autonomous);
    std::uint64_t autonomousEndedAt = 0;
    std::uint64_t driverStartedAt = 0;
    runWith({.autonomous = [&]() -> rz::Task<> {
                 struct OnEnd {
                     rz::Runtime& runtime;
                     std::uint64_t& at;
                     ~OnEnd() { at = runtime.tickCount(); }
                 } onEnd{runtime, autonomousEndedAt};
                 co_await ticks(1000);
             },
             .driver = [&]() -> rz::Task<> {
                 driverStartedAt = runtime.tickCount();
                 co_await ticks(1000);
             }},
            [&]() -> rz::Task<> {
                co_await ticks(3);  // during tick 3 (estimates stage)
                platform.setCompetitionMode(CompetitionMode::Driver);
                co_await ticks(2);
            });
    EXPECT_EQ(autonomousEndedAt, 4u);
    EXPECT_EQ(driverStartedAt, 4u);
}

TEST_F(CompetitionTest, EmptyModesAreAllowed) {
    platform.setCompetitionMode(CompetitionMode::Disabled);
    runWith({}, [&]() -> rz::Task<> {
        co_await ticks(2);
        platform.setCompetitionMode(CompetitionMode::Autonomous);
        co_await ticks(2);
    });
    SUCCEED();
}
