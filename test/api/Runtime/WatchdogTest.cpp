#include <gtest/gtest.h>

#include <string>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/api/Runtime/Watchdog.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

rz::Time at(double milliseconds) { return rz::Time{} + au::milli(au::seconds)(milliseconds); }

}  // namespace

TEST(WatchdogTest, NothingStallsBeforeTheFirstTick) {
    rz::Watchdog watchdog{au::milli(au::seconds)(100.0)};
    EXPECT_FALSE(watchdog.stalled(at(0)));
    EXPECT_FALSE(watchdog.stalled(at(5000)));  // a slow initialize() is not a stall
}

TEST(WatchdogTest, TickingNeverStalls) {
    rz::Watchdog watchdog{au::milli(au::seconds)(100.0)};
    for (int tick = 1; tick <= 50; ++tick) {
        watchdog.tickStarted();
        EXPECT_FALSE(watchdog.stalled(at(tick * 20.0)));
    }
}

TEST(WatchdogTest, StallsOnceNoTickStartsForTheTimeout) {
    rz::Watchdog watchdog{au::milli(au::seconds)(100.0)};
    watchdog.tickStarted();
    EXPECT_FALSE(watchdog.stalled(at(1000)));
    EXPECT_FALSE(watchdog.stalled(at(1099)));
    EXPECT_TRUE(watchdog.stalled(at(1100)));
}

TEST(WatchdogTest, ALateTickResetsTheTimer) {
    rz::Watchdog watchdog{au::milli(au::seconds)(100.0)};
    watchdog.tickStarted();
    EXPECT_FALSE(watchdog.stalled(at(1000)));
    EXPECT_FALSE(watchdog.stalled(at(1090)));
    watchdog.tickStarted();  // just in time
    EXPECT_FALSE(watchdog.stalled(at(1095)));
    EXPECT_FALSE(watchdog.stalled(at(1190)));
    EXPECT_TRUE(watchdog.stalled(at(1195)));
}

TEST(WatchdogTest, ZeroTimeoutDisablesIt) {
    rz::Watchdog watchdog{rz::Duration{}};
    watchdog.tickStarted();
    EXPECT_FALSE(watchdog.stalled(at(0)));
    EXPECT_FALSE(watchdog.stalled(at(100000)));
}

TEST(WatchdogTest, RuntimeReportsTicksAndWhereCoroutinesWereWaiting) {
    rz::Watchdog watchdog{au::milli(au::seconds)(100.0)};
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform, {.watchdog = &watchdog}};

    std::uint32_t tickLine = 0;
    std::uint32_t sleepLine = 0;
    std::source_location afterTick{};
    std::source_location afterSleep{};
    auto task = [&]() -> rz::Task<> {
        tickLine = __LINE__ + 1;
        co_await rz::estimatorsUpdated();
        afterTick = watchdog.lastResumed();
        sleepLine = __LINE__ + 1;
        co_await rz::sleepFor(au::milli(au::seconds)(20.0));
        afterSleep = watchdog.lastResumed();
    };
    runtime.run(task());

    EXPECT_EQ(afterTick.line(), tickLine);
    EXPECT_EQ(afterSleep.line(), sleepLine);
    EXPECT_NE(std::string(afterTick.file_name()).find("WatchdogTest.cpp"), std::string::npos);
    EXPECT_FALSE(watchdog.stalled(platform.now()));  // the runtime reported its ticks
}
