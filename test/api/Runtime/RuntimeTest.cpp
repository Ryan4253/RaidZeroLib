#include <gtest/gtest.h>

#include <stdexcept>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

constexpr double EPSILON = 1e-9;

double toMilliseconds(rz::Duration duration) { return duration.in(au::milli(au::seconds)); }

double toMilliseconds(rz::Time time) { return toMilliseconds(time - rz::Time{}); }

class RuntimeTest : public ::testing::Test {
  protected:
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
};

}  // namespace

TEST_F(RuntimeTest, ImmediateTaskReturnsWithoutTicking) {
    auto task = []() -> rz::Task<int> { co_return 42; };
    EXPECT_EQ(runtime.run(task()), 42);
    EXPECT_EQ(runtime.tickCount(), 0u);
}

TEST_F(RuntimeTest, NextTickAdvancesOneTickPerAwait) {
    std::vector<std::uint64_t> ticks;
    std::vector<double> times;
    auto task = [&]() -> rz::Task<> {
        for (int i = 0; i < 3; ++i) {
            co_await rz::estimatorsUpdated();
            ticks.push_back(runtime.tickCount());
            times.push_back(toMilliseconds(rz::now()));
        }
    };
    runtime.run(task());

    EXPECT_EQ(ticks, (std::vector<std::uint64_t>{1, 2, 3}));
    ASSERT_EQ(times.size(), 3u);
    EXPECT_NEAR(times[0], 0, EPSILON);
    EXPECT_NEAR(times[1], 10, EPSILON);
    EXPECT_NEAR(times[2], 20, EPSILON);
    EXPECT_NEAR(toMilliseconds(runtime.dt()), 10, EPSILON);
}

TEST_F(RuntimeTest, StagesRunInOrderWithinATick) {
    std::vector<std::string> log;
    auto device = [&]() -> rz::Task<> {
        for (int i = 0; i < 2; ++i) {
            co_await rz::tickStarted();
            log.push_back("poll" + std::to_string(runtime.tickCount()));
        }
    };
    auto estimator = [&]() -> rz::Task<> {
        for (int i = 0; i < 2; ++i) {
            co_await rz::sensorsUpdated();
            log.push_back("estimate" + std::to_string(runtime.tickCount()));
        }
    };
    auto mechanism = [&]() -> rz::Task<> {
        for (int i = 0; i < 2; ++i) {
            co_await rz::estimatorsUpdated();
            log.push_back("mechanism" + std::to_string(runtime.tickCount()));
        }
    };
    auto logger = [&]() -> rz::Task<> {
        for (int i = 0; i < 2; ++i) {
            co_await rz::componentsUpdated();
            log.push_back("log" + std::to_string(runtime.tickCount()));
        }
    };
    // Start them in reverse order: stage order must not depend on start order.
    runtime.run(rz::allOf(logger(), mechanism(), estimator(), device()));

    EXPECT_EQ(log, (std::vector<std::string>{"poll1", "estimate1", "mechanism1", "log1", "poll2", "estimate2",
                                             "mechanism2", "log2"}));
}

TEST_F(RuntimeTest, WaitingAgainInSameStageResumesNextTick) {
    std::vector<std::uint64_t> ticks;
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        ticks.push_back(runtime.tickCount());
        co_await rz::estimatorsUpdated();
        ticks.push_back(runtime.tickCount());
    };
    runtime.run(task());
    EXPECT_EQ(ticks, (std::vector<std::uint64_t>{1, 2}));
}

TEST_F(RuntimeTest, LaterStageInSameTickResumesSameTick) {
    std::vector<std::uint64_t> ticks;
    auto task = [&]() -> rz::Task<> {
        co_await rz::sensorsUpdated();
        ticks.push_back(runtime.tickCount());
        co_await rz::estimatorsUpdated();  // still ahead in this tick
        ticks.push_back(runtime.tickCount());
    };
    runtime.run(task());
    EXPECT_EQ(ticks, (std::vector<std::uint64_t>{1, 1}));
}

TEST_F(RuntimeTest, SleepForResumesAtFirstTickPastDeadline) {
    double wokeAt = -1;
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();  // t = 0
        co_await rz::sleepFor(au::milli(au::seconds)(25.0));
        wokeAt = toMilliseconds(rz::now());
    };
    runtime.run(task());
    EXPECT_NEAR(wokeAt, 30, EPSILON);
}

TEST_F(RuntimeTest, SleepForZeroDoesNotSuspend) {
    auto task = [&]() -> rz::Task<> { co_await rz::sleepFor(au::ZERO); };
    runtime.run(task());
    EXPECT_EQ(runtime.tickCount(), 0u);
}

TEST_F(RuntimeTest, AnyOfCancelsLoserAndUnlinksItsAwaiter) {
    int loopTicks = 0;
    auto loop = [&]() -> rz::Task<> {
        for (;;) {
            co_await rz::estimatorsUpdated();
            ++loopTicks;
        }
    };
    auto task = [&]() -> rz::Task<> {
        co_await rz::anyOf(loop(), rz::sleepFor(au::milli(au::seconds)(50.0)));
        // The cancelled loop must be gone: these ticks must not resume it.
        for (int i = 0; i < 3; ++i) {
            co_await rz::estimatorsUpdated();
        }
    };
    runtime.run(task());
    EXPECT_EQ(loopTicks, 5);  // ticks at 0..40 ms; the 50 ms timer fires before estimates of that tick
}

TEST_F(RuntimeTest, UntilWaitsForPredicate) {
    int counter = 0;
    std::uint64_t doneAt = 0;
    auto counting = [&]() -> rz::Task<> {
        for (;;) {
            co_await rz::sensorsUpdated();
            ++counter;
        }
    };
    auto waiter = [&]() -> rz::Task<> {
        co_await rz::until([&] { return counter >= 4; });
        doneAt = runtime.tickCount();
    };
    runtime.run(rz::anyOf(counting(), waiter()));
    EXPECT_EQ(doneAt, 4u);  // estimator stage of tick 4 makes it true; until sees it the same tick
}

TEST_F(RuntimeTest, UntilAlreadyTrueDoesNotSuspend) {
    auto task = [&]() -> rz::Task<> { co_await rz::until([] { return true; }); };
    runtime.run(task());
    EXPECT_EQ(runtime.tickCount(), 0u);
}

TEST_F(RuntimeTest, SlowTickSkipsAheadInsteadOfBursting) {
    std::vector<double> times;
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        times.push_back(toMilliseconds(rz::now()));
        platform.advance(au::milli(au::seconds)(35.0));  // this tick took 35 ms
        co_await rz::estimatorsUpdated();
        times.push_back(toMilliseconds(rz::now()));
        co_await rz::estimatorsUpdated();
        times.push_back(toMilliseconds(rz::now()));
    };
    runtime.run(task());
    ASSERT_EQ(times.size(), 3u);
    EXPECT_NEAR(times[1], 35, EPSILON);
    EXPECT_NEAR(times[2], 45, EPSILON);
}

TEST_F(RuntimeTest, OnlyOneRuntimeAtATime) {
    EXPECT_EQ(&rz::Runtime::current(), &runtime);
    rz::SimulationPlatform otherPlatform;
    EXPECT_THROW(rz::Runtime{otherPlatform}, std::logic_error);
    EXPECT_EQ(&rz::Runtime::current(), &runtime);  // the failed construction changed nothing
}

TEST_F(RuntimeTest, SleepForBeforeFirstTickMeasuresFromRunStart) {
    platform.advance(au::seconds(30.0));  // the brain has been on for a while
    double startedAt = -1;
    double wokeAt = -1;
    auto task = [&]() -> rz::Task<> {
        startedAt = toMilliseconds(rz::now());
        co_await rz::sleepFor(au::seconds(2.0));  // before the first tick
        wokeAt = toMilliseconds(rz::now());
    };
    runtime.run(task());
    EXPECT_NEAR(startedAt, 30000, EPSILON);
    EXPECT_NEAR(wokeAt, 32000, EPSILON);
}

TEST_F(RuntimeTest, SecondRunStartsWithNormalDt) {
    auto ticks = [&]() -> rz::Task<> {
        for (int i = 0; i < 3; ++i) {
            co_await rz::estimatorsUpdated();
        }
    };
    runtime.run(ticks());
    platform.advance(au::seconds(5.0));  // time passes between runs
    double firstDt = -1;
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        firstDt = toMilliseconds(rz::dt());
    };
    runtime.run(task());
    EXPECT_NEAR(firstDt, 10, EPSILON);
}

TEST(RuntimeLifetimeTest, NewRuntimeAfterThePreviousOneIsGone) {
    rz::SimulationPlatform platform;
    {
        rz::Runtime first{platform};
        EXPECT_EQ(rz::Runtime::tryCurrent(), &first);
    }
    EXPECT_EQ(rz::Runtime::tryCurrent(), nullptr);
    rz::Runtime second{platform};
    EXPECT_EQ(rz::Runtime::tryCurrent(), &second);
}
