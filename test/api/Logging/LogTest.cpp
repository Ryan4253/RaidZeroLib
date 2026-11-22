#include <gtest/gtest.h>

#include <format>
#include <string>
#include <vector>

#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

struct CountsFormatting {
    int* count;
};

}  // namespace

template <>
struct std::formatter<CountsFormatting> : std::formatter<int> {
    auto format(const CountsFormatting& value, std::format_context& context) const {
        ++*value.count;
        return std::formatter<int>::format(*value.count, context);
    }
};

namespace {

class LogTest : public ::testing::Test {
  protected:
    void SetUp() override {
        rz::Log::setOutput([this](const rz::Log::Record& record) { lines.push_back(rz::Log::format(record)); });
    }
    void TearDown() override {
        rz::Log::setOutput(rz::Log::toStdout);
        rz::Log::setMinimumLevel(rz::Log::Level::Info);
    }

    std::vector<std::string> lines;
};

}  // namespace

TEST_F(LogTest, BeforeAnyRuntimeIsStampedZero) {
    ASSERT_EQ(rz::Runtime::tryCurrent(), nullptr);
    rz::Log::warn("port {} missing", 7);
    EXPECT_EQ(lines, (std::vector<std::string>{"[0.000s #0] warn: port 7 missing"}));
}

TEST_F(LogTest, StampedWithTickTimeAndNumber) {
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    auto task = [&]() -> rz::Task<> {
        for (int i = 0; i < 3; ++i) {
            co_await rz::estimatorsUpdated();
        }
        rz::Log::info("hello");
        rz::Log::error("bad");
    };
    runtime.run(task());
    EXPECT_EQ(lines, (std::vector<std::string>{"[0.020s #3] info: hello", "[0.020s #3] error: bad"}));
}

TEST_F(LogTest, FormatsQuantitiesWithUnits) {
    rz::Log::info("x = {}", au::meters(1.5));
    ASSERT_EQ(lines.size(), 1u);
    EXPECT_EQ(lines[0], "[0.000s #0] info: x = 1.5 m");
}

TEST_F(LogTest, DebugIsOffByDefault) {
    rz::Log::debug("hidden");
    rz::Log::info("shown");
    EXPECT_EQ(lines, (std::vector<std::string>{"[0.000s #0] info: shown"}));
}

TEST_F(LogTest, MinimumLevelFiltersBeforeFormatting) {
    int formatted = 0;
    rz::Log::setMinimumLevel(rz::Log::Level::Warn);
    rz::Log::info("{}", CountsFormatting{&formatted});
    rz::Log::warn("kept");
    EXPECT_EQ(formatted, 0);
    EXPECT_EQ(lines, (std::vector<std::string>{"[0.000s #0] warn: kept"}));

    rz::Log::setMinimumLevel(rz::Log::Level::Debug);
    rz::Log::debug("now visible");
    EXPECT_EQ(lines.back(), "[0.000s #0] debug: now visible");
}

TEST_F(LogTest, EmptyOutputDiscards) {
    rz::Log::setOutput([](const rz::Log::Record&) {});
    rz::Log::error("nowhere");
    rz::Log::setOutput({});
    rz::Log::error("nowhere either");  // must not throw
    EXPECT_TRUE(lines.empty());
}
