#include <gtest/gtest.h>

#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationSensor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

constexpr double EPSILON = 1e-9;

class SensorTest : public ::testing::Test {
  protected:
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationSensor<double> sensor;
};

}  // namespace

TEST_F(SensorTest, GetIncludesResetOffset) {
    sensor.set(10);
    EXPECT_NEAR(sensor.get(), 10, EPSILON);
    sensor.reset();
    EXPECT_NEAR(sensor.get(), 0, EPSILON);
    sensor.set(13);
    EXPECT_NEAR(sensor.get(), 3, EPSILON);
    sensor.reset(100);
    EXPECT_NEAR(sensor.get(), 100, EPSILON);
}

TEST_F(SensorTest, DeltaIsSharedWithinATickAndUnaffectedByReset) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(5);
        co_await rz::nextTick();
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);  // first snapshot: nothing to compare against

        sensor.set(8);
        co_await rz::nextTick();
        sensor.reset();  // must not affect delta
        EXPECT_NEAR(sensor.delta(), 3, EPSILON);
        EXPECT_NEAR(sensor.delta(), 3, EPSILON);  // a second reader in the same tick sees the same value
    };
    rz::run(runtime, task());
}

TEST_F(SensorTest, DeltaCoversTicksNobodyRead) {
    auto task = [&]() -> rz::Task<> {
        co_await rz::nextTick();
        (void)sensor.delta();
        for (int i = 1; i <= 3; ++i) {
            sensor.set(i * 2.0);
            co_await rz::nextTick();  // nobody reads during these ticks
        }
        EXPECT_NEAR(sensor.delta(), 6, EPSILON);
    };
    rz::run(runtime, task());
}

TEST_F(SensorTest, DeltaIsZeroWhileDisconnectedAndOnReconnect) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(1);
        co_await rz::nextTick();
        (void)sensor.delta();

        sensor.set(2);
        sensor.disconnect();
        co_await rz::nextTick();
        EXPECT_FALSE(sensor.connected());
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);

        sensor.reconnect(-500);  // power-cycled: reading jumped
        co_await rz::nextTick();
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);  // re-baselined, no bogus jump

        sensor.set(-498);
        co_await rz::nextTick();
        EXPECT_NEAR(sensor.delta(), 2, EPSILON);
    };
    rz::run(runtime, task());
}

TEST_F(SensorTest, WorksWithUnits) {
    rz::SimulationSensor<rz::Angle> angle;
    angle.set(au::degrees(90.0));
    angle.reset(au::degrees(0.0));
    angle.set(au::degrees(135.0));
    EXPECT_NEAR(angle.get().in(au::degrees), 45, EPSILON);
}
