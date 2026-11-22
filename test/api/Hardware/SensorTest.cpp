#include <gtest/gtest.h>

#include "RaidZeroLib/api/Geometry/Rotation.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Hardware/SensorView.hpp"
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

TEST_F(SensorTest, DeltaIsSharedWithinATick) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(5);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);  // first snapshot: nothing to compare against

        sensor.set(8);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.delta(), 3, EPSILON);
        EXPECT_NEAR(sensor.delta(), 3, EPSILON);  // a second reader in the same tick sees the same value
    };
    runtime.run(task());
}

TEST_F(SensorTest, DeltaCoversTicksNobodyRead) {
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        (void)sensor.delta();
        for (int i = 1; i <= 3; ++i) {
            sensor.set(i * 2.0);
            co_await rz::estimatorsUpdated();  // nobody reads during these ticks
        }
        EXPECT_NEAR(sensor.delta(), 6, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, DeltaIsZeroWhileDisconnectedAndOnReconnect) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(1);
        co_await rz::estimatorsUpdated();
        (void)sensor.delta();

        sensor.set(2);
        sensor.disconnect();
        co_await rz::estimatorsUpdated();
        EXPECT_FALSE(sensor.connected());
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);

        sensor.reconnect(-500);  // power-cycled: reading jumped
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.delta(), 0, EPSILON);  // re-baselined, no bogus jump

        sensor.set(-498);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.delta(), 2, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, GetContinuesAcrossAPowerCycle) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(30);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.get(), 30, EPSILON);

        sensor.disconnect();
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.get(), 30, EPSILON);

        sensor.reconnect(0);  // the reading restarted
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.get(), 30, EPSILON);  // first read after the restart, with no delta() call first

        sensor.set(0.5);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(sensor.get(), 30.5, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, ViewsKeepTheirOwnZero) {
    sensor.set(10);
    rz::SensorView<double> first{sensor};
    rz::SensorView<double> second{sensor};
    EXPECT_NEAR(first.get(), 0, EPSILON);

    auto task = [&]() -> rz::Task<> {
        sensor.set(14);
        co_await rz::estimatorsUpdated();
        first.reset();
        EXPECT_NEAR(first.get(), 0, EPSILON);
        EXPECT_NEAR(second.get(), 4, EPSILON);  // unaffected by the other view's reset
        EXPECT_NEAR(sensor.get(), 14, EPSILON);

        sensor.set(15);
        co_await rz::estimatorsUpdated();
        second.reset(100);
        EXPECT_NEAR(first.get(), 1, EPSILON);
        EXPECT_NEAR(second.get(), 100, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, ViewSurvivesAPowerCycle) {
    auto task = [&]() -> rz::Task<> {
        sensor.set(20);
        co_await rz::estimatorsUpdated();
        rz::SensorView<double> view{sensor};
        sensor.set(25);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(view.get(), 5, EPSILON);  // read every tick, like a component's loop
        sensor.reconnect(-3);
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(view.get(), 5, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, WorksWithUnits) {
    rz::SimulationSensor<rz::Angle> angle;
    angle.set(au::degrees(90.0));
    rz::SensorView<rz::Angle> view{angle};
    auto task = [&]() -> rz::Task<> {
        angle.set(au::degrees(135.0));
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(view.get().in(au::degrees), 45, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, RotationDeltaTakesTheShortWayAcrossPlusMinus180) {
    rz::SimulationSensor<rz::Rotation> heading;
    heading.set(rz::Rotation{au::degrees(179.0)});
    auto task = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        (void)heading.get();
        heading.set(rz::Rotation{au::degrees(-179.0)});
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(heading.delta().Theta().in(au::degrees), 2.0, EPSILON);
    };
    runtime.run(task());
}

TEST_F(SensorTest, RotationContinuesAcrossAPowerCycle) {
    rz::SimulationSensor<rz::Rotation> heading;
    rz::SensorView<rz::Rotation> view{heading};
    auto task = [&]() -> rz::Task<> {
        heading.set(rz::Rotation{au::degrees(170.0)});
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(view.get().Theta().in(au::degrees), 170.0, EPSILON);
        heading.reconnect(rz::Rotation{});  // a recalibrated IMU starts again at 0°
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(heading.get().Theta().in(au::degrees), 170.0, EPSILON);
        heading.set(rz::Rotation{au::degrees(20.0)});
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(heading.get().Theta().in(au::degrees), -170.0, EPSILON);  // 190°, wrapped
    };
    runtime.run(task());
}
