#include <gtest/gtest.h>

#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using au::volts;

/// Records every voltage it is sent, with the tick it was sent in.
class RecordingMotor final : public rz::Motor {
  public:
    std::vector<std::pair<std::uint64_t, double>> writes;

    void setVoltage(rz::Voltage voltage) override {
        const rz::Runtime* runtime = rz::Runtime::tryCurrent();
        writes.emplace_back(runtime != nullptr ? runtime->tickCount() : 0, voltage.in(volts));
    }
    [[nodiscard]] bool connected() const override { return true; }

    [[nodiscard]] double last() const { return writes.empty() ? 0.0 : writes.back().second; }

    /// The voltage the motor was left at by the end of `tick`.
    [[nodiscard]] double atEndOf(std::uint64_t tick) const {
        double voltage = 0.0;
        for (const auto& [when, value] : writes) {
            if (when <= tick) {
                voltage = value;
            }
        }
        return voltage;
    }
};

/// Drives at `voltage` every tick, forever.
rz::Task<> driveAt(rz::SkidSteerChassis& chassis, double voltage) {
    rz::SkidSteerChassis::Lease drive = chassis.take();
    for (;;) {
        drive.apply({.left = volts(voltage), .right = volts(voltage)});
        co_await rz::estimatorsUpdated();
    }
}

class SkidSteerChassisTest : public ::testing::Test {
  protected:
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    RecordingMotor left;
    RecordingMotor right;
    rz::SkidSteerChassis chassis{left, right};
};

}  // namespace

TEST_F(SkidSteerChassisTest, AppliesEachSidesVoltage) {
    rz::SkidSteerChassis::Lease drive = chassis.take();
    drive.apply({.left = volts(6.0), .right = volts(-3.0)});
    EXPECT_DOUBLE_EQ(left.last(), 6.0);
    EXPECT_DOUBLE_EQ(right.last(), -3.0);
}

TEST_F(SkidSteerChassisTest, ScalesBothSidesDownTogetherToKeepTheCurve) {
    rz::SkidSteerChassis::Lease drive = chassis.take();
    drive.apply({.left = volts(18.0), .right = volts(6.0)});
    EXPECT_DOUBLE_EQ(left.last(), 12.0);
    EXPECT_DOUBLE_EQ(right.last(), 4.0);
}

TEST_F(SkidSteerChassisTest, TwoMotionsAtOnceIsAnError) {
    rz::SkidSteerChassis::Lease first = chassis.take();
    EXPECT_THROW((void)chassis.take(), std::logic_error);
}

TEST_F(SkidSteerChassisTest, ReleasingStopsTheMotorsAndFreesTheChassis) {
    {
        rz::SkidSteerChassis::Lease drive = chassis.take();
        drive.apply({.left = volts(6.0), .right = volts(6.0)});
    }
    EXPECT_DOUBLE_EQ(left.last(), 0.0);
    EXPECT_DOUBLE_EQ(right.last(), 0.0);
    EXPECT_NO_THROW((void)chassis.take());
}

TEST_F(SkidSteerChassisTest, CancellingAMotionStopsTheMotors) {
    auto script = [&]() -> rz::Task<> {
        co_await rz::anyOf(driveAt(chassis, 6.0), rz::sleepFor(au::milli(au::seconds)(30.0)));
    };
    runtime.run(script());
    EXPECT_DOUBLE_EQ(left.atEndOf(2), 6.0);
    EXPECT_DOUBLE_EQ(left.last(), 0.0);
    EXPECT_DOUBLE_EQ(right.last(), 0.0);
}

TEST_F(SkidSteerChassisTest, NextMotionTakesOverInTheSameTick) {
    auto first = [&]() -> rz::Task<> {
        rz::SkidSteerChassis::Lease drive = chassis.take();
        drive.apply({.left = volts(6.0), .right = volts(6.0)});
        co_await rz::estimatorsUpdated();  // finishes at the next tick
    };
    auto script = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        co_await first();
        co_await rz::anyOf(driveAt(chassis, 3.0), rz::estimatorsUpdated());
    };
    runtime.run(script());
    // Tick 1 ends at 6 V, tick 2 at 3 V: the 0 V sent when the first motion released is replaced before the tick ends.
    EXPECT_DOUBLE_EQ(left.atEndOf(1), 6.0);
    EXPECT_DOUBLE_EQ(left.atEndOf(2), 3.0);
}
