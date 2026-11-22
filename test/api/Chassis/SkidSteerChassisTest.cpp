#include <gtest/gtest.h>

#include <optional>

#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationMotor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using au::volts;

class SkidSteerChassisTest : public ::testing::Test {
  protected:
    /// Runs the chassis with `command` as a never-ending action for one tick.
    void applyOnce(rz::WheelVoltages command) {
        auto script = [&]() -> rz::Task<> {
            co_await rz::anyOf(chassis.run([command] { return std::optional{command}; }), rz::estimatorsUpdated());
        };
        runtime.run(rz::anyOf(rz::Component::runAll(), script()));
    }

    void expectVoltages(double left, double right) {
        EXPECT_NEAR(leftMotor.appliedVoltage().in(volts), left, 1e-9);
        EXPECT_NEAR(rightMotor.appliedVoltage().in(volts), right, 1e-9);
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationMotor leftMotor;
    rz::SimulationMotor rightMotor;
    rz::SkidSteerChassis chassis{leftMotor, rightMotor};
};

}  // namespace

TEST_F(SkidSteerChassisTest, AppliesEachSidesVoltage) {
    applyOnce({.left = volts(6.0), .right = volts(-3.0)});
    expectVoltages(6.0, -3.0);
}

TEST_F(SkidSteerChassisTest, ScalesBothSidesDownTogetherToKeepTheCurve) {
    applyOnce({.left = volts(18.0), .right = volts(6.0)});
    expectVoltages(12.0, 4.0);
}

TEST_F(SkidSteerChassisTest, StopsWithNoActionRunning) {
    leftMotor.setVoltage(volts(5.0));
    rightMotor.setVoltage(volts(5.0));
    auto script = []() -> rz::Task<> { co_await rz::estimatorsUpdated(); };
    runtime.run(rz::anyOf(rz::Component::runAll(), script()));
    expectVoltages(0.0, 0.0);
}
