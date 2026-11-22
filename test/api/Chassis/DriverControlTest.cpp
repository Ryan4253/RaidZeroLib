#include <gtest/gtest.h>

#include <functional>

#include "RaidZeroLib/api/Chassis/DriverControl.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationController.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationMotor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using Stick = rz::Controller::Stick;

class DriverControlTest : public ::testing::Test {
  protected:
    /// Reads the controller, starts `motion`, and expects the voltages it drives each side with.
    void expectVoltages(const std::function<rz::Task<>()>& motion, double left, double right) {
        auto script = [&]() -> rz::Task<> {
            co_await rz::estimatorsUpdated();  // the controller has been read
            auto check = [&]() -> rz::Task<> {
                // The motion was started first, so it has written its first command already.
                EXPECT_NEAR(leftMotor.appliedVoltage().in(au::volts), left, 1e-9);
                EXPECT_NEAR(rightMotor.appliedVoltage().in(au::volts), right, 1e-9);
                co_return;
            };
            co_await rz::anyOf(motion(), check());
        };
        runtime.run(rz::anyOf(rz::Component::runAll(), script()));
    }

    void arcade(double throttle, double turn, double left, double right, rz::ArcadeConfig config = {}) {
        controller.setStick(Stick::LeftY, throttle);
        controller.setStick(Stick::RightX, turn);
        expectVoltages([&] { return rz::arcade(chassis, controller, config); }, left, right);
    }

    void tank(double leftStick, double rightStick, double left, double right, rz::TankConfig config = {}) {
        controller.setStick(Stick::LeftY, leftStick);
        controller.setStick(Stick::RightY, rightStick);
        expectVoltages([&] { return rz::tank(chassis, controller, config); }, left, right);
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationController controller;
    rz::SimulationMotor leftMotor;
    rz::SimulationMotor rightMotor;
    rz::SkidSteerChassis chassis{leftMotor, rightMotor};
};

}  // namespace

TEST_F(DriverControlTest, ArcadeLeftStickDrives) { arcade(0.5, 0.0, 6.0, 6.0); }

TEST_F(DriverControlTest, ArcadePushingRightTurnsClockwise) { arcade(0.0, 0.25, 3.0, -3.0); }

TEST_F(DriverControlTest, ArcadeIgnoresSmallStickValues) { arcade(0.03, -0.04, 0.0, 0.0); }

TEST_F(DriverControlTest, ArcadeCurvesShapeEachStick) {
    arcade(0.5, 0.5, 12.0 * (0.125 + 0.25), 12.0 * (0.125 - 0.25),
           {.throttleCurve = [](double x) { return x * x * x; }, .turnCurve = [](double x) { return x / 2; }});
}

TEST_F(DriverControlTest, TankDrivesEachSideFromItsStick) { tank(0.5, -0.25, 6.0, -3.0); }

TEST_F(DriverControlTest, TankIgnoresSmallStickValuesAndAppliesTheCurve) {
    tank(0.04, 0.5, 0.0, 12.0 * 0.125, {.curve = [](double x) { return x * x * x; }});
}
