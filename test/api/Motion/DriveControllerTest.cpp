#include <gtest/gtest.h>

#include <algorithm>

#include "RaidZeroLib/api/Motion/DriveController.hpp"
#include "RaidZeroLib/api/Runtime/Component.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationSensor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using au::degrees;
using au::meters;
using au::volts;

/// Remembers the last voltage it was sent.
class VoltageMotor final : public rz::Motor {
  public:
    rz::Voltage voltage{};
    void setVoltage(rz::Voltage value) override { voltage = value; }
    [[nodiscard]] bool connected() const override { return true; }
};

/// A robot whose wheels roll at a speed proportional to their voltage, optionally with a weaker left side.
class DrivingRobot final : public rz::Component {
  public:
    explicit DrivingRobot(double leftStrength = 1.0) : Component("DrivingRobot"), leftStrength(leftStrength) {}

    VoltageMotor left;
    VoltageMotor right;
    rz::SimulationSensor<rz::Length> travelled;
    rz::SimulationSensor<rz::Rotation> heading;
    rz::Length position{};
    rz::Angle angle{};
    rz::Voltage largestForward{};

  private:
    rz::Task<> loop() override {
        for (;;) {
            co_await rz::componentsUpdated();  // after this tick's commands
            largestForward = std::max(largestForward, au::abs(left.voltage + right.voltage) / 2.0);
            const double metersPerSecondPerVolt = 0.1;
            const double trackWidthMeters = 0.3;
            const double seconds = rz::dt().in(au::seconds);
            const double leftSpeed = metersPerSecondPerVolt * leftStrength * left.voltage.in(volts);
            const double rightSpeed = metersPerSecondPerVolt * right.voltage.in(volts);
            position += meters((leftSpeed + rightSpeed) / 2.0 * seconds);
            angle += au::radians((rightSpeed - leftSpeed) / trackWidthMeters * seconds);
            travelled.set(position);
            heading.set(rz::Rotation{angle});
        }
    }

    double leftStrength;
};

const rz::DriveController::Config CONFIG{
    .distancePid = {.gains = {.proportional = volts(12.0) / meters(0.5)}},
    .settle = {.tolerance = meters(0.01), .time = au::milli(au::seconds)(50.0)},
    .headingPid = {.gains = {.proportional = volts(12.0) / degrees(10.0)}},
};

class DriveControllerTest : public ::testing::Test {
  protected:
    void drive(DrivingRobot& robot, double distanceMeters, rz::DriveController::Config config = CONFIG) {
        rz::SkidSteerChassis chassis{robot.left, robot.right};
        rz::DriveController controller{robot.travelled, robot.heading, config};
        auto script = [&]() -> rz::Task<> {
            co_await rz::estimatorsUpdated();
            co_await controller.distance(chassis, meters(distanceMeters));
        };
        runtime.run(rz::anyOf(rz::Component::runAll(), script()));
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
};

}  // namespace

TEST_F(DriveControllerTest, DrivesTheDistanceAndStops) {
    DrivingRobot robot;
    drive(robot, 1.0);
    EXPECT_NEAR(robot.position.in(meters), 1.0, 0.01);
    EXPECT_EQ(robot.left.voltage, rz::Voltage{});
    EXPECT_EQ(robot.right.voltage, rz::Voltage{});
}

TEST_F(DriveControllerTest, DrivesBackwardForANegativeDistance) {
    DrivingRobot robot;
    drive(robot, -0.5);
    EXPECT_NEAR(robot.position.in(meters), -0.5, 0.01);
}

TEST_F(DriveControllerTest, HoldsTheHeadingWhenOneSideIsWeaker) {
    DrivingRobot robot{0.7};
    drive(robot, 1.0);
    EXPECT_NEAR(robot.position.in(meters), 1.0, 0.01);
    EXPECT_NEAR(robot.angle.in(degrees), 0.0, 2.0);
}

TEST_F(DriveControllerTest, WithoutHeadingCorrectionAWeakerSideDrifts) {
    DrivingRobot robot{0.7};
    rz::DriveController::Config config = CONFIG;
    config.headingPid = {};
    drive(robot, 1.0, config);
    EXPECT_GT(robot.angle.in(degrees), 20.0);  // shows the correction above is doing the work
}

TEST_F(DriveControllerTest, KeepsForwardVoltageWithinTheMaximum) {
    DrivingRobot robot;
    rz::DriveController::Config config = CONFIG;
    config.maxVoltage = volts(6.0);
    drive(robot, 1.0, config);
    EXPECT_LE(robot.largestForward.in(volts), 6.0 + 1e-9);
    EXPECT_NEAR(robot.position.in(meters), 1.0, 0.01);
}
