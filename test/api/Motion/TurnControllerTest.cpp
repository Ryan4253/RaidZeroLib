#include <gtest/gtest.h>

#include <algorithm>

#include "RaidZeroLib/api/Motion/TurnController.hpp"
#include "RaidZeroLib/api/Runtime/Component.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationSensor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using au::degrees;
using au::volts;

/// Remembers the last voltage it was sent.
class VoltageMotor final : public rz::Motor {
  public:
    rz::Voltage voltage{};
    void setVoltage(rz::Voltage value) override { voltage = value; }
    [[nodiscard]] bool connected() const override { return true; }
};

/// A robot that turns at a rate proportional to the difference between its sides' voltages.
class TurningRobot final : public rz::Component {
  public:
    explicit TurningRobot(double startDegrees) : Component("TurningRobot"), angle(degrees(startDegrees)) {
        heading.set(rz::Rotation{angle});
    }

    VoltageMotor left;
    VoltageMotor right;
    rz::SimulationSensor<rz::Rotation> heading;
    rz::Angle angle;  // continuous, to check which way it turned
    rz::Voltage largestVoltage{};
    rz::Angle smallestHeading = degrees(1e9);

  private:
    rz::Task<> loop() override {
        for (;;) {
            co_await rz::componentsUpdated();  // after this tick's commands
            largestVoltage = std::max({largestVoltage, au::abs(left.voltage), au::abs(right.voltage)});
            const double degreesPerSecondPerVolt = 60.0;
            const double turnVolts = (right.voltage - left.voltage).in(volts) / 2.0;
            angle += degrees(degreesPerSecondPerVolt * turnVolts * rz::dt().in(au::seconds));
            heading.set(rz::Rotation{angle});
            smallestHeading = std::min(smallestHeading, angle);
        }
    }
};

const rz::TurnController::Config CONFIG{
    .pid = {.gains = {.proportional = volts(12.0) / degrees(90.0)}},
    .settle = {.tolerance = degrees(1.0), .time = au::milli(au::seconds)(50.0)},
};

class TurnControllerTest : public ::testing::Test {
  protected:
    void turnTo(TurningRobot& robot, double targetDegrees, rz::TurnController::Config config = CONFIG) {
        rz::SkidSteerChassis chassis{robot.left, robot.right};
        rz::TurnController turn{robot.heading, config};
        auto script = [&]() -> rz::Task<> {
            co_await rz::estimatorsUpdated();
            co_await turn.to(chassis, rz::Rotation{degrees(targetDegrees)});
        };
        runtime.run(rz::anyOf(rz::Component::runAll(), script()));
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
};

}  // namespace

TEST_F(TurnControllerTest, TurnsToTheTargetAndStops) {
    TurningRobot robot{0.0};
    turnTo(robot, 90.0);
    EXPECT_NEAR(robot.angle.in(degrees), 90.0, 1.0);
    EXPECT_EQ(robot.left.voltage, rz::Voltage{});
    EXPECT_EQ(robot.right.voltage, rz::Voltage{});
}

TEST_F(TurnControllerTest, TakesTheShortWayAcrossPlusMinus180) {
    TurningRobot robot{170.0};
    turnTo(robot, -170.0);  // 20° counterclockwise, not 340° clockwise
    EXPECT_NEAR(robot.angle.in(degrees), 190.0, 1.0);
    EXPECT_GE(robot.smallestHeading.in(degrees), 170.0 - 1e-9);
}

TEST_F(TurnControllerTest, NeverExceedsTheMaximumVoltage) {
    TurningRobot robot{0.0};
    rz::TurnController::Config config = CONFIG;
    config.maxVoltage = volts(4.0);
    turnTo(robot, 179.0, config);
    EXPECT_LE(robot.largestVoltage.in(volts), 4.0 + 1e-9);
    EXPECT_NEAR(robot.angle.in(degrees), 179.0, 1.0);
}
