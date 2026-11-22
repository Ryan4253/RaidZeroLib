#include <gtest/gtest.h>

#include <functional>
#include <numbers>
#include <stdexcept>

#include "RaidZeroLib/api/Odometry/ThreeEncoderOdometry.hpp"
#include "RaidZeroLib/api/Odometry/TrackingWheel.hpp"
#include "RaidZeroLib/api/Odometry/TwoEncoderImuOdometry.hpp"
#include "RaidZeroLib/api/Odometry/TwoEncoderOdometry.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationSensor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using au::meters;
using au::radians;

constexpr double PI = std::numbers::pi;
constexpr int STEPS = 50;

// A 2 m wheel rolls 1 m per radian, so encoder angles read directly as distances.
const rz::Length DIAMETER = meters(2.0);
const rz::Length TRACK_WIDTH = meters(0.3);
const double HALF_TRACK = 0.15;  // meters

class OdometryTest : public ::testing::Test {
  protected:
    /// Runs the odometry while moving every encoder linearly to its final value over `STEPS` ticks.
    void move(std::function<void(double fraction)> setSensors) {
        auto script = [&]() -> rz::Task<> {
            co_await rz::estimatorsUpdated();  // odometry takes its first readings before anything moves
            for (int step = 1; step <= STEPS; ++step) {
                setSensors(static_cast<double>(step) / STEPS);
                co_await rz::estimatorsUpdated();
            }
            co_await rz::estimatorsUpdated();  // odometry reads the last values at the start of this tick
        };
        auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::Component::runAll(), script()); };
        runtime.run(both());
    }

    static void expectPose(const rz::Pose& pose, double x, double y, double theta) {
        EXPECT_NEAR(pose.getPoint().X().in(meters), x, 1e-9);
        EXPECT_NEAR(pose.getPoint().Y().in(meters), y, 1e-9);
        EXPECT_NEAR(pose.getRotation().Theta().in(radians), theta, 1e-9);
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationSensor<rz::Angle> leftEncoder;
    rz::SimulationSensor<rz::Angle> rightEncoder;
    rz::SimulationSensor<rz::Angle> sidewaysEncoder;
    rz::SimulationSensor<rz::Rotation> imu;
    rz::TrackingWheel left{leftEncoder, DIAMETER};
    rz::TrackingWheel right{rightEncoder, DIAMETER};
    rz::TrackingWheel sideways{sidewaysEncoder, DIAMETER};
};

}  // namespace

TEST_F(OdometryTest, TrackingWheelConvertsTurnsToDistance) {
    rz::SimulationSensor<rz::Angle> encoder;
    rz::TrackingWheel geared{encoder, au::inches(4.0), {.driving = 36, .driven = 60}};
    encoder.set(au::revolutions(1.0));
    EXPECT_NEAR(geared.get().in(au::inches), 0.6 * PI * 4.0, 1e-9);
}

TEST_F(OdometryTest, TrackingWheelRejectsImpossibleGearsAndSizes) {
    rz::SimulationSensor<rz::Angle> encoder;
    EXPECT_THROW((rz::TrackingWheel{encoder, au::inches(4.0), {.driving = 36, .driven = 0}}), std::invalid_argument);
    EXPECT_THROW((rz::TrackingWheel{encoder, au::inches(0.0)}), std::invalid_argument);
}

TEST_F(OdometryTest, TrackingWheelContinuesAcrossAnEncoderPowerCycle) {
    auto script = [&]() -> rz::Task<> {
        leftEncoder.set(radians(3.0));
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(left.get().in(meters), 3.0, 1e-9);
        leftEncoder.reconnect(radians(0.0));
        co_await rz::estimatorsUpdated();
        EXPECT_NEAR(left.get().in(meters), 3.0, 1e-9);
    };
    runtime.run(script());
}

TEST_F(OdometryTest, TwoEncoderDrivesStraight) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    move([&](double f) {
        leftEncoder.set(radians(f * 1.0));
        rightEncoder.set(radians(f * 1.0));
    });
    expectPose(odometry.pose(), 1.0, 0.0, 0.0);
}

TEST_F(OdometryTest, TwoEncoderTurnsInPlace) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    const double arc = HALF_TRACK * PI / 2;
    move([&](double f) {
        leftEncoder.set(radians(-f * arc));
        rightEncoder.set(radians(f * arc));
    });
    expectPose(odometry.pose(), 0.0, 0.0, PI / 2);
}

TEST_F(OdometryTest, TwoEncoderFollowsAnArc) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    // A quarter circle of radius 1 m to the left ends at (1, 1) facing +y.
    move([&](double f) {
        leftEncoder.set(radians(f * (1.0 - HALF_TRACK) * PI / 2));
        rightEncoder.set(radians(f * (1.0 + HALF_TRACK) * PI / 2));
    });
    expectPose(odometry.pose(), 1.0, 1.0, PI / 2);
}

TEST_F(OdometryTest, ThreeEncoderStrafes) {
    rz::ThreeEncoderOdometry odometry{
        left, right, sideways, {.trackWidth = TRACK_WIDTH, .sidewaysOffset = meters(-0.1)}};
    move([&](double f) { sidewaysEncoder.set(radians(f * 0.5)); });
    expectPose(odometry.pose(), 0.0, 0.5, 0.0);
}

TEST_F(OdometryTest, ThreeEncoderTurnInPlaceIsNotMistakenForAStrafe) {
    rz::ThreeEncoderOdometry odometry{
        left, right, sideways, {.trackWidth = TRACK_WIDTH, .sidewaysOffset = meters(-0.1)}};
    const double turn = 0.75 * PI;
    move([&](double f) {
        leftEncoder.set(radians(-f * HALF_TRACK * turn));
        rightEncoder.set(radians(f * HALF_TRACK * turn));
        sidewaysEncoder.set(radians(f * -0.1 * turn));  // a wheel behind the center sweeps right
    });
    expectPose(odometry.pose(), 0.0, 0.0, 0.75 * PI);
}

TEST_F(OdometryTest, TwoEncoderImuTurnInPlaceWithOffsetWheels) {
    rz::TwoEncoderImuOdometry odometry{
        left, sideways, imu, {.forwardOffset = meters(0.1), .sidewaysOffset = meters(-0.1)}};
    const double turn = PI / 2;
    move([&](double f) {
        imu.set(rz::Rotation{radians(f * turn)});
        leftEncoder.set(radians(-f * 0.1 * turn));  // a wheel left of the center rolls backward
        sidewaysEncoder.set(radians(f * -0.1 * turn));
    });
    expectPose(odometry.pose(), 0.0, 0.0, PI / 2);
}

TEST_F(OdometryTest, TwoEncoderImuFollowsAnArc) {
    rz::TwoEncoderImuOdometry odometry{left, sideways, imu, {}};  // both wheels on the tracking center's lines
    move([&](double f) {
        imu.set(rz::Rotation{radians(f * PI / 2)});
        leftEncoder.set(radians(f * PI / 2));
    });
    expectPose(odometry.pose(), 1.0, 1.0, PI / 2);
}

TEST_F(OdometryTest, HeadingIsThePosesRotation) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    const double arc = HALF_TRACK * 1.5 * PI;  // three quarters of a turn counterclockwise
    move([&](double f) {
        leftEncoder.set(radians(-f * arc));
        rightEncoder.set(radians(f * arc));
    });
    EXPECT_NEAR(odometry.heading().get().Theta().in(radians), -PI / 2, 1e-9);
}

TEST_F(OdometryTest, DistanceCountsForwardTravel) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    move([&](double f) {
        leftEncoder.set(radians(-f * 0.5));
        rightEncoder.set(radians(-f * 0.5));
    });
    EXPECT_NEAR(odometry.distance().get().in(meters), -0.5, 1e-9);
}

TEST_F(OdometryTest, SetPoseMovesFromThere) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    odometry.setPose(rz::Pose{meters(2.0), meters(3.0), radians(PI / 2)});
    move([&](double f) {
        leftEncoder.set(radians(f * 1.0));
        rightEncoder.set(radians(f * 1.0));
    });
    expectPose(odometry.pose(), 2.0, 4.0, PI / 2);
}

TEST_F(OdometryTest, DisconnectedWheelDoesNotJumpOnReconnect) {
    rz::TwoEncoderOdometry odometry{left, right, {.trackWidth = TRACK_WIDTH}};
    auto script = [&]() -> rz::Task<> {
        co_await rz::estimatorsUpdated();
        leftEncoder.disconnect();
        rightEncoder.disconnect();
        co_await rz::estimatorsUpdated();
        leftEncoder.reconnect(radians(50.0));  // power-cycled: the reading restarted somewhere else
        rightEncoder.reconnect(radians(50.0));
        co_await rz::estimatorsUpdated();
        co_await rz::estimatorsUpdated();
    };
    auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::Component::runAll(), script()); };
    runtime.run(both());
    expectPose(odometry.pose(), 0.0, 0.0, 0.0);
}

TEST_F(OdometryTest, MissingTrackWidthIsAnError) {
    EXPECT_THROW((rz::TwoEncoderOdometry{left, right, {}}), std::invalid_argument);
    EXPECT_THROW((rz::ThreeEncoderOdometry{left, right, sideways, {.sidewaysOffset = meters(-0.1)}}),
                 std::invalid_argument);
}
