#include <gtest/gtest.h>

#include "RaidZeroLib/api/Control/MotorFeedforward.hpp"

namespace {

using au::radians;
using au::seconds;
using au::volts;

const rz::MotorFeedforward feedforward{{
    .staticFriction = volts(1.0),
    .velocity = volts(2.0) / (radians / seconds)(1.0),
    .acceleration = volts(0.5) / (radians / squared(seconds))(1.0),
}};

}  // namespace

TEST(MotorFeedforwardTest, StaticFrictionFollowsTheDirectionOfMotion) {
    EXPECT_NEAR(feedforward.compute((radians / seconds)(1.0)).in(volts), 3.0, 1e-9);
    EXPECT_NEAR(feedforward.compute((radians / seconds)(-1.0)).in(volts), -3.0, 1e-9);
    EXPECT_EQ(feedforward.compute((radians / seconds)(0.0)).in(volts), 0.0);
}

TEST(MotorFeedforwardTest, AccelerationAddsItsTerm) {
    EXPECT_NEAR(feedforward.compute((radians / seconds)(1.0), (radians / squared(seconds))(2.0)).in(volts), 4.0, 1e-9);
    EXPECT_NEAR(feedforward.compute((radians / seconds)(0.0), (radians / squared(seconds))(-2.0)).in(volts), -1.0,
                1e-9);
}

TEST(MotorFeedforwardTest, GainsInAnyAngularUnit) {
    const rz::MotorFeedforward flywheel{{.velocity = volts(12.0) / (au::revolutions / au::minutes)(600.0)}};
    EXPECT_NEAR(flywheel.compute((au::revolutions / au::minutes)(300.0)).in(volts), 6.0, 1e-9);
}

TEST(MotorFeedforwardTest, DriveSideConvertsThroughTheWheelRadius) {
    const rz::Length wheelRadius = au::inches(1.625);
    const rz::LinearVelocity speed = (au::meters / seconds)(1.0);
    const rz::AngularVelocity wheel = speed / wheelRadius * radians(1.0);
    const rz::MotorFeedforward drive{{.velocity = volts(1.0) / (radians / seconds)(1.0)}};
    EXPECT_NEAR(drive.compute(wheel).in(volts), 1.0 / au::inches(1.625).in(au::meters), 1e-9);
}
