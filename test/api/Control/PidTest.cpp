#include <gtest/gtest.h>

#include "RaidZeroLib/api/Control/Pid.hpp"

namespace {

using au::degrees;
using au::seconds;
using au::volts;

const rz::Duration dt = au::milli(seconds)(10.0);

double inVolts(rz::Voltage voltage) { return voltage.in(volts); }

}  // namespace

TEST(PidTest, ProportionalOnly) {
    rz::Pid<rz::Angle, rz::Voltage> pid{{.gains = {.proportional = volts(12.0) / degrees(90.0)}}};
    EXPECT_NEAR(inVolts(pid.update(degrees(45.0), dt)), 6.0, 1e-9);
    EXPECT_NEAR(inVolts(pid.update(degrees(-90.0), dt)), -12.0, 1e-9);
}

TEST(PidTest, IntegralAccumulatesErrorOverTime) {
    rz::Pid<rz::Angle, rz::Voltage> pid{
        {.gains = {.integral = volts(1.0) / (degrees(1.0) * seconds(1.0))}, .integralLimit = volts(100.0)}};
    for (int i = 0; i < 100; ++i) {
        (void)pid.update(degrees(2.0), dt);  // 2° for 1 s
    }
    EXPECT_NEAR(inVolts(pid.update(degrees(0.0), dt)), 2.0, 1e-9);
}

TEST(PidTest, IntegralIsLimited) {
    rz::Pid<rz::Angle, rz::Voltage> pid{
        {.gains = {.integral = volts(1.0) / (degrees(1.0) * seconds(1.0))}, .integralLimit = volts(3.0)}};
    for (int i = 0; i < 1000; ++i) {
        (void)pid.update(degrees(10.0), dt);
    }
    EXPECT_NEAR(inVolts(pid.update(degrees(0.0), dt)), 3.0, 1e-9);
    for (int i = 0; i < 1000; ++i) {
        (void)pid.update(degrees(-10.0), dt);
    }
    EXPECT_NEAR(inVolts(pid.update(degrees(0.0), dt)), -3.0, 1e-9);
}

TEST(PidTest, ZeroIntegralLimitDisablesTheIntegral) {
    rz::Pid<rz::Angle, rz::Voltage> pid{{.gains = {.integral = volts(1.0) / (degrees(1.0) * seconds(1.0))}}};
    for (int i = 0; i < 100; ++i) {
        (void)pid.update(degrees(10.0), dt);
    }
    EXPECT_EQ(inVolts(pid.update(degrees(0.0), dt)), 0.0);
}

TEST(PidTest, DerivativeActsOnTheChangeInError) {
    rz::Pid<rz::Angle, rz::Voltage> pid{{.gains = {.derivative = volts(1.0) * seconds(1.0) / degrees(1.0)}}};
    EXPECT_EQ(inVolts(pid.update(degrees(10.0), dt)), 0.0);            // no previous error yet
    EXPECT_NEAR(inVolts(pid.update(degrees(9.0), dt)), -100.0, 1e-9);  // -1° in 10 ms
    EXPECT_NEAR(inVolts(pid.update(degrees(9.0), dt)), 0.0, 1e-9);
}

TEST(PidTest, ResetForgetsIntegralAndPreviousError) {
    rz::Pid<rz::Angle, rz::Voltage> pid{{.gains = {.integral = volts(1.0) / (degrees(1.0) * seconds(1.0)),
                                                   .derivative = volts(1.0) * seconds(1.0) / degrees(1.0)},
                                         .integralLimit = volts(100.0)}};
    for (int i = 0; i < 100; ++i) {
        (void)pid.update(degrees(5.0), dt);
    }
    pid.reset();
    EXPECT_EQ(inVolts(pid.update(degrees(0.0), dt)), 0.0);
}

TEST(PidTest, NonPositiveDtSkipsIntegralAndDerivative) {
    rz::Pid<rz::Angle, rz::Voltage> pid{{.gains = {.proportional = volts(1.0) / degrees(1.0),
                                                   .integral = volts(1.0) / (degrees(1.0) * seconds(1.0)),
                                                   .derivative = volts(1.0) * seconds(1.0) / degrees(1.0)},
                                         .integralLimit = volts(100.0)}};
    (void)pid.update(degrees(1.0), dt);
    EXPECT_NEAR(inVolts(pid.update(degrees(2.0), rz::Duration{})), 2.0 + 0.01, 1e-9);  // P + earlier integral
}
