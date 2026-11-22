#include <gtest/gtest.h>

#include "RaidZeroLib/api/Control/Settled.hpp"

namespace {

using au::degrees;

rz::Time at(double milliseconds) { return rz::Time{} + au::milli(au::seconds)(milliseconds); }

}  // namespace

TEST(SettledTest, SettlesAfterStayingWithinToleranceForTheTime) {
    rz::Settled<rz::Angle> settled{{.tolerance = degrees(1.0), .time = au::milli(au::seconds)(100.0)}};
    EXPECT_FALSE(settled.update(degrees(5.0), at(0)));
    EXPECT_FALSE(settled.update(degrees(0.5), at(10)));
    EXPECT_FALSE(settled.update(degrees(-0.5), at(100)));
    EXPECT_TRUE(settled.update(degrees(0.2), at(110)));
}

TEST(SettledTest, LeavingTheToleranceRestartsTheWait) {
    rz::Settled<rz::Angle> settled{{.tolerance = degrees(1.0), .time = au::milli(au::seconds)(100.0)}};
    EXPECT_FALSE(settled.update(degrees(0.5), at(0)));
    EXPECT_FALSE(settled.update(degrees(-2.0), at(90)));  // overshoot
    EXPECT_FALSE(settled.update(degrees(0.5), at(100)));
    EXPECT_FALSE(settled.update(degrees(0.5), at(190)));
    EXPECT_TRUE(settled.update(degrees(0.5), at(200)));
}

TEST(SettledTest, ZeroTimeSettlesImmediatelyWithinTolerance) {
    rz::Settled<rz::Angle> settled{{.tolerance = degrees(1.0)}};
    EXPECT_FALSE(settled.update(degrees(1.5), at(0)));
    EXPECT_TRUE(settled.update(degrees(1.0), at(10)));
}

TEST(SettledTest, ResetRestartsTheWait) {
    rz::Settled<rz::Angle> settled{{.tolerance = degrees(1.0), .time = au::milli(au::seconds)(100.0)}};
    EXPECT_FALSE(settled.update(degrees(0.0), at(0)));
    settled.reset();
    EXPECT_FALSE(settled.update(degrees(0.0), at(150)));
    EXPECT_TRUE(settled.update(degrees(0.0), at(250)));
}
