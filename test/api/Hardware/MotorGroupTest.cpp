#include <gtest/gtest.h>

#include <stdexcept>

#include "RaidZeroLib/api/Hardware/MotorGroup.hpp"

namespace {

class FakeMotor final : public rz::Motor {
  public:
    void setVoltage(rz::Voltage voltage) override { applied = voltage; }
    [[nodiscard]] bool connected() const override { return isConnected; }

    rz::Voltage applied{};
    bool isConnected = true;
};

}  // namespace

TEST(MotorGroupTest, SendsTheVoltageToEveryMotor) {
    FakeMotor front;
    FakeMotor middle;
    FakeMotor back;
    rz::MotorGroup group{front, middle, back};
    group.setVoltage(au::volts(7.5));
    EXPECT_EQ(front.applied.in(au::volts), 7.5);
    EXPECT_EQ(middle.applied.in(au::volts), 7.5);
    EXPECT_EQ(back.applied.in(au::volts), 7.5);
}

TEST(MotorGroupTest, ConnectedWhileAnyMotorIs) {
    FakeMotor front;
    FakeMotor back;
    rz::MotorGroup group{front, back};
    front.isConnected = false;
    EXPECT_TRUE(group.connected());
    back.isConnected = false;
    EXPECT_FALSE(group.connected());
}

TEST(MotorGroupTest, GroupsNest) {
    FakeMotor a;
    FakeMotor b;
    FakeMotor c;
    rz::MotorGroup inner{a, b};
    rz::MotorGroup outer{inner, c};
    outer.setVoltage(au::volts(-3.0));
    EXPECT_EQ(a.applied.in(au::volts), -3.0);
    EXPECT_EQ(c.applied.in(au::volts), -3.0);
}

TEST(MotorGroupTest, EmptyGroupIsAnError) { EXPECT_THROW(rz::MotorGroup({}), std::invalid_argument); }
