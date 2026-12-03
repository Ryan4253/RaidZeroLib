#include <gtest/gtest.h>

#include <cmath>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationMotor.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

class SimulationMotorTest : public ::testing::Test {
  protected:
    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationMotor motor{
        {.freeSpeed = (au::revolutions / au::minute)(600.0), .timeConstant = au::milli(au::seconds)(50.0)}};
};

}  // namespace

TEST_F(SimulationMotorTest, ReachesProportionalSteadyStateSpeed) {
    auto task = [&]() -> rz::Task<> {
        motor.setVoltage(au::volts(6.0));
        co_await rz::sleepFor(au::seconds(1.0));  // 20 time constants
    };
    runtime.run(task());
    EXPECT_NEAR(motor.velocity().get().in(au::revolutions / au::minute), 300, 1e-3);
}

TEST_F(SimulationMotorTest, FollowsFirstOrderResponse) {
    auto task = [&]() -> rz::Task<> {
        motor.setVoltage(au::volts(12.0));
        co_await rz::sleepFor(au::milli(au::seconds)(50.0));  // one time constant
    };
    runtime.run(task());
    const double expected = 600.0 * (1.0 - std::exp(-1.0));
    EXPECT_NEAR(motor.velocity().get().in(au::revolutions / au::minute), expected, 1e-6);
}

TEST_F(SimulationMotorTest, PositionIntegratesVelocity) {
    auto task = [&]() -> rz::Task<> {
        motor.setVoltage(au::volts(12.0));
        co_await rz::sleepFor(au::seconds(2.0));
        const double before = motor.encoder().get().in(au::revolutions);
        const rz::Time start = rz::now();
        co_await rz::sleepFor(au::seconds(1.0));
        const double elapsed = (rz::now() - start).in(au::seconds);
        EXPECT_NEAR(elapsed, 1.0, 1e-9);
        // at free speed: 10 revolutions per second
        EXPECT_NEAR(motor.encoder().get().in(au::revolutions) - before, 10.0 * elapsed, 1e-6);
    };
    runtime.run(task());
}

TEST_F(SimulationMotorTest, ClampsVoltage) {
    motor.setVoltage(au::volts(20.0));
    EXPECT_DOUBLE_EQ(motor.appliedVoltage().in(au::volts), 12.0);
    motor.setVoltage(au::volts(-20.0));
    EXPECT_DOUBLE_EQ(motor.appliedVoltage().in(au::volts), -12.0);
}

TEST_F(SimulationMotorTest, DisconnectedMotorIgnoresCommandsAndReconnectRebaselines) {
    auto task = [&]() -> rz::Task<> {
        motor.setVoltage(au::volts(12.0));
        co_await rz::estimatorsUpdated();
        (void)motor.encoder().delta();

        motor.setConnected(false);
        motor.setVoltage(au::volts(12.0));
        EXPECT_DOUBLE_EQ(motor.appliedVoltage().in(au::volts), 0.0);
        co_await rz::estimatorsUpdated();
        EXPECT_FALSE(motor.encoder().connected());
        EXPECT_DOUBLE_EQ(motor.encoder().delta().in(au::degrees), 0.0);

        motor.setConnected(true);
        co_await rz::estimatorsUpdated();
        EXPECT_DOUBLE_EQ(motor.encoder().delta().in(au::degrees), 0.0);
    };
    runtime.run(task());
}
