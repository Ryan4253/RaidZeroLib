#pragma once
#include "RaidZeroLib/api/Chassis/Chassis.hpp"
#include "RaidZeroLib/api/Hardware/Motor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/// @brief One tick's command for a skid-steer (tank) drive: a voltage for each side. Positive drives forward.
struct WheelVoltages {
    Voltage left{};
    Voltage right{};
};

/**
 * @brief A drivetrain with a left and a right side, each driven as one motor (usually a `MotorGroup`).
 *
 * If either side is asked for more than the motors can give, both sides are scaled down by the same factor, so the
 * robot still follows the requested curve instead of losing its turn. With no action running, both sides get 0 V.
 */
class SkidSteerChassis final : public Chassis<WheelVoltages> {
  public:
    SkidSteerChassis(Motor& left, Motor& right);

  private:
    void apply(const WheelVoltages& command) override;
    void stop() override;

    Motor& left;
    Motor& right;
};

}  // namespace rz
