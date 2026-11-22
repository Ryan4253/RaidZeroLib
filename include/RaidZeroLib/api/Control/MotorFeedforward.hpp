#pragma once
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief The voltage a motor needs to hold a velocity and acceleration, from characterization:
 * `staticFriction * sign(velocity) + velocity gain * velocity + acceleration gain * acceleration`.
 *
 * Velocities are of whatever the gains were measured on (a flywheel, a drive wheel). A drive side converts its
 * linear velocity to wheel angular velocity by dividing by the wheel radius.
 */
class MotorFeedforward {
  public:
    using AngularAcceleration = decltype(AngularVelocity{} / Duration{});
    using VelocityGain = decltype(Voltage{} / AngularVelocity{});
    using AccelerationGain = decltype(Voltage{} / AngularAcceleration{});

    struct Gains {
        /// The voltage just enough to start moving, applied in the direction of motion.
        Voltage staticFriction{};
        VelocityGain velocity{};
        AccelerationGain acceleration{};
    };

    explicit MotorFeedforward(Gains gains) : gains(gains) {}

    [[nodiscard]] Voltage compute(AngularVelocity velocity,
                                  AngularAcceleration acceleration = AngularAcceleration{}) const;

  private:
    Gains gains;
};

}  // namespace rz
