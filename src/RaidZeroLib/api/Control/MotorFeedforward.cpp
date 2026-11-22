#include "RaidZeroLib/api/Control/MotorFeedforward.hpp"

namespace rz {

Voltage MotorFeedforward::compute(AngularVelocity velocity, AngularAcceleration acceleration) const {
    Voltage friction{};
    if (velocity > AngularVelocity{}) {
        friction = gains.staticFriction;
    } else if (velocity < AngularVelocity{}) {
        friction = -gains.staticFriction;
    }
    return friction + gains.velocity * velocity + gains.acceleration * acceleration;
}

}  // namespace rz
