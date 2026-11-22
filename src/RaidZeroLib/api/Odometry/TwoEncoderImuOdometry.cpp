#include "RaidZeroLib/api/Odometry/TwoEncoderImuOdometry.hpp"

namespace rz {

TwoEncoderImuOdometry::TwoEncoderImuOdometry(Sensor<Length>& forward, Sensor<Length>& sideways,
                                             Sensor<Rotation>& heading, Config config)
    : Odometry("TwoEncoderImuOdometry"), forward(forward), sideways(sideways), heading(heading), config(config) {}

Twist TwoEncoderImuOdometry::displacement() {
    const double turn = heading.delta().Theta().in(au::radians);
    // Turning sweeps each wheel along by its offset times the turn, without the robot moving.
    const Length forwardDistance = forward.delta() + config.forwardOffset * turn;
    const Length sidewaysDistance = sideways.delta() - config.sidewaysOffset * turn;
    return {forwardDistance, sidewaysDistance, au::radians(turn)};
}

}  // namespace rz
