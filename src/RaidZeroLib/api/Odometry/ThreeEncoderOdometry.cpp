#include "RaidZeroLib/api/Odometry/ThreeEncoderOdometry.hpp"

#include <stdexcept>

namespace rz {

ThreeEncoderOdometry::ThreeEncoderOdometry(Sensor<Length>& left, Sensor<Length>& right, Sensor<Length>& sideways,
                                           Config config)
    : Odometry("ThreeEncoderOdometry"), left(left), right(right), sideways(sideways), config(config) {
    if (config.trackWidth <= Length{}) {
        throw std::invalid_argument("ThreeEncoderOdometry needs a positive track width");
    }
}

Twist ThreeEncoderOdometry::displacement() {
    const Length leftDistance = left.delta();
    const Length rightDistance = right.delta();
    const Angle turn = au::radians((rightDistance - leftDistance).in(au::meters) / config.trackWidth.in(au::meters));
    // Turning sweeps the sideways wheel along by its offset times the turn, without the robot moving sideways.
    const Length sidewaysDistance = sideways.delta() - config.sidewaysOffset * turn.in(au::radians);
    return {(leftDistance + rightDistance) / 2.0, sidewaysDistance, turn};
}

}  // namespace rz
