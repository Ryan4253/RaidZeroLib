#include "RaidZeroLib/api/Odometry/TwoEncoderOdometry.hpp"

#include <stdexcept>

namespace rz {

TwoEncoderOdometry::TwoEncoderOdometry(Sensor<Length>& left, Sensor<Length>& right, Config config)
    : Odometry("TwoEncoderOdometry"), left(left), right(right), config(config) {
    if (config.trackWidth <= Length{}) {
        throw std::invalid_argument("TwoEncoderOdometry needs a positive track width");
    }
}

Twist TwoEncoderOdometry::displacement() {
    const Length leftDistance = left.delta();
    const Length rightDistance = right.delta();
    const Angle turn = au::radians((rightDistance - leftDistance).in(au::meters) / config.trackWidth.in(au::meters));
    return {(leftDistance + rightDistance) / 2.0, Length{}, turn};
}

}  // namespace rz
