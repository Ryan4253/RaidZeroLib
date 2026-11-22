#pragma once
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Odometry/Odometry.hpp"

namespace rz {

/**
 * @brief Left and right wheels that roll forward give the heading; a wheel that rolls sideways adds sideways motion.
 *
 * The pose tracks the point midway between the left and right wheels.
 */
class ThreeEncoderOdometry final : public Odometry {
  public:
    struct Config {
        /// Between the left and right wheels.
        Length trackWidth{};
        /// How far the sideways wheel is in front of the midpoint between the left and right wheels; behind is
        /// negative.
        Length sidewaysOffset{};
    };

    /// @throws std::invalid_argument if the track width is not positive.
    ThreeEncoderOdometry(Sensor<Length>& left, Sensor<Length>& right, Sensor<Length>& sideways, Config config);

  protected:
    [[nodiscard]] Twist displacement() override;

  private:
    Sensor<Length>& left;
    Sensor<Length>& right;
    Sensor<Length>& sideways;
    Config config;
};

}  // namespace rz
