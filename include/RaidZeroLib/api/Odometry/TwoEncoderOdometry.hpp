#pragma once
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Odometry/Odometry.hpp"

namespace rz {

/**
 * @brief Left and right wheels that roll forward. Assumes the robot never slides sideways.
 *
 * The pose tracks the point midway between the two wheels.
 */
class TwoEncoderOdometry final : public Odometry {
  public:
    struct Config {
        /// Between the left and right wheels.
        Length trackWidth{};
    };

    /// @throws std::invalid_argument if the track width is not positive.
    TwoEncoderOdometry(Sensor<Length>& left, Sensor<Length>& right, Config config);

  protected:
    [[nodiscard]] Twist displacement() override;

  private:
    Sensor<Length>& left;
    Sensor<Length>& right;
    Config config;
};

}  // namespace rz
