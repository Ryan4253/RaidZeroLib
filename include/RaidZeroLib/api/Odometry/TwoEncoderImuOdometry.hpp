#pragma once
#include "RaidZeroLib/api/Geometry/Rotation.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Odometry/Odometry.hpp"

namespace rz {

/**
 * @brief A wheel that rolls forward and one that rolls sideways, with the heading from an inertial sensor.
 *
 * The pose tracks the robot's tracking center, the point the offsets are measured from: usually the center of
 * rotation.
 */
class TwoEncoderImuOdometry final : public Odometry {
  public:
    struct Config {
        /// How far the forward wheel is left of the tracking center; right is negative.
        Length forwardOffset{};
        /// How far the sideways wheel is in front of the tracking center; behind is negative.
        Length sidewaysOffset{};
    };

    /// @param heading Counterclockwise positive, e.g. an `InertialSensor`.
    TwoEncoderImuOdometry(Sensor<Length>& forward, Sensor<Length>& sideways, Sensor<Rotation>& heading, Config config);

  protected:
    [[nodiscard]] Twist displacement() override;

  private:
    Sensor<Length>& forward;
    Sensor<Length>& sideways;
    Sensor<Rotation>& heading;
    Config config;
};

}  // namespace rz
