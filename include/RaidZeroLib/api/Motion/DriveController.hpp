#pragma once
#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Control/Pid.hpp"
#include "RaidZeroLib/api/Control/Settled.hpp"
#include "RaidZeroLib/api/Geometry/Rotation.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief Drives a skid-steer robot straight for a distance, with a PID on the distance and another holding the
 * heading it started at.
 *
 * Construct one per robot with its tuning, and pass the chassis to each drive:
 *
 *     DriveController drive{odometry.distance(), odometry.heading(), {...}};
 *     co_await drive.distance(chassis, au::inches(24.0));
 *     co_await anyOf(drive.distance(chassis, au::inches(-12.0)), sleepFor(au::seconds(1.0)));  // with a timeout
 */
class DriveController {
  public:
    struct Config {
        Pid<Length, Voltage>::Config distancePid;
        /// When the drive is done, e.g. within 1 cm for 100 ms.
        Settled<Length>::Config settle;
        /// Keeps the robot pointing the way it started. Zero gains drive without correcting the heading.
        Pid<Angle, Voltage>::Config headingPid{};
        /// The most voltage used for driving forward; the heading correction comes on top.
        Voltage maxVoltage = au::volts(12.0);
    };

    /// @param travelled How far the robot has driven forward, e.g. `odometry.distance()` or a `TrackingWheel`.
    /// @param heading Counterclockwise positive, e.g. `odometry.heading()` or an `InertialSensor`.
    DriveController(Sensor<Length>& travelled, Sensor<Rotation>& heading, Config config)
        : travelled(travelled), heading(heading), config(config) {}

    /// @brief Drives `distance` straight ahead (backward if negative) from where the robot is. Finishes once
    /// settled.
    [[nodiscard]] Task<> distance(SkidSteerChassis& chassis, Length distance);

  private:
    Sensor<Length>& travelled;
    Sensor<Rotation>& heading;
    Config config;
};

}  // namespace rz
