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
 * @brief Turns a skid-steer robot in place to face a heading, with a PID on the heading error.
 *
 * Construct one per robot with its tuning, and pass the chassis to each turn:
 *
 *     TurnController turn{odometry.heading(), {.pid = {...}, .settle = {.tolerance = au::degrees(1.0), ...}}};
 *     co_await turn.to(chassis, Rotation{au::degrees(90.0)});
 *     co_await anyOf(turn.to(chassis, Rotation{}), sleepFor(au::seconds(1.0)));  // with a timeout
 */
class TurnController {
  public:
    struct Config {
        Pid<Angle, Voltage>::Config pid;
        /// When the turn is done, e.g. within 1° for 100 ms.
        Settled<Angle>::Config settle;
        Voltage maxVoltage = au::volts(12.0);
    };

    /// @param heading Counterclockwise positive, e.g. `odometry.heading()` or an `InertialSensor`.
    TurnController(Sensor<Rotation>& heading, Config config) : heading(heading), config(config) {}

    /// @brief Turns in place to face `target`, the short way round. Finishes once settled.
    [[nodiscard]] Task<> to(SkidSteerChassis& chassis, Rotation target);

  private:
    Sensor<Rotation>& heading;
    Config config;
};

}  // namespace rz
