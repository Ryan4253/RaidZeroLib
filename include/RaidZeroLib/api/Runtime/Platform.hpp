#pragma once
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/// @brief What field control (or a competition switch) currently allows the robot to do.
enum class CompetitionMode { Disabled, Autonomous, Driver };

/**
 * @brief What the runtime needs from the outside world: a clock, a way to wait, and the competition mode.
 *
 * `impl/Pros/Runtime/ProsPlatform` implements this on the V5; `impl/Simulation/Runtime/SimulationPlatform` is a fake
 * for host tests, where waiting simply advances time and the mode is set by the test.
 */
class Platform {
  public:
    virtual ~Platform() = default;

    /// @brief Monotonic time.
    [[nodiscard]] virtual Time now() const = 0;

    /// @brief Blocks until `now() >= time`. Returns immediately if that time has passed.
    virtual void sleepUntil(Time time) = 0;

    /// @brief The mode field control is in right now.
    [[nodiscard]] virtual CompetitionMode competitionMode() const = 0;
};

}  // namespace rz
