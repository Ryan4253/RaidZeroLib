#pragma once
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief The two things the runtime needs from the outside world: a clock and a way to wait.
 *
 * `impl/Pros/Runtime/ProsPlatform` implements this on the V5; `impl/Simulation/Runtime/SimulationPlatform` is a fake
 * clock for host tests, where waiting simply advances time.
 */
class Platform {
  public:
    virtual ~Platform() = default;

    /// @brief Monotonic time.
    [[nodiscard]] virtual Time now() const = 0;

    /// @brief Blocks until `now() >= time`. Returns immediately if that time has passed.
    virtual void sleepUntil(Time time) = 0;
};

}  // namespace rz
