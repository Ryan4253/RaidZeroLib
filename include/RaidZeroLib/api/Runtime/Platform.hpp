#pragma once
#include "RaidZeroLib/api/Runtime/Time.hpp"

namespace rz {

/**
 * @brief The two things the runtime needs from the outside world: a clock and a way to wait.
 *
 * `impl/Pros/ProsPlatform` implements this on the V5; `impl/Simulation/SimulationPlatform` is a fake clock
 * for host tests, where waiting simply advances time.
 */
class Platform {
  public:
    virtual ~Platform() = default;

    /// @brief Monotonic time.
    [[nodiscard]] virtual Duration now() const = 0;

    /// @brief Blocks until `now() >= time`. Returns immediately if that time has passed.
    virtual void sleepUntil(Duration time) = 0;
};

}  // namespace rz
