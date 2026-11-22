#pragma once
#include <optional>

#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief Whether an error has stayed within a tolerance for long enough, e.g. `Settled<Angle>` to end a turn.
 *
 * Leaving the tolerance restarts the wait, so overshooting through the target does not count as settled.
 */
template <class Error>
class Settled {
  public:
    struct Config {
        Error tolerance;
        /// How long the error must stay within the tolerance. Zero means settled as soon as it is within it.
        Duration time{};
    };

    explicit Settled(Config config) : config(config) {}

    /// @brief Whether `error` (measured at `now`) has been within the tolerance for the configured time.
    [[nodiscard]] bool update(Error error, Time now) {
        if (au::abs(error) > config.tolerance) {
            enteredAt.reset();
            return false;
        }
        if (!enteredAt) {
            enteredAt = now;
        }
        return now - *enteredAt >= config.time;
    }

    void reset() { enteredAt.reset(); }

  private:
    Config config;
    std::optional<Time> enteredAt;
};

}  // namespace rz
