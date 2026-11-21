#pragma once
#include "RaidZeroLib/api/Runtime/Platform.hpp"

namespace rz {

/// @brief Fake clock for host tests: sleeping jumps time forward, so runs are instant and deterministic.
class SimulationPlatform final : public Platform {
  public:
    [[nodiscard]] Duration now() const override { return time; }

    void sleepUntil(Duration target) override {
        if (target > time) {
            time = target;
        }
    }

    /// @brief Advances the clock without sleeping, e.g. to simulate a slow tick.
    void advance(Duration duration) { time += duration; }

  private:
    Duration time{};
};

}  // namespace rz
