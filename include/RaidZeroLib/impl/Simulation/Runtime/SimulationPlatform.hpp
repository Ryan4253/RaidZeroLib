#pragma once
#include "RaidZeroLib/api/Runtime/Platform.hpp"

namespace rz {

/// @brief Fake clock for host tests: sleeping jumps time forward, so runs are instant and deterministic.
class SimulationPlatform final : public Platform {
  public:
    [[nodiscard]] Time now() const override { return time; }

    void sleepUntil(Time target) override {
        if (target > time) {
            time = target;
        }
    }

    [[nodiscard]] CompetitionMode competitionMode() const override { return mode; }

    void setCompetitionMode(CompetitionMode newMode) { mode = newMode; }

    /// @brief Advances the clock without sleeping, e.g. to simulate a slow tick.
    void advance(Duration duration) { time += duration; }

  private:
    Time time{};
    CompetitionMode mode = CompetitionMode::Disabled;
};

}  // namespace rz
