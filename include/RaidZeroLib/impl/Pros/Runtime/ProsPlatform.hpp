#pragma once
#include "RaidZeroLib/api/Runtime/Platform.hpp"

namespace rz {

/// @brief Platform backed by the PROS clock and scheduler.
class ProsPlatform final : public Platform {
  public:
    [[nodiscard]] Time now() const override;
    void sleepUntil(Time time) override;
};

}  // namespace rz
