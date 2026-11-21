#pragma once
#include "RaidZeroLib/api/Runtime/Platform.hpp"

namespace rz {

/// @brief Platform backed by the PROS clock and scheduler.
class ProsPlatform final : public Platform {
  public:
    [[nodiscard]] Duration now() const override;
    void sleepUntil(Duration time) override;
};

}  // namespace rz
