#pragma once
#include "RaidZeroLib/api/Hardware/Controller.hpp"

namespace rz {

/// @brief The master or partner V5 controller, read through PROS.
class ProsController final : public Controller {
  public:
    enum class Id { Master, Partner };

    explicit ProsController(Id id);

  private:
    [[nodiscard]] State read() override;

    Id id;
};

}  // namespace rz
