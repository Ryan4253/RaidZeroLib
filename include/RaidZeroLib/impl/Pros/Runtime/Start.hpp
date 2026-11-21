#pragma once
#include "RaidZeroLib/api/Runtime/Competition.hpp"

namespace rz {

/**
 * @brief Starts RaidZeroLib on the brain. Call once from `initialize()`.
 *
 * Validates device ports (throws on duplicates), then runs `competition(modes)` on its own PROS task.
 * Only `initialize()` needs defining: PROS provides empty defaults for `autonomous()`, `opcontrol()`,
 * `disabled()` and `competition_initialize()`, and the runtime reads the competition mode from field control.
 */
void start(CompetitionModes modes);

}  // namespace rz
