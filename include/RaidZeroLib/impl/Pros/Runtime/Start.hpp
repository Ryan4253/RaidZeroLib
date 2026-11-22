#pragma once
#include "RaidZeroLib/api/Runtime/Robot.hpp"

namespace rz {

/**
 * @brief Starts RaidZeroLib on the brain. Call once from `initialize()`.
 *
 * Runs `robot(config)` on its own PROS task and returns immediately. If anything escapes the robot program
 * (a configuration error, a bug), the error is logged and the program ends, which stops the hardware; restart
 * the program to try again.
 *
 * A watchdog task also checks that the runtime keeps ticking. If no tick starts for `config.watchdogTimeout`
 * (something is blocking the loop), it logs where the last resumed coroutine was waiting and ends the program.
 *
 * Only `initialize()` needs defining: PROS provides empty defaults for `autonomous()`, `opcontrol()`,
 * `disabled()` and `competition_initialize()`, and the runtime reads the competition mode from field control.
 */
void start(RobotConfig config);

}  // namespace rz
