#pragma once
#include <functional>
#include <vector>

#include "RaidZeroLib/api/Runtime/Component.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/// @brief Everything that makes up a robot program.
struct RobotConfig {
    std::vector<std::reference_wrapper<Component>> components = {};
    std::function<Task<>()> autonomous = {};
    std::function<Task<>()> driver = {};
    std::function<Task<>()> disabled = {};
    /// How long without a tick before `rz::start`'s watchdog ends the program. Zero disables it.
    Duration watchdogTimeout = au::milli(au::seconds)(100.0);
};

/**
 * @brief The whole robot program as one task. Never returns.
 *
 * - Validates device ports and components (throws `std::logic_error` on a mistake).
 * - Runs every component's loop for the whole program, across all competition modes.
 * - Runs the coroutine for whichever mode field control is in. The mode is read at the start of every tick; when
 *   it changes, the running mode's coroutine is cancelled (its RAII cleanup runs) and the new mode's starts. A
 *   mode coroutine that finishes early is not restarted. Any mode may be left empty.
 *
 * `rz::start` runs this on the brain; tests and simulations run it with `runtime.run(robot(config))`.
 */
[[nodiscard]] Task<> robot(RobotConfig config);

}  // namespace rz
