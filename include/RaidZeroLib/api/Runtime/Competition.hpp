#pragma once
#include <functional>

#include "RaidZeroLib/api/Runtime/Platform.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"

namespace rz {

/// @brief What to run in each competition mode. Any of them may be left empty.
struct CompetitionModes {
    std::function<Task<>()> autonomous = {};
    std::function<Task<>()> driver = {};
    std::function<Task<>()> disabled = {};
};

/**
 * @brief Runs the coroutine for whichever mode field control is in, and switches when the mode changes.
 *
 * The mode is read at the start of every tick. When it changes, the running mode's coroutine is cancelled
 * (its RAII cleanup runs) and the new mode's coroutine starts. A mode coroutine that finishes early is not
 * restarted; nothing runs until the mode changes. Never returns.
 */
[[nodiscard]] Task<> competition(CompetitionModes modes);

}  // namespace rz
