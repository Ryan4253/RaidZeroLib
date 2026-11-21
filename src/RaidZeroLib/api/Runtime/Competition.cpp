#include "RaidZeroLib/api/Runtime/Competition.hpp"

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

const std::function<Task<>()>& modeTask(const CompetitionModes& modes, CompetitionMode mode) {
    switch (mode) {
        case CompetitionMode::Autonomous:
            return modes.autonomous;
        case CompetitionMode::Driver:
            return modes.driver;
        case CompetitionMode::Disabled:
            break;
    }
    return modes.disabled;
}

/// Runs the mode's coroutine (if any), then waits to be cancelled so a mode that finishes early is not restarted.
Task<> runMode(const std::function<Task<>()>& task) {
    if (task) {
        co_await task();
    }
    co_await suspendForever;
}

Task<> untilModeChanges(CompetitionMode mode) {
    for (;;) {
        // Checked first thing each tick, so a new mode is in effect before estimators and mechanisms run.
        co_await sensorsReady();
        if (Runtime::current().competitionMode() != mode) {
            co_return;
        }
    }
}

}  // namespace

Task<> competition(CompetitionModes modes) {
    for (;;) {
        const CompetitionMode mode = Runtime::current().competitionMode();
        co_await anyOf(runMode(modeTask(modes, mode)), untilModeChanges(mode));
    }
}

}  // namespace rz
