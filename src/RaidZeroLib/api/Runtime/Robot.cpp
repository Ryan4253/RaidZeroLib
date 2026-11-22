#include "RaidZeroLib/api/Runtime/Robot.hpp"

#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

const std::function<Task<>()>& modeTask(const RobotConfig& config, CompetitionMode mode) {
    switch (mode) {
        case CompetitionMode::Autonomous:
            return config.autonomous;
        case CompetitionMode::Driver:
            return config.driver;
        case CompetitionMode::Disabled:
            break;
    }
    return config.disabled;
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

Task<> robot(RobotConfig config) {
    Device::validatePorts();
    Component::validate(config.components);

    CORRAL_WITH_NURSERY(nursery) {
        for (Component& component : config.components) {
            nursery.start([&component] { return component.loop(); });
        }
        for (;;) {
            const CompetitionMode mode = Runtime::current().competitionMode();
            co_await anyOf(runMode(modeTask(config, mode)), untilModeChanges(mode));
        }
        co_return corral::join;
    };
}

}  // namespace rz
