#include "RaidZeroLib/impl/Pros/Runtime/Start.hpp"

#include <cstdint>
#include <cstdlib>
#include <exception>
#include <source_location>
#include <utility>

#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/api/Runtime/Watchdog.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/ProsPlatform.hpp"
#include "pros/rtos.hpp"

namespace rz {

namespace {

constexpr std::uint32_t WATCHDOG_POLL_MILLISECONDS = 20;
// Above the runtime task so it still runs while the runtime is stuck; below the PROS system daemon
// (TASK_PRIORITY_MAX - 2) so it never delays device I/O or competition handling.
constexpr std::uint32_t WATCHDOG_PRIORITY = TASK_PRIORITY_MAX - 3;

}  // namespace

void start(RobotConfig config) {
    static bool started = false;
    if (started) {
        Log::error("rz::start called more than once; ignoring");
        return;
    }
    started = true;

    // Shared by the runtime task and the watchdog task, for the whole program.
    static ProsPlatform platform;
    static Watchdog watchdog{config.watchdogTimeout};
    static Runtime runtime{platform, {.watchdog = &watchdog}};
    static RobotConfig robotConfig;
    robotConfig = std::move(config);
    const Duration watchdogTimeout = robotConfig.watchdogTimeout;

    pros::Task{[] {
                   try {
                       runtime.run(robot(std::move(robotConfig)));
                   } catch (const std::exception& error) {
                       Log::error("RaidZeroLib stopped: {}", error.what());
                   } catch (...) {
                       Log::error("RaidZeroLib stopped: unknown error");
                   }
                   std::exit(1);  // the robot program is gone: end the user program, which stops the hardware
               },
               "RaidZeroLib runtime"};

    if (watchdogTimeout <= Duration{}) {
        return;
    }
    pros::Task{[watchdogTimeout] {
                   std::uint32_t wake = pros::millis();
                   for (;;) {
                       pros::Task::delay_until(&wake, WATCHDOG_POLL_MILLISECONDS);
                       if (watchdog.stalled(platform.now())) {
                           const std::source_location where = watchdog.lastResumed();
                           Log::error(
                               "RaidZeroLib stalled: no tick for {:.0f} ms. Something is blocking the loop "
                               "(a busy wait, pros::delay, or a loop without co_await) after resuming the "
                               "coroutine waiting at {}:{}",
                               watchdogTimeout.in(au::milli(au::seconds)), where.file_name(), where.line());
                           std::exit(1);
                       }
                   }
               },
               WATCHDOG_PRIORITY, TASK_STACK_DEPTH_DEFAULT, "RaidZeroLib watchdog"};
}

}  // namespace rz
