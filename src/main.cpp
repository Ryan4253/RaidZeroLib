#include "main.h"

#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/Start.hpp"

// Example program (excluded from the library build). Field control picks the mode; the runtime switches.
// Only initialize() is defined: PROS provides empty defaults for autonomous(), opcontrol(), disabled() and
// competition_initialize(), and the runtime reads the competition mode itself.

namespace {

rz::Task<> autonomousRoutine() {
    rz::Log::info("autonomous started");
    co_await rz::sleepFor(au::seconds(1.0));
    rz::Log::info("autonomous finished");
}

rz::Task<> driverControl() {
    rz::Duration worst{};
    for (;;) {
        co_await rz::estimatorsUpdated();
        const rz::Runtime& runtime = rz::Runtime::current();
        if (runtime.tickCount() > 1 && rz::dt() > worst) {
            worst = rz::dt();
        }
        if (runtime.tickCount() % 50 == 0) {
            pros::lcd::print(0, "tick %llu", static_cast<unsigned long long>(runtime.tickCount()));
            pros::lcd::print(1, "dt %.2f ms  worst %.2f ms", rz::dt().in(au::milli(au::seconds)),
                             worst.in(au::milli(au::seconds)));
        }
    }
}

}  // namespace

void initialize() {
    pros::lcd::initialize();
    rz::start({.autonomous = autonomousRoutine, .driver = driverControl});
}
