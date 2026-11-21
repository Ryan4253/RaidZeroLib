#include "main.h"

#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/ProsPlatform.hpp"

// Runtime smoke test for real hardware (excluded from the library build).
// Shows tick count, measured tick period and a sleepFor() heartbeat on the brain screen.

namespace {

rz::Task<> heartbeat() {
    for (int beats = 0;; ++beats) {
        co_await rz::sleepFor(au::seconds(1.0));
        pros::lcd::print(2, "heartbeat: %d", beats);
    }
}

rz::Task<> tickMonitor(rz::Runtime& runtime) {
    double worstMs = 0;
    for (;;) {
        co_await rz::estimatesReady();
        const double dtMs = rz::dt().in(au::milli(au::seconds));
        if (runtime.tickCount() > 1 && dtMs > worstMs) {
            worstMs = dtMs;
        }
        if (runtime.tickCount() % 50 == 0) {
            pros::lcd::print(0, "tick %llu", static_cast<unsigned long long>(runtime.tickCount()));
            pros::lcd::print(1, "dt %.2f ms  worst %.2f ms", dtMs, worstMs);
        }
    }
}

void runtimeTask(void*) {
    static rz::ProsPlatform platform;
    static rz::Runtime runtime{platform};
    rz::run(runtime, rz::allOf(heartbeat(), tickMonitor(runtime)));
}

}  // namespace

void initialize() {
    pros::lcd::initialize();
    pros::Task{runtimeTask, nullptr, "rz runtime"};
}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void opcontrol() {
    while (true) {
        pros::delay(20);
    }
}
