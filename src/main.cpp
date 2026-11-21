#include "main.h"
#include "RaidZeroLib/api/Geometry/Pose.hpp"
#include "RaidZeroLib/api/Pathing/PiecewiseCubicBezier.hpp"

// Placeholder entry points until the rz runtime exists. Excluded from the library build.

void initialize() {
    pros::lcd::initialize();
}

void disabled() {
}

void competition_initialize() {
}

void autonomous() {
}

void opcontrol() {
    const rz::Pose start{au::inches(0.0), au::inches(0.0), au::degrees(0.0)};
    pros::lcd::print(0, "RaidZeroLib: x=%.2f in", start.X().in(au::inches));
    while (true) {
        pros::delay(20);
    }
}
