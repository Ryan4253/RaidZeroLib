#pragma once
#include <functional>

#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"
#include "RaidZeroLib/api/Hardware/Controller.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"

// Driver control schemes for a skid-steer drive. Each drives the chassis from the controller every tick and never
// finishes: use `anyOf` for anything that should interrupt it, e.g.
// `co_await anyOf(arcade(chassis, master), master.nextPress(Controller::Button::A))`.
namespace rz {

/// @brief Shapes a stick input. Takes and returns a value from -1 to 1, e.g. `[](double x) { return x * x * x; }`
/// for finer control at low speeds.
using StickCurve = std::function<double(double)>;

struct ArcadeConfig {
    /// Stick values closer to 0 than this read as 0, so a stick that does not quite center does not creep.
    double deadband = 0.05;
    /// Applied after the deadband. Empty means linear.
    StickCurve throttleCurve = {};
    StickCurve turnCurve = {};
};

/// @brief The left stick's vertical axis drives; the right stick's horizontal axis turns (pushing right turns
/// clockwise).
[[nodiscard]] Task<> arcade(SkidSteerChassis& chassis, const Controller& controller, ArcadeConfig config = {});

struct TankConfig {
    /// Stick values closer to 0 than this read as 0, so a stick that does not quite center does not creep.
    double deadband = 0.05;
    /// Applied to both sticks after the deadband. Empty means linear.
    StickCurve curve = {};
};

/// @brief The left stick's vertical axis drives the left side; the right stick's vertical axis drives the right.
[[nodiscard]] Task<> tank(SkidSteerChassis& chassis, const Controller& controller, TankConfig config = {});

}  // namespace rz
