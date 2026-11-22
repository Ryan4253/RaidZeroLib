#include "RaidZeroLib/api/Chassis/DriverControl.hpp"

#include <cmath>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

const Voltage FULL = au::volts(12.0);

double shape(double input, double deadband, const StickCurve& curve) {
    if (std::abs(input) < deadband) {
        return 0.0;
    }
    return curve ? curve(input) : input;
}

}  // namespace

Task<> arcade(SkidSteerChassis& chassis, const Controller& controller, ArcadeConfig config) {
    SkidSteerChassis::Lease drive = chassis.take();
    for (;;) {
        const double throttle =
            shape(controller.stick(Controller::Stick::LeftY), config.deadband, config.throttleCurve);
        const double turn = shape(controller.stick(Controller::Stick::RightX), config.deadband, config.turnCurve);
        // The chassis scales both sides down together if this exceeds full voltage.
        drive.apply({.left = FULL * (throttle + turn), .right = FULL * (throttle - turn)});
        co_await estimatorsUpdated();
    }
}

Task<> tank(SkidSteerChassis& chassis, const Controller& controller, TankConfig config) {
    SkidSteerChassis::Lease drive = chassis.take();
    for (;;) {
        drive.apply(
            {.left = FULL * shape(controller.stick(Controller::Stick::LeftY), config.deadband, config.curve),
             .right = FULL * shape(controller.stick(Controller::Stick::RightY), config.deadband, config.curve)});
        co_await estimatorsUpdated();
    }
}

}  // namespace rz
