#include "RaidZeroLib/api/Motion/TurnController.hpp"

#include <algorithm>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

Task<> TurnController::to(SkidSteerChassis& chassis, Rotation target) {
    SkidSteerChassis::Lease drive = chassis.take();

    Pid<Angle, Voltage> pid{config.pid};
    Settled<Angle> settled{config.settle};
    for (;;) {
        const Angle error = (target - heading.get()).Theta();  // the short way, in (-180°, 180°]
        if (settled.update(error, now())) {
            co_return;  // releasing the lease stops the motors
        }
        const Voltage output = std::clamp(pid.update(error, dt()), -config.maxVoltage, config.maxVoltage);
        drive.apply({.left = -output, .right = output});  // counterclockwise: left back, right forward
        co_await estimatorsUpdated();
    }
}

}  // namespace rz
