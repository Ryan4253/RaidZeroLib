#include "RaidZeroLib/api/Motion/DriveController.hpp"

#include <algorithm>

#include "RaidZeroLib/api/Hardware/SensorView.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

Task<> DriveController::distance(SkidSteerChassis& chassis, Length distance) {
    SkidSteerChassis::Lease drive = chassis.take();

    SensorView<Length> driven{travelled};  // measured from where this drive starts
    const Rotation startHeading = heading.get();

    Pid<Length, Voltage> distancePid{config.distancePid};
    Pid<Angle, Voltage> headingPid{config.headingPid};
    Settled<Length> settled{config.settle};
    for (;;) {
        const Length error = distance - driven.get();
        if (settled.update(error, now())) {
            co_return;  // releasing the lease stops the motors
        }
        const Voltage forward = std::clamp(distancePid.update(error, dt()), -config.maxVoltage, config.maxVoltage);
        // Positive when the robot has turned clockwise of where it started: turn back counterclockwise.
        const Voltage turn = headingPid.update((startHeading - heading.get()).Theta(), dt());
        drive.apply({.left = forward - turn, .right = forward + turn});
        co_await estimatorsUpdated();
    }
}

}  // namespace rz
