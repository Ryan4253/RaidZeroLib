#include "RaidZeroLib/impl/Pros/Hardware/InertialSensor.hpp"

#include <cmath>

#include "pros/error.h"
#include "pros/imu.h"

namespace rz {

InertialSensor::InertialSensor(std::uint8_t port, Config config) : Device(port, "InertialSensor"), config(config) {}

bool InertialSensor::connected() const { return deviceConnected() && !isCalibrating; }

bool InertialSensor::calibrating() const {
    refresh();
    return isCalibrating;
}

Angle InertialSensor::raw() const {
    refresh();
    return heading;
}

bool InertialSensor::poll() {
    const auto status = pros::c::imu_get_status(port());
    if (status == pros::E_IMU_STATUS_ERROR) {
        return false;
    }
    isCalibrating = (status & pros::E_IMU_STATUS_CALIBRATING) != 0;
    if (isCalibrating) {
        return true;  // present, but readings are not valid yet; keep the last heading
    }

    const double degreesClockwise = pros::c::imu_get_rotation(port());
    if (std::isinf(degreesClockwise)) {
        return false;
    }
    const double sign = config.reversed ? 1.0 : -1.0;  // the IMU reports clockwise-positive
    heading = au::degrees(sign * degreesClockwise);
    return true;
}

void InertialSensor::onConnect() {
    pros::c::imu_reset(port());  // non-blocking: starts calibration
    isCalibrating = true;
}

}  // namespace rz
