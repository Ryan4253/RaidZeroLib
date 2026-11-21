#include "RaidZeroLib/impl/Pros/Hardware/RotationSensor.hpp"

#include <cmath>

#include "pros/error.h"
#include "pros/rotation.h"

namespace rz {

RotationSensor::RotationSensor(std::uint8_t port, Config config) : Device(port, "RotationSensor"), config(config) {}

Angle RotationSensor::raw() const {
    refresh();
    return position;
}

bool RotationSensor::poll() {
    const std::int32_t centidegrees = pros::c::rotation_get_position(port());
    if (centidegrees == PROS_ERR) {
        return false;
    }
    const double sign = config.reversed ? -1.0 : 1.0;
    position = au::degrees(sign * centidegrees / 100.0);
    return true;
}

void RotationSensor::onConnect() {
    const auto milliseconds = static_cast<std::uint32_t>(std::lround(config.dataRate.in(au::milli(au::seconds))));
    pros::c::rotation_set_data_rate(port(), milliseconds);
}

}  // namespace rz
