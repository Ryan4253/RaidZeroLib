#include "RaidZeroLib/impl/Pros/Hardware/RotationSensor.hpp"

#include "pros/error.h"
#include "pros/rotation.h"

namespace rz {

namespace {

// The way the shaft turns, seen from the sensor's front face, for the angle to count up when not reversed in PROS.
constexpr Direction V5_POSITIVE = Direction::Clockwise;

}  // namespace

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
    const double sign = config.positive == V5_POSITIVE ? 1.0 : -1.0;
    position = au::degrees(sign * centidegrees / 100.0);
    return true;
}

}  // namespace rz
