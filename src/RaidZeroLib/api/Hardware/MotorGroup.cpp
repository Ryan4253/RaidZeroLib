#include "RaidZeroLib/api/Hardware/MotorGroup.hpp"

#include <algorithm>
#include <stdexcept>

namespace rz {

MotorGroup::MotorGroup(std::initializer_list<std::reference_wrapper<Motor>> motors) : motors(motors) {
    if (this->motors.empty()) {
        throw std::invalid_argument("MotorGroup needs at least one motor");
    }
}

void MotorGroup::setVoltage(Voltage voltage) {
    for (Motor& motor : motors) {
        motor.setVoltage(voltage);
    }
}

bool MotorGroup::connected() const {
    return std::ranges::any_of(motors, [](const Motor& motor) { return motor.connected(); });
}

}  // namespace rz
