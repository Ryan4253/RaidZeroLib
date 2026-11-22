#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"

#include <algorithm>

namespace rz {

namespace {

const Voltage MAX_VOLTAGE = au::volts(12.0);

}  // namespace

SkidSteerChassis::SkidSteerChassis(Motor& left, Motor& right) : Chassis("SkidSteerChassis"), left(left), right(right) {}

void SkidSteerChassis::apply(const WheelVoltages& command) {
    const Voltage largest = std::max(au::abs(command.left), au::abs(command.right));
    const double scale = largest > MAX_VOLTAGE ? MAX_VOLTAGE / largest : 1.0;
    left.setVoltage(command.left * scale);
    right.setVoltage(command.right * scale);
}

void SkidSteerChassis::stop() {
    left.setVoltage(Voltage{});
    right.setVoltage(Voltage{});
}

}  // namespace rz
