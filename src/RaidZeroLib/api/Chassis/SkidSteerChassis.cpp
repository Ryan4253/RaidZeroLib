#include "RaidZeroLib/api/Chassis/SkidSteerChassis.hpp"

#include <algorithm>
#include <stdexcept>

namespace rz {

namespace {

const Voltage MAX_VOLTAGE = au::volts(12.0);

}  // namespace

SkidSteerChassis::Lease::~Lease() {
    if (chassis != nullptr) {
        chassis->apply({});
        chassis->taken = false;
    }
}

void SkidSteerChassis::Lease::apply(WheelVoltages command) { chassis->apply(command); }

SkidSteerChassis::Lease SkidSteerChassis::take() {
    if (taken) {
        throw std::logic_error("SkidSteerChassis: a motion started while another is still driving it");
    }
    taken = true;
    return Lease{*this};
}

void SkidSteerChassis::apply(WheelVoltages command) {
    const Voltage largest = std::max(au::abs(command.left), au::abs(command.right));
    const double scale = largest > MAX_VOLTAGE ? MAX_VOLTAGE / largest : 1.0;
    left.setVoltage(command.left * scale);
    right.setVoltage(command.right * scale);
}

}  // namespace rz
