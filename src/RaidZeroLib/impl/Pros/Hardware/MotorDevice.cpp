#include "RaidZeroLib/impl/Pros/Hardware/MotorDevice.hpp"

#include <algorithm>
#include <cmath>

#include "pros/motors.h"

namespace rz {

namespace {

pros::motor_gearset_e_t toGearset(MotorDevice::Cartridge cartridge) {
    switch (cartridge) {
        case MotorDevice::Cartridge::Red:
            return pros::E_MOTOR_GEAR_RED;
        case MotorDevice::Cartridge::Green:
            return pros::E_MOTOR_GEAR_GREEN;
        case MotorDevice::Cartridge::Blue:
            return pros::E_MOTOR_GEAR_BLUE;
    }
    return pros::E_MOTOR_GEAR_GREEN;
}

constexpr double MAX_MILLIVOLTS = 12000.0;

// The way a V5 motor's output shaft turns for a positive command when it is not reversed in PROS.
constexpr Direction V5_POSITIVE = Direction::Clockwise;

double sign(MotorDevice::Config config) { return config.positive == V5_POSITIVE ? 1.0 : -1.0; }

}  // namespace

MotorDevice::MotorDevice(std::uint8_t port, Config config) : Device(port, "MotorDevice"), config(config) {}

void MotorDevice::setVoltage(Voltage voltage) {
    const double millivolts =
        std::clamp(sign(config) * voltage.in(au::milli(au::volts)), -MAX_MILLIVOLTS, MAX_MILLIVOLTS);
    pros::c::motor_move_voltage(static_cast<std::int8_t>(port()), static_cast<std::int32_t>(std::lround(millivolts)));
}

bool MotorDevice::poll() {
    const auto motorPort = static_cast<std::int8_t>(port());
    const double degrees = pros::c::motor_get_position(motorPort);
    const double rpm = pros::c::motor_get_actual_velocity(motorPort);
    if (std::isinf(degrees) || std::isinf(rpm)) {
        return false;
    }
    position = au::degrees(sign(config) * degrees);
    speed = (au::revolutions / au::minute)(sign(config) * rpm);
    return true;
}

void MotorDevice::onConnect() {
    const auto motorPort = static_cast<std::int8_t>(port());
    pros::c::motor_set_gearing(motorPort, toGearset(config.cartridge));
    pros::c::motor_set_encoder_units(motorPort, pros::E_MOTOR_ENCODER_DEGREES);
}

}  // namespace rz
