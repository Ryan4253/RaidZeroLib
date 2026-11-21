#include "RaidZeroLib/impl/Simulation/Hardware/SimulationMotor.hpp"

#include <algorithm>
#include <cmath>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

namespace {

constexpr double MAX_VOLTS = 12.0;

}  // namespace

SimulationMotor::SimulationMotor(Config config) : config(config) { lastUpdate = Runtime::current().now(); }

void SimulationMotor::setVoltage(Voltage voltage) {
    advance();  // integrate up to now with the old voltage before changing it
    applied = isConnected ? au::volts(std::clamp(voltage.in(au::volts), -MAX_VOLTS, MAX_VOLTS)) : Voltage{};
}

void SimulationMotor::setConnected(bool connected) {
    advance();
    if (connected && !isConnected) {
        ++connectionEpoch;
        position = Angle{};
    }
    isConnected = connected;
    if (!isConnected) {
        applied = Voltage{};
    }
}

void SimulationMotor::advance() const {
    const Time now = Runtime::current().now();
    const double dt = (now - lastUpdate).in(au::seconds);
    lastUpdate = now;
    if (dt <= 0) {
        return;
    }

    // dω/dt = (ω∞ - ω) / τ with ω∞ = (V / 12 V) · free speed, solved exactly over dt.
    const double tau = config.timeConstant.in(au::seconds);
    const double target = applied.in(au::volts) / MAX_VOLTS * config.freeSpeed.in(au::radians / au::second);
    const double initial = speed.in(au::radians / au::second);
    const double decay = std::exp(-dt / tau);

    speed = (au::radians / au::second)(target + (initial - target) * decay);
    position += au::radians(target * dt + (initial - target) * tau * (1.0 - decay));
}

}  // namespace rz
