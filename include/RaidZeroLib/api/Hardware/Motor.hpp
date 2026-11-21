#pragma once
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief Something that turns a voltage into motion: a V5 motor, a motor group, a simulated motor,
 * a power-takeoff port, or a test mock.
 *
 * Feedback is deliberately not part of this interface. Anything that needs it takes a `Sensor<T>&`,
 * which can be a motor's built-in encoder or an external sensor.
 */
class Motor {
  public:
    Motor() = default;
    Motor(const Motor&) = delete;
    Motor& operator=(const Motor&) = delete;
    Motor(Motor&&) = delete;
    Motor& operator=(Motor&&) = delete;
    virtual ~Motor() = default;

    /// @brief Commands a voltage, clamped to the motor's range. Positive drives the mechanism forward.
    virtual void setVoltage(Voltage voltage) = 0;

    [[nodiscard]] virtual bool connected() const = 0;
};

}  // namespace rz
