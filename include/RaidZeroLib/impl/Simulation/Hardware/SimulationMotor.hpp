#pragma once
#include "RaidZeroLib/api/Hardware/Motor.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief A first-order motor model: speed approaches (voltage / 12 V) × free speed with a time constant.
 *
 * State advances lazily to the runtime's current time whenever it is read or the voltage changes, so it
 * needs no loop. Voltage is held constant between changes, which makes the integration exact.
 */
class SimulationMotor final : public Motor {
  public:
    struct Config {
        AngularVelocity freeSpeed = (au::revolutions / au::minute)(200.0);
        Duration timeConstant = au::milli(au::seconds)(50.0);
    };

    SimulationMotor() : SimulationMotor(Config{}) {}
    explicit SimulationMotor(Config config);

    void setVoltage(Voltage voltage) override;
    [[nodiscard]] bool connected() const override { return isConnected; }

    /// @brief The voltage actually applied (after clamping); zero while disconnected.
    [[nodiscard]] Voltage appliedVoltage() const noexcept { return applied; }

    /// @brief Simulates unplugging / replugging. A reconnected motor's encoder restarts from zero.
    void setConnected(bool connected);

    [[nodiscard]] Sensor<Angle>& encoder() noexcept { return encoderSensor; }
    [[nodiscard]] Sensor<AngularVelocity>& velocity() noexcept { return velocitySensor; }

  private:
    class Encoder final : public Sensor<Angle> {
      public:
        explicit Encoder(const SimulationMotor& motor) : motor(motor) {}
        [[nodiscard]] bool connected() const override { return motor.isConnected; }

      protected:
        [[nodiscard]] Angle raw() const override {
            motor.advance();
            return motor.position;
        }
        [[nodiscard]] std::uint32_t epoch() const override { return motor.connectionEpoch; }

      private:
        const SimulationMotor& motor;
    };

    class Velocity final : public Sensor<AngularVelocity> {
      public:
        explicit Velocity(const SimulationMotor& motor) : motor(motor) {}
        [[nodiscard]] bool connected() const override { return motor.isConnected; }

      protected:
        [[nodiscard]] AngularVelocity raw() const override {
            motor.advance();
            return motor.speed;
        }
        [[nodiscard]] std::uint32_t epoch() const override { return motor.connectionEpoch; }

      private:
        const SimulationMotor& motor;
    };

    void advance() const;

    Config config;
    Voltage applied{};
    bool isConnected = true;
    std::uint32_t connectionEpoch = 0;

    mutable Angle position{};
    mutable AngularVelocity speed{};
    mutable Time lastUpdate{};

    Encoder encoderSensor{*this};
    Velocity velocitySensor{*this};
};

}  // namespace rz
