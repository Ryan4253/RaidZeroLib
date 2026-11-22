#pragma once
#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Hardware/Direction.hpp"
#include "RaidZeroLib/api/Hardware/Motor.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/// @brief V5 Smart Motor. Its built-in encoder is exposed as sensors on the same snapshot.
class MotorDevice final : public Device, public Motor {
  public:
    enum class Cartridge {
        Red,    ///< 100 rpm
        Green,  ///< 200 rpm
        Blue,   ///< 600 rpm
    };

    struct Config {
        Cartridge cartridge = Cartridge::Green;
        /// The way the output shaft turns for a positive voltage, and the way the encoder counts up.
        Direction positive = Direction::Counterclockwise;
    };

    explicit MotorDevice(std::uint8_t port) : MotorDevice(port, Config{}) {}
    MotorDevice(std::uint8_t port, Config config);

    void setVoltage(Voltage voltage) override;
    [[nodiscard]] bool connected() const override { return deviceConnected(); }

    /// @brief Output shaft angle (after the cartridge).
    [[nodiscard]] Sensor<Angle>& encoder() noexcept { return encoderSensor; }

    /// @brief Output shaft velocity as estimated by the motor.
    [[nodiscard]] Sensor<AngularVelocity>& velocity() noexcept { return velocitySensor; }

  private:
    class Encoder final : public Sensor<Angle> {
      public:
        explicit Encoder(const MotorDevice& motor) : motor(motor) {}
        [[nodiscard]] bool connected() const override { return motor.deviceConnected(); }

      protected:
        [[nodiscard]] Angle raw() const override {
            motor.refresh();
            return motor.position;
        }
        [[nodiscard]] std::uint32_t epoch() const override { return motor.deviceEpoch(); }

      private:
        const MotorDevice& motor;
    };

    class Velocity final : public Sensor<AngularVelocity> {
      public:
        explicit Velocity(const MotorDevice& motor) : motor(motor) {}
        [[nodiscard]] bool connected() const override { return motor.deviceConnected(); }

      protected:
        [[nodiscard]] AngularVelocity raw() const override {
            motor.refresh();
            return motor.speed;
        }
        [[nodiscard]] std::uint32_t epoch() const override { return motor.deviceEpoch(); }

      private:
        const MotorDevice& motor;
    };

    bool poll() override;
    void onConnect() override;

    Config config;
    Angle position{};
    AngularVelocity speed{};
    Encoder encoderSensor{*this};
    Velocity velocitySensor{*this};
};

}  // namespace rz
