#pragma once
#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/// @brief V5 Rotation Sensor. Reads continuous (multi-turn) angle.
class RotationSensor final : public Device, public Sensor<Angle> {
  public:
    struct Config {
        bool reversed = false;
        Duration dataRate = au::milli(au::seconds)(10.0);  ///< 5 ms minimum
    };

    explicit RotationSensor(std::uint8_t port) : RotationSensor(port, Config{}) {}
    RotationSensor(std::uint8_t port, Config config);

    [[nodiscard]] bool connected() const override { return deviceConnected(); }

  protected:
    [[nodiscard]] Angle raw() const override;
    [[nodiscard]] std::uint32_t epoch() const override { return deviceEpoch(); }

  private:
    bool poll() override;
    void onConnect() override;

    Config config;
    Angle position{};
};

}  // namespace rz
