#pragma once
#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief V5 Inertial Sensor, read as a continuous heading (counterclockwise positive).
 *
 * Calibration starts automatically when the sensor connects (and again after a reconnect) and takes
 * about two seconds. While calibrating, `connected()` is false and `delta()` is zero.
 */
class InertialSensor final : public Device, public Sensor<Angle> {
  public:
    struct Config {
        bool reversed = false;  ///< set if the sensor is mounted upside down
    };

    explicit InertialSensor(std::uint8_t port) : InertialSensor(port, Config{}) {}
    InertialSensor(std::uint8_t port, Config config);

    [[nodiscard]] bool connected() const override;
    [[nodiscard]] bool calibrating() const;

  protected:
    [[nodiscard]] Angle raw() const override;
    [[nodiscard]] std::uint32_t epoch() const override { return deviceEpoch(); }

  private:
    bool poll() override;
    void onConnect() override;

    Config config;
    Angle heading{};
    bool isCalibrating = false;
};

}  // namespace rz
