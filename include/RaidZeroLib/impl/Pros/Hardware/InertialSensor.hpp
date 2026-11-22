#pragma once
#include "RaidZeroLib/api/Geometry/Rotation.hpp"
#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief V5 Inertial Sensor, read as a heading, counterclockwise positive seen from above (ENU).
 *
 * The sensor finds which way is up while calibrating, so it can be mounted in any of its six orientations.
 *
 * Calibration starts automatically when the sensor connects (and again after a reconnect) and takes
 * about two seconds. While calibrating, `connected()` is false and `delta()` is zero.
 */
class InertialSensor final : public Device, public Sensor<Rotation> {
  public:
    explicit InertialSensor(std::uint8_t port);

    [[nodiscard]] bool connected() const override;
    [[nodiscard]] bool calibrating() const;

  protected:
    [[nodiscard]] Rotation raw() const override;
    [[nodiscard]] std::uint32_t epoch() const override { return deviceEpoch(); }

  private:
    bool poll() override;
    void onConnect() override;

    Angle heading{};
    bool isCalibrating = false;
};

}  // namespace rz
