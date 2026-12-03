#pragma once
#include <stdexcept>

#include "RaidZeroLib/api/Hardware/GearRatio.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief How far a wheel has rolled, from the encoder measuring it: an unpowered tracking wheel on a rotation
 * sensor, or a drive wheel read through its motor's encoder (`motor.encoder()`, which already accounts for the
 * cartridge).
 */
class TrackingWheel final : public Sensor<Length> {
  public:
    /// @param gears From the encoder's shaft (driving) to the wheel's (driven), e.g. `{.driving = 36, .driven = 60}`
    /// for a drive wheel geared down from its motor. Leave it out when the wheel is on the encoder's shaft.
    /// @throws std::invalid_argument if a tooth count or the diameter is not positive.
    TrackingWheel(Sensor<Angle>& encoder, Length diameter, GearRatio gears = {})
        : encoder(encoder), diameter(diameter), gears(gears) {
        if (gears.driving <= 0 || gears.driven <= 0 || diameter <= Length{}) {
            throw std::invalid_argument("a tracking wheel needs positive tooth counts and diameter");
        }
    }

    [[nodiscard]] bool connected() const override { return encoder.connected(); }

  protected:
    [[nodiscard]] Length raw() const override {
        return encoder.get().in(au::radians) * gears.drivenTurnsPerDrivingTurn() * diameter / 2.0;
    }

  private:
    Sensor<Angle>& encoder;
    Length diameter;
    GearRatio gears;
};

}  // namespace rz
