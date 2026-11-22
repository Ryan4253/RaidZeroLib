#pragma once
#include <functional>

#include "RaidZeroLib/api/Hardware/Sensor.hpp"

namespace rz {

/**
 * @brief One consumer's zero on a shared sensor. Resetting it affects nobody else.
 *
 * Owned by whatever needs its own reference point, e.g. a drive controller measuring the distance travelled
 * since its motion began. Starts at the sensor's reading when constructed.
 */
template <class T>
class SensorView {
  public:
    explicit SensorView(Sensor<T>& sensor) : sensor(sensor), start(sensor.get()) {}

    /// @brief The sensor's reading relative to this view's zero.
    [[nodiscard]] T get() const { return sensor.get().get() - start; }

    /// @brief Makes `get()` read `value` now.
    void reset(T value = T{}) { start = sensor.get().get() - value; }

    [[nodiscard]] T delta() const { return sensor.get().delta(); }
    [[nodiscard]] bool connected() const { return sensor.get().connected(); }

  private:
    std::reference_wrapper<Sensor<T>> sensor;
    T start;
};

}  // namespace rz
