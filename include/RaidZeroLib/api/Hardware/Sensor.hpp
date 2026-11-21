#pragma once
#include <cstdint>
#include <limits>
#include <optional>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

/**
 * @brief A reading from hardware (or computed from other sensors).
 *
 * Sensors are long-lived objects that consumers refer to (`Sensor<Angle>&`); they are never copied.
 * Subclasses implement `raw()` and `connected()`; the soft state lives here:
 *
 * - `get()` is the reading plus a software offset set by `reset()`. The offset is shared by everyone
 *   using this sensor and never affects `delta()`.
 * - `delta()` is the change since the previous snapshot. Every reader in the same tick sees the same
 *   value; nothing is consumed. It is zero while disconnected and on the tick the sensor reconnects.
 */
template <class T>
class Sensor {
  public:
    Sensor() = default;
    Sensor(const Sensor&) = delete;
    Sensor& operator=(const Sensor&) = delete;
    Sensor(Sensor&&) = delete;
    Sensor& operator=(Sensor&&) = delete;
    virtual ~Sensor() = default;

    /// @brief Current reading including the `reset()` offset. The last good value while disconnected.
    [[nodiscard]] T get() const { return raw() + offset; }

    /// @brief Makes `get()` read `value` now. Software only; does not touch the hardware.
    void reset(T value = T{}) { offset = value - raw(); }

    /// @brief Change since the previous snapshot (covers several ticks if nobody read in between).
    [[nodiscard]] T delta() {
        sync();
        return lastDelta;
    }

    [[nodiscard]] virtual bool connected() const = 0;

  protected:
    /// @brief This tick's reading without offset; the last good value while disconnected.
    [[nodiscard]] virtual T raw() const = 0;

    /// @brief Increments every time the source reconnects. Readings across a reconnect are not comparable.
    [[nodiscard]] virtual std::uint32_t epoch() const { return 0; }

  private:
    void sync() {
        const std::uint64_t tick = Runtime::globalTickId();
        if (tick == syncedTick) {
            return;
        }
        syncedTick = tick;

        if (!connected()) {
            lastDelta = T{};
            return;
        }

        const T current = raw();
        const std::uint32_t currentEpoch = epoch();
        lastDelta = (baseline && currentEpoch == baselineEpoch) ? current - *baseline : T{};
        baseline = current;
        baselineEpoch = currentEpoch;
    }

    T offset{};
    std::optional<T> baseline;
    std::uint32_t baselineEpoch = 0;
    std::uint64_t syncedTick = std::numeric_limits<std::uint64_t>::max();
    T lastDelta{};
};

}  // namespace rz
