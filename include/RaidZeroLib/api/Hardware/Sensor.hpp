#pragma once
#include <cstdint>
#include <limits>
#include <optional>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

/**
 * @brief A reading from hardware, or computed from other sensors.
 *
 * One object per physical source, shared by reference by everything that uses it; nothing a consumer does
 * changes what another sees. A consumer that needs its own zero uses a `SensorView`.
 *
 * - `get()` is continuous: when the source power-cycles and its reading restarts, `get()` carries on from its
 *   last value instead of jumping. Motion while disconnected is not counted, and neither is motion since the
 *   last read before the restart, so something that must not lose any reads the sensor every tick.
 * - `delta()` is the change since the previous snapshot. Every reader in the same tick sees the same value;
 *   nothing is consumed. It is zero while disconnected and on the tick the sensor reconnects.
 *
 * Subclasses implement `raw()`, `connected()` and, if the source can restart, `epoch()`.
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

    /// @brief The current reading. The last good value while disconnected.
    [[nodiscard]] T get() {
        sync();
        return raw() + continuity;
    }

    /// @brief Change since the previous snapshot (covers several ticks if nobody read in between).
    [[nodiscard]] T delta() {
        sync();
        return lastDelta;
    }

    [[nodiscard]] virtual bool connected() const = 0;

  protected:
    /// @brief This tick's reading from the source; the last good value while disconnected. May restart
    /// after a reconnect.
    [[nodiscard]] virtual T raw() const = 0;

    /// @brief Increments every time the source reconnects. Readings across a reconnect are not comparable.
    [[nodiscard]] virtual std::uint32_t epoch() const { return 0; }

  private:
    // Takes this tick's snapshot, once, on the first get() or delta() of the tick.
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
        if (baseline && currentEpoch != baselineEpoch) {
            continuity += *baseline - current;  // the reading restarted: keep get() where it was
        }
        lastDelta = (baseline && currentEpoch == baselineEpoch) ? current - *baseline : T{};
        baseline = current;
        baselineEpoch = currentEpoch;
    }

    T continuity{};  // absorbs restarts after a power cycle; never set by consumers
    std::optional<T> baseline;
    std::uint32_t baselineEpoch = 0;
    std::uint64_t syncedTick = std::numeric_limits<std::uint64_t>::max();
    T lastDelta{};
};

}  // namespace rz
