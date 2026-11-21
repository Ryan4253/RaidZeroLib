#pragma once
#include <cstdint>

#include "RaidZeroLib/api/Hardware/Sensor.hpp"

namespace rz {

/// @brief A sensor whose reading and connection are set directly, for tests.
template <class T>
class SimulationSensor final : public Sensor<T> {
  public:
    void set(T value) { reading = value; }

    void disconnect() { isConnected = false; }

    /// @brief Reconnects, optionally with a new reading (as if the device power-cycled).
    void reconnect(T value) {
        reading = value;
        isConnected = true;
        ++connectionEpoch;
    }

    [[nodiscard]] bool connected() const override { return isConnected; }

  protected:
    [[nodiscard]] T raw() const override { return reading; }
    [[nodiscard]] std::uint32_t epoch() const override { return connectionEpoch; }

  private:
    T reading{};
    bool isConnected = true;
    std::uint32_t connectionEpoch = 0;
};

}  // namespace rz
