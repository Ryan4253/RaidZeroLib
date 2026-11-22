#pragma once
#include <cstdint>

#include "RaidZeroLib/api/Runtime/Component.hpp"

namespace rz {

/**
 * @brief Base for anything plugged into a V5 smart port. The only layer that talks to hardware.
 *
 * - A component that polls its hardware at `tickStarted()`, so every reading is this tick's by `sensorsUpdated()`.
 *   It is only polled while `rz::robot` (or `Component::runAll()`) runs.
 * - A failed read keeps the last good values and marks the device disconnected (logged once).
 * - `onConnect()` applies configuration on the first connection and again after every reconnect,
 *   since devices lose their settings when they power-cycle.
 * - Constructors only store configuration, so devices can be globals in any file.
 */
class Device : public Component {
  public:
    [[nodiscard]] std::uint8_t port() const noexcept { return port_; }

    /// @brief Whether this tick's read succeeded.
    [[nodiscard]] bool deviceConnected() const noexcept { return connected_; }

    /// @brief Increments on every (re)connection.
    [[nodiscard]] std::uint32_t deviceEpoch() const noexcept { return epoch_; }

    /// @brief Throws `std::runtime_error` if two devices are constructed on the same port.
    static void validatePorts();

  protected:
    /// @param kind Human-readable device type, used as the component name in log messages (e.g. "RotationSensor").
    Device(std::uint8_t port, std::string_view kind);
    ~Device() override;

    /// @brief Reads the hardware into cached members. Returns false if the read failed (keep old values).
    virtual bool poll() = 0;

    /// @brief Applies configuration. Called when the device first connects and after every reconnect.
    virtual void onConnect() {}

  private:
    Task<> loop() final;

    /// @brief Polls once and tracks connecting, disconnecting and reconnecting.
    void refresh();

    std::uint8_t port_;
    bool connected_ = false;
    bool reportedMissing = false;
    std::uint32_t epoch_ = 0;

    Device* nextDevice = nullptr;  // intrusive list of all devices, for port validation
};

}  // namespace rz
