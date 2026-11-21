#pragma once
#include <cstdint>
#include <limits>
#include <string_view>

namespace rz {

/**
 * @brief Base for anything plugged into a V5 smart port. The only layer that talks to hardware.
 *
 * - Reads are lazy: the first access in a tick calls `poll()`, later accesses that tick reuse it.
 * - A failed read keeps the last good values and marks the device disconnected (logged once).
 * - `onConnect()` applies configuration on the first connection and again after every reconnect,
 *   since devices lose their settings when they power-cycle.
 * - Constructors only store configuration, so devices can be globals in any file.
 */
class Device {
  public:
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
    Device(Device&&) = delete;
    Device& operator=(Device&&) = delete;

    [[nodiscard]] std::uint8_t port() const noexcept { return port_; }

    /// @brief Human-readable device type, used in log messages (e.g. "RotationSensor").
    [[nodiscard]] std::string_view kind() const noexcept { return kind_; }

    /// @brief Whether this tick's read succeeded.
    [[nodiscard]] bool deviceConnected() const;

    /// @brief Increments on every (re)connection.
    [[nodiscard]] std::uint32_t deviceEpoch() const;

    /// @brief Throws `std::runtime_error` if two devices are constructed on the same port.
    static void validatePorts();

  protected:
    Device(std::uint8_t port, std::string_view kind);
    virtual ~Device();

    /// @brief Polls the hardware once per tick. Call before reading cached values.
    void refresh() const;

    /// @brief Reads the hardware into cached members. Returns false if the read failed (keep old values).
    virtual bool poll() = 0;

    /// @brief Applies configuration. Called when the device first connects and after every reconnect.
    virtual void onConnect() {}

  private:
    std::uint8_t port_;
    std::string_view kind_;

    mutable std::uint64_t polledTick = std::numeric_limits<std::uint64_t>::max();
    mutable bool connected_ = false;
    mutable bool reportedMissing = false;
    mutable std::uint32_t epoch_ = 0;

    Device* nextDevice = nullptr;  // intrusive list of all devices, for port validation
};

}  // namespace rz
