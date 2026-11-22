#pragma once
#include <atomic>
#include <cstdint>
#include <optional>
#include <source_location>

#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief Detects when the runtime stops ticking because a coroutine is blocking the loop.
 *
 * The runtime reports to it (`tickStarted`, `resuming`) from its own task; another, higher-priority task polls
 * `stalled` and `lastResumed`. This class holds the only state shared between the two tasks. Nothing counts as a
 * stall before the first tick, and a zero timeout disables it.
 */
class Watchdog {
  public:
    explicit Watchdog(Duration timeout) : timeout(timeout) {}

    Watchdog(const Watchdog&) = delete;
    Watchdog& operator=(const Watchdog&) = delete;

    /// @brief Called by the runtime at the start of every tick.
    void tickStarted() noexcept { heartbeat.fetch_add(1, std::memory_order_relaxed); }

    /// @brief Called by the runtime just before it resumes a coroutine that was waiting at `location`.
    void resuming(std::source_location location) noexcept { lastResumed_.store(location, std::memory_order_relaxed); }

    /// @brief Polled from the watching task: true once no tick has started for `timeout`.
    [[nodiscard]] bool stalled(Time now) {
        const std::uint32_t beat = heartbeat.load(std::memory_order_relaxed);
        if (timeout <= Duration{} || beat == 0) {
            return false;
        }
        if (beat != lastSeen) {
            lastSeen = beat;
            lastChange = now;
            return false;
        }
        return now - lastChange >= timeout;
    }

    /// @brief Where the coroutine most recently resumed was waiting: the code after it is what's blocking.
    [[nodiscard]] std::source_location lastResumed() const noexcept {
        return lastResumed_.load(std::memory_order_relaxed);
    }

  private:
    // Shared between the runtime's task (writes) and the watching task (reads).
    std::atomic<std::uint32_t> heartbeat{0};
    std::atomic<std::source_location> lastResumed_{};
    static_assert(std::atomic<std::source_location>::is_always_lock_free);

    // Used only by the watching task.
    Duration timeout;
    std::optional<std::uint32_t> lastSeen;
    Time lastChange{};
};

}  // namespace rz
