#pragma once
#include <array>
#include <concepts>
#include <coroutine>
#include <cstdint>
#include <source_location>
#include <type_traits>

#include "RaidZeroLib/api/Runtime/Platform.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"  // also provides corral::detail::IntrusiveList
#include "RaidZeroLib/api/Runtime/Watchdog.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

class Runtime;

/// @brief Where in a tick a waiter is resumed, named after what has just finished. Ticks run the stages in this order.
enum class TickStage : std::uint8_t {
    TickStarted,        ///< Nothing has run yet. Devices wait here to poll their hardware.
    SensorsUpdated,     ///< Every device polled. Estimators, and code that only reacts to hardware, wait here.
    EstimatorsUpdated,  ///< Every estimator ran. User code and mechanisms wait here.
    ComponentsUpdated,  ///< Every component that writes ran. Logging and telemetry wait here.
};

/**
 * @brief Awaiter for the next occurrence of a tick stage. Always suspends.
 *
 * Created by `tickStarted()`, `sensorsUpdated()`, `estimatorsUpdated()` and `componentsUpdated()`.
 */
// Waiting never allocates: the awaiter (in the coroutine frame) is its own list node, and
// unlinks itself when cancelled or destroyed.
class [[nodiscard("co_await this")]] TickAwaiter : public corral::detail::IntrusiveListItem<TickAwaiter> {
  public:
    TickAwaiter(TickStage stage, std::source_location location) noexcept : stage(stage), location(location) {}

    // Movable only before suspension (combinators like anyOf take awaitables by value).
    TickAwaiter(TickAwaiter && other) noexcept : stage(other.stage), location(other.location) {}
    TickAwaiter(const TickAwaiter&) = delete;
    TickAwaiter& operator=(const TickAwaiter&) = delete;
    TickAwaiter& operator=(TickAwaiter&&) = delete;

    bool await_ready() const noexcept { return false; }
    void await_suspend(std::coroutine_handle<> waiting);
    void await_resume() const noexcept {}
    auto await_cancel(std::coroutine_handle<>) noexcept {
        unlink();
        return std::true_type{};
    }

  private:
    friend class Runtime;
    TickStage stage;
    std::source_location location;
    std::coroutine_handle<> handle;
};

/// @brief Awaiter that resumes at the first tick at or after a deadline.
// Waiting never allocates: the awaiter (in the coroutine frame) is its own list node, and
// unlinks itself when cancelled or destroyed.
class [[nodiscard("co_await this")]] SleepAwaiter : public corral::detail::IntrusiveListItem<SleepAwaiter> {
  public:
    SleepAwaiter(Duration duration, std::source_location location) noexcept : duration(duration), location(location) {}

    // Movable only before suspension (combinators like anyOf take awaitables by value).
    SleepAwaiter(SleepAwaiter && other) noexcept : duration(other.duration), location(other.location) {}
    SleepAwaiter(const SleepAwaiter&) = delete;
    SleepAwaiter& operator=(const SleepAwaiter&) = delete;
    SleepAwaiter& operator=(SleepAwaiter&&) = delete;

    bool await_ready() const noexcept { return duration <= au::ZERO; }
    void await_suspend(std::coroutine_handle<> waiting);
    void await_resume() const noexcept {}
    auto await_cancel(std::coroutine_handle<>) noexcept {
        unlink();
        return std::true_type{};
    }

  private:
    friend class Runtime;
    Duration duration;
    std::source_location location;
    Time deadline{};
    std::coroutine_handle<> handle;
};

/**
 * @brief The single-threaded tick loop that drives every coroutine.
 *
 * Each tick, in order: resume `TickStarted` waiters, `SensorsUpdated` waiters, expired timers,
 * `EstimatorsUpdated` waiters, then `ComponentsUpdated` waiters, then sleep until the next period.
 * Within a stage, waiters resume in the order they started waiting, so loops that wait once per tick
 * keep their order from tick to tick. A coroutine that waits again while its stage is being resumed
 * lands in the next tick, so no loop can run twice in one tick.
 *
 * It is corral's event loop: `runtime.run(task)` runs `task` to completion.
 */
class Runtime {
  public:
    struct Config {
        Duration period = au::milli(au::seconds)(10.0);
        /// Told about every tick and resume, so another task can detect a stuck loop. Optional.
        Watchdog* watchdog = nullptr;
    };

    explicit Runtime(Platform& platform) : Runtime(platform, Config{}) {}
    Runtime(Platform& platform, Config config);
    ~Runtime();

    Runtime(const Runtime&) = delete;
    Runtime& operator=(const Runtime&) = delete;

    /// @brief Runs `task` on this runtime until it completes and returns its result.
    template <class Awaitable>
    decltype(auto) run(Awaitable&& task);

    /// @brief The runtime that exists right now. Only one can exist at a time.
    [[nodiscard]] static Runtime& current();

    /// @brief The current runtime, or nullptr if none exists (e.g. while globals are being constructed).
    [[nodiscard]] static Runtime* tryCurrent() noexcept { return current_; }

    /// @brief Time at the start of the current tick.
    [[nodiscard]] Time now() const noexcept { return now_; }
    /// @brief Time between the start of the previous tick and this one.
    [[nodiscard]] Duration dt() const noexcept { return dt_; }
    /// @brief Number of ticks started so far (0 before the first tick).
    [[nodiscard]] std::uint64_t tickCount() const noexcept { return tickCount_; }

    /// @brief Identifies the current tick uniquely across every runtime there has been; never repeats.
    /// Use it as the key for per-tick caches (a new runtime restarts `tickCount()` at 0).
    [[nodiscard]] static std::uint64_t globalTickId() noexcept { return globalTickId_; }
    [[nodiscard]] Duration period() const noexcept { return config.period; }
    /// @brief The competition mode field control is in right now.
    [[nodiscard]] CompetitionMode competitionMode() const { return platform.competitionMode(); }

  private:
    friend class TickAwaiter;
    friend class SleepAwaiter;
    friend struct corral::EventLoopTraits<Runtime>;  // drives loop() for run(task)

    // corral EventLoopTraits hooks
    void loop();
    void stop() noexcept { stopRequested = true; }
    [[nodiscard]] bool isRunning() const noexcept { return running; }

    void enqueue(TickAwaiter& awaiter) noexcept;
    void addTimer(SleepAwaiter& awaiter) noexcept;

    void tick();
    void resumeStage(TickStage stage);
    void resumeExpiredTimers();

    Platform& platform;
    Config config;
    std::array<corral::detail::IntrusiveList<TickAwaiter>, 4> stages;
    corral::detail::IntrusiveList<SleepAwaiter> timers;

    Time now_{};
    Duration dt_{};
    std::uint64_t tickCount_ = 0;
    bool running = false;
    bool stopRequested = false;
    bool firstTickOfRun = true;

    static inline Runtime* current_ = nullptr;
    static inline std::uint64_t globalTickId_ = 0;
};

/// @brief Resumes at the start of the next tick, before anything else runs. For device loops.
[[nodiscard]] inline TickAwaiter tickStarted(std::source_location location = std::source_location::current()) noexcept {
    return TickAwaiter{TickStage::TickStarted, location};
}

/// @brief Resumes in the next tick once every device has been polled. For estimators, and for code that only
/// reacts to hardware. Estimates read here may still be from the previous tick.
[[nodiscard]] inline TickAwaiter sensorsUpdated(
    std::source_location location = std::source_location::current()) noexcept {
    return TickAwaiter{TickStage::SensorsUpdated, location};
}

/// @brief Resumes in the next tick once every estimator has run. For user code and mechanisms.
[[nodiscard]] inline TickAwaiter estimatorsUpdated(
    std::source_location location = std::source_location::current()) noexcept {
    return TickAwaiter{TickStage::EstimatorsUpdated, location};
}

/// @brief Resumes in the next tick once every component that writes has run. For logging and telemetry.
[[nodiscard]] inline TickAwaiter componentsUpdated(
    std::source_location location = std::source_location::current()) noexcept {
    return TickAwaiter{TickStage::ComponentsUpdated, location};
}

/// @brief Resumes at `estimatorsUpdated` in the first tick whose start time is at least `duration` from now.
[[nodiscard]] inline SleepAwaiter sleepFor(Duration duration,
                                           std::source_location location = std::source_location::current()) noexcept {
    return SleepAwaiter{duration, location};
}

/// @brief Waits until `pred()` is true, checking once per tick at `estimatorsUpdated`. Returns at once if already true.
template <std::predicate P>
[[nodiscard]] Task<void> until(P pred) {
    while (!pred()) {
        co_await estimatorsUpdated();
    }
}

/// @brief Time at the start of the current tick of the current runtime.
[[nodiscard]] inline Time now() { return Runtime::current().now(); }

/// @brief Duration of the current tick of the current runtime.
[[nodiscard]] inline Duration dt() { return Runtime::current().dt(); }

}  // namespace rz

template <>
struct corral::EventLoopTraits<rz::Runtime> {
    static EventLoopID eventLoopID(rz::Runtime& runtime) noexcept { return EventLoopID(&runtime); }
    static void run(rz::Runtime& runtime) { runtime.loop(); }
    static void stop(rz::Runtime& runtime) noexcept { runtime.stop(); }
    static bool isRunning(rz::Runtime& runtime) noexcept { return runtime.isRunning(); }
};

template <class Awaitable>
decltype(auto) rz::Runtime::run(Awaitable&& task) {
    // corral runs the task up to its first co_await before the first tick, so now() (and deadlines
    // computed from it) must already be current.
    now_ = platform.now();
    dt_ = config.period;
    firstTickOfRun = true;
    return corral::run(*this, std::forward<Awaitable>(task));
}
