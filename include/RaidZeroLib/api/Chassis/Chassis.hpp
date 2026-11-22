#pragma once
#include <format>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string_view>

#include "RaidZeroLib/api/Runtime/Component.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

/**
 * @brief One drive motion or behaviour for a chassis, as a step function.
 *
 * The chassis calls it once per tick. Each call returns this tick's command, or `std::nullopt` once the
 * action's own goal is met (settled, end of path, …). An action that never returns `std::nullopt` runs until
 * the caller stops it, e.g. with `anyOf(chassis.run(action), until(...))`.
 *
 * State that persists between ticks (PID integrators, settle timers) lives in the function object, e.g. a
 * lambda's captures.
 */
template <class Command>
using Action = std::move_only_function<std::optional<Command>()>;

/**
 * @brief Base for drivetrains: runs drive actions (turns, paths, driver control) one at a time.
 *
 * - `co_await run(action)` steps one action per tick until it is done. Driver control is an action that is never
 *   done, run inside the driver-control coroutine; anything else that should interrupt it uses `anyOf`.
 * - Starting an action while another is running is a bug and throws `std::logic_error`.
 * - On ticks with no action running, `stop()` is called. On the tick an action finishes, the last command is left
 *   in place instead, so back-to-back actions chain smoothly.
 * - `loop()` does the per-tick stepping; `rz::start` runs it for the whole program.
 *
 * `Command` is the drivetrain's command type (e.g. wheel voltages, wheel speeds or chassis speeds); subclasses
 * implement `apply()` and `stop()` for their hardware. Other mechanisms (lifts, flywheels, intakes) are setpoint
 * components built on `Component` directly.
 */
template <class Command>
class Chassis : public Component {
  public:
    /// @brief Runs `action` until it is done. Cancelling the caller stops the action.
    [[nodiscard]] Task<> run(Action<Command> action);

    [[nodiscard]] bool busy() const noexcept { return running.has_value(); }

    /// @brief Steps the running action (or calls `stop()`) once per tick, in the control phase.
    [[nodiscard]] Task<> loop() override;

  protected:
    explicit Chassis(std::string_view name) : Component(name) {}

    /// @brief Sends one tick's command to the hardware.
    virtual void apply(const Command& command) = 0;

    /// @brief Called on ticks with no action running.
    virtual void stop() = 0;

  private:
    struct Running {
        Action<Command>* action;
        corral::Event* done;
    };

    void step();

    std::optional<Running> running;
};

template <class Command>
Task<> Chassis<Command>::run(Action<Command> action) {
    if (running) {
        throw std::logic_error(std::format("{}: run() while another action is running", name()));
    }

    corral::Event done;
    running = Running{&action, &done};

    // If this call is cancelled, stop stepping the action. Only clear our own entry: by the time this frame
    // is destroyed, the caller may already have started the next action.
    const corral::detail::ScopeGuard release([this, &done] {
        if (running && running->done == &done) {
            running.reset();
        }
    });

    co_await done;
}

template <class Command>
Task<> Chassis<Command>::loop() {
    for (;;) {
        co_await nextTick();
        step();
    }
}

template <class Command>
void Chassis<Command>::step() {
    if (!running) {
        stop();
        return;
    }

    const std::optional<Command> command = (*running->action)();
    if (command) {
        apply(*command);
        return;
    }

    corral::Event* done = running->done;
    running.reset();
    done->trigger();
    // Leave the last command in place for this tick, so a next action started right away (motion chaining)
    // takes over without a stopped tick in between.
}

}  // namespace rz
