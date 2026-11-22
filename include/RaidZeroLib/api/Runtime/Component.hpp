#pragma once
#include <string_view>

#include "RaidZeroLib/api/Runtime/Task.hpp"

namespace rz {

/**
 * @brief Anything with a loop that runs for the whole program: devices, estimators, mechanisms, loggers.
 *
 * Constructing a component registers it; `rz::robot` runs every registered component's loop, across all
 * competition modes, so nothing needs to be listed. The loop chooses which tick stage it waits on
 * (`tickStarted()`, `sensorsUpdated()`, `estimatorsUpdated()`, `componentsUpdated()`), which orders it against
 * the other kinds of component.
 *
 * Components waiting on the same stage run in construction order, as long as each waits on that stage once per
 * tick. Something a component depends on is passed to its constructor, so it is constructed, and runs, first.
 * Globals in different files are constructed in an unspecified order, so components in the same stage that
 * depend on each other belong in the same file, the dependency first.
 */
class Component {
  public:
    Component(const Component&) = delete;
    Component& operator=(const Component&) = delete;
    Component(Component&&) = delete;
    Component& operator=(Component&&) = delete;
    virtual ~Component();

    /// @brief Used in log and error messages.
    [[nodiscard]] std::string_view name() const noexcept { return name_; }

    /// @brief Runs the loop of every component constructed so far, in construction order, until cancelled.
    /// `rz::robot` runs it; tests without `rz::robot` run it alongside their script.
    [[nodiscard]] static Task<> runAll();

  protected:
    explicit Component(std::string_view name);

    /// @brief Runs for the whole program; never returns.
    [[nodiscard]] virtual Task<> loop() = 0;

  private:
    std::string_view name_;
    Component* nextComponent = nullptr;  // intrusive list of all components, in construction order
};

}  // namespace rz
