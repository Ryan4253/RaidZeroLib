#pragma once
#include <functional>
#include <span>
#include <string_view>

#include "RaidZeroLib/api/Runtime/Task.hpp"

namespace rz {

/**
 * @brief Anything with a per-tick loop: mechanisms, estimators.
 *
 * Every component is passed to `rz::start`, which runs its loop for the whole program, across all competition
 * modes. Constructing a component and not passing it is an error at startup.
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

    /// @brief Runs for the whole program; never returns.
    [[nodiscard]] virtual Task<> loop() = 0;

    /// @brief Throws `std::logic_error` if a constructed component is missing from `components`, or listed twice.
    static void validate(std::span<const std::reference_wrapper<Component>> components);

  protected:
    explicit Component(std::string_view name);

  private:
    std::string_view name_;
    Component* nextComponent = nullptr;  // intrusive list of all components, for validate()
};

}  // namespace rz
