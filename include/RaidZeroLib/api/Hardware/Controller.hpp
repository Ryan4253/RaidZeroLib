#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

#include "RaidZeroLib/api/Runtime/Component.hpp"
#include "RaidZeroLib/api/Runtime/Task.hpp"

namespace rz {

/**
 * @brief A V5 controller (the handheld joystick).
 *
 * A component that reads the controller at `tickStarted()`, so every reading in a tick is the same. While it is
 * disconnected, sticks read 0 and buttons read released, so a controller that drops out stops the robot instead of
 * repeating its last input.
 */
class Controller : public Component {
  public:
    enum class Stick : std::uint8_t { LeftX, LeftY, RightX, RightY };
    enum class Button : std::uint8_t { L1, L2, R1, R2, Up, Down, Left, Right, X, B, Y, A };

    static constexpr std::size_t STICK_COUNT = 4;
    static constexpr std::size_t BUTTON_COUNT = 12;

    /// @brief How far the stick is pushed, from -1 to 1. Right and up are positive.
    [[nodiscard]] double stick(Stick stick) const { return current.sticks[static_cast<std::size_t>(stick)]; }

    /// @brief Whether the button is down.
    [[nodiscard]] bool held(Button button) const { return current.buttons[static_cast<std::size_t>(button)]; }

    /// @brief Whether the button went down this tick.
    [[nodiscard]] bool pressed(Button button) const {
        const auto index = static_cast<std::size_t>(button);
        return current.buttons[index] && !previous.buttons[index];
    }

    [[nodiscard]] bool connected() const { return current.connected; }

    /// @brief Waits for the next press of `button`, in a later tick than this one. Checked at `estimatorsUpdated`.
    [[nodiscard]] Task<> nextPress(Button button);

  protected:
    /// @brief Everything read from the controller in one tick.
    struct State {
        bool connected = false;
        std::array<double, STICK_COUNT> sticks{};
        std::array<bool, BUTTON_COUNT> buttons{};
    };

    explicit Controller(std::string_view name) : Component(name) {}

    /// @brief Reads the controller now. Sticks from -1 to 1.
    [[nodiscard]] virtual State read() = 0;

  private:
    Task<> loop() final;

    State current;
    State previous;
};

}  // namespace rz
