#pragma once
#include <cstddef>

#include "RaidZeroLib/api/Hardware/Controller.hpp"

namespace rz {

/// @brief A controller whose sticks and buttons are set by a test or simulation. Read like a real one, each tick.
class SimulationController final : public Controller {
  public:
    SimulationController() : Controller("SimulationController") { state.connected = true; }

    void setStick(Stick stick, double value) { state.sticks[static_cast<std::size_t>(stick)] = value; }
    void setButton(Button button, bool down) { state.buttons[static_cast<std::size_t>(button)] = down; }
    void setConnected(bool connected) { state.connected = connected; }

  private:
    [[nodiscard]] State read() override { return state; }

    State state;
};

}  // namespace rz
