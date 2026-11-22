#include "RaidZeroLib/impl/Pros/Hardware/ProsController.hpp"

#include "pros/misc.h"

namespace rz {

namespace {

constexpr double STICK_MAX = 127.0;

pros::controller_id_e_t toPros(ProsController::Id id) {
    return id == ProsController::Id::Master ? pros::E_CONTROLLER_MASTER : pros::E_CONTROLLER_PARTNER;
}

// PROS numbers the buttons from L1 in the same order as Controller::Button.
pros::controller_digital_e_t toPros(Controller::Button button) {
    return static_cast<pros::controller_digital_e_t>(pros::E_CONTROLLER_DIGITAL_L1 + static_cast<int>(button));
}
static_assert(pros::E_CONTROLLER_DIGITAL_A - pros::E_CONTROLLER_DIGITAL_L1 == static_cast<int>(Controller::Button::A));

}  // namespace

ProsController::ProsController(Id id)
    : Controller(id == Id::Master ? "MasterController" : "PartnerController"), id(id) {}

Controller::State ProsController::read() {
    const pros::controller_id_e_t controller = toPros(id);
    State state;
    state.connected = pros::c::controller_is_connected(controller) == 1;
    if (!state.connected) {
        return state;
    }
    for (std::size_t i = 0; i < STICK_COUNT; ++i) {
        // PROS orders the sticks LeftX, LeftY, RightX, RightY, like Controller::Stick.
        const auto channel = static_cast<pros::controller_analog_e_t>(i);
        state.sticks[i] = pros::c::controller_get_analog(controller, channel) / STICK_MAX;
    }
    for (std::size_t i = 0; i < BUTTON_COUNT; ++i) {
        state.buttons[i] = pros::c::controller_get_digital(controller, toPros(static_cast<Button>(i))) == 1;
    }
    return state;
}

}  // namespace rz
