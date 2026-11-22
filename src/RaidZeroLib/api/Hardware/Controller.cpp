#include "RaidZeroLib/api/Hardware/Controller.hpp"

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

Task<> Controller::loop() {
    for (;;) {
        co_await tickStarted();
        previous = current;
        current = read();
        if (!current.connected) {
            current = State{};  // nothing pushed, nothing held
        }
    }
}

Task<> Controller::nextPress(Button button) {
    do {
        co_await estimatorsUpdated();
    } while (!pressed(button));
}

}  // namespace rz
