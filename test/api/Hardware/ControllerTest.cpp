#include <gtest/gtest.h>

#include <vector>

#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Simulation/Hardware/SimulationController.hpp"
#include "RaidZeroLib/impl/Simulation/Runtime/SimulationPlatform.hpp"

namespace {

using Button = rz::Controller::Button;
using Stick = rz::Controller::Stick;

class ControllerTest : public ::testing::Test {
  protected:
    /// Runs the controller alongside `script` until the script finishes.
    template <class Script>
    void runWith(Script script) {
        auto both = [&]() -> rz::Task<> { co_await rz::anyOf(rz::Component::runAll(), script()); };
        runtime.run(both());
    }

    rz::SimulationPlatform platform;
    rz::Runtime runtime{platform};
    rz::SimulationController controller;
};

}  // namespace

TEST_F(ControllerTest, PressedOnlyOnTheTickTheButtonGoesDown) {
    std::vector<bool> pressed;
    std::vector<bool> held;
    runWith([&]() -> rz::Task<> {
        for (const bool down : {false, true, true, false, true}) {
            controller.setButton(Button::A, down);
            co_await rz::estimatorsUpdated();
            pressed.push_back(controller.pressed(Button::A));
            held.push_back(controller.held(Button::A));
        }
    });
    EXPECT_EQ(pressed, (std::vector<bool>{false, true, false, false, true}));
    EXPECT_EQ(held, (std::vector<bool>{false, true, true, false, true}));
}

TEST_F(ControllerTest, DisconnectedReadsAsNothingPushed) {
    runWith([&]() -> rz::Task<> {
        controller.setStick(Stick::LeftY, 0.8);
        controller.setButton(Button::R1, true);
        co_await rz::estimatorsUpdated();
        EXPECT_DOUBLE_EQ(controller.stick(Stick::LeftY), 0.8);

        controller.setConnected(false);
        co_await rz::estimatorsUpdated();
        EXPECT_FALSE(controller.connected());
        EXPECT_DOUBLE_EQ(controller.stick(Stick::LeftY), 0.0);
        EXPECT_FALSE(controller.held(Button::R1));
    });
}

TEST_F(ControllerTest, NextPressWaitsForAPressInALaterTick) {
    std::uint64_t pressedAt = 0;
    runWith([&]() -> rz::Task<> {
        controller.setButton(Button::A, true);
        co_await rz::estimatorsUpdated();
        EXPECT_TRUE(controller.pressed(Button::A));  // pressed this tick: nextPress must not return at once

        auto press = [&]() -> rz::Task<> {
            co_await controller.nextPress(Button::A);
            pressedAt = rz::Runtime::current().tickCount();
        };
        auto releaseThenPress = [&]() -> rz::Task<> {
            controller.setButton(Button::A, false);
            co_await rz::estimatorsUpdated();
            controller.setButton(Button::A, true);
        };
        co_await rz::allOf(press(), releaseThenPress());
    });
    EXPECT_EQ(pressedAt, 3u);
}
