#pragma once
#include <functional>
#include <initializer_list>
#include <vector>

#include "RaidZeroLib/api/Hardware/Motor.hpp"

namespace rz {

/**
 * @brief Several motors driving one mechanism, used as a single `Motor`.
 *
 * Each member's direction is set on the member itself, so motors facing opposite ways can share a group.
 * The group counts as connected while any member is, so a mechanism keeps working with a motor unplugged;
 * each motor logs its own disconnects.
 */
class MotorGroup final : public Motor {
  public:
    /// @throws std::invalid_argument if `motors` is empty.
    MotorGroup(std::initializer_list<std::reference_wrapper<Motor>> motors);

    void setVoltage(Voltage voltage) override;
    [[nodiscard]] bool connected() const override;

  private:
    std::vector<std::reference_wrapper<Motor>> motors;
};

}  // namespace rz
