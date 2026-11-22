#pragma once
#include <utility>

#include "RaidZeroLib/api/Hardware/Motor.hpp"
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief A drivetrain with a left and a right side, each driven as one motor (usually a `MotorGroup`).
 *
 * Motions take the chassis as an argument and drive it through a `Lease`:
 *
 *     Task<> creep(SkidSteerChassis& chassis) {
 *         SkidSteerChassis::Lease drive = chassis.take();
 *         for (;;) {
 *             drive.apply({.left = au::volts(3.0), .right = au::volts(3.0)});  // write first, then wait
 *             co_await estimatorsUpdated();
 *         }
 *     }
 */
class SkidSteerChassis {
  public:
    SkidSteerChassis(Motor& left, Motor& right) : left(left), right(right) {}

    SkidSteerChassis(const SkidSteerChassis&) = delete;
    SkidSteerChassis& operator=(const SkidSteerChassis&) = delete;

    /// @brief One tick's command: a voltage for each side. Positive drives forward.
    struct WheelVoltages {
        Voltage left{};
        Voltage right{};
    };

    /**
     * @brief The exclusive right to drive the chassis, held by whatever is driving it right now.
     *
     * Releasing it (when the motion finishes, is cancelled, or throws) sends 0 V, so the motors never keep running
     * on their own. A motion started right after another writes its first command in the same tick, so the 0 V
     * never reaches the motors and back-to-back motions chain without a gap.
     */
    class [[nodiscard]] Lease {
      public:
        Lease(Lease&& other) noexcept : chassis(std::exchange(other.chassis, nullptr)) {}
        Lease(const Lease&) = delete;
        Lease& operator=(const Lease&) = delete;
        Lease& operator=(Lease&&) = delete;
        ~Lease();

        /// @brief Commands both sides. If either exceeds 12 V, both are scaled down together so the robot keeps
        /// its curve.
        void apply(WheelVoltages command);

      private:
        friend class SkidSteerChassis;
        explicit Lease(SkidSteerChassis& chassis) : chassis(&chassis) {}

        SkidSteerChassis* chassis;
    };

    /// @brief Takes the exclusive right to drive.
    /// @throws std::logic_error if something else is driving it: two motions at once is a bug.
    [[nodiscard]] Lease take();

  private:
    void apply(WheelVoltages command);

    Motor& left;
    Motor& right;
    bool taken = false;
};

}  // namespace rz
