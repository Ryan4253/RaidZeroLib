#pragma once
#include "RaidZeroLib/api/Units/Units.hpp"

namespace rz {

/**
 * @brief Differential motion (twist) in SE(2) space.
 *
 * `Twist` represents an infinitesimal rigid-body motion consisting of translational
 * displacements `dX`, `dY` (in meters) and a rotational displacement `dTheta`
 * (in radians). It is typically used with the SE(2) exponential and logarithmic
 * maps (`Pose::exp`, `Pose::log`) to integrate or extract small motions between poses.
 *
 * All angular quantities are normalized to (-180, 180] degrees.
 */
class Twist {
  public:
    /**
     * @brief Constructs a twist with translational and rotational components.
     *
     * @param dx Translational displacement along the X-axis (meters).
     * @param dy Translational displacement along the Y-axis (meters).
     * @param dtheta Rotational displacement (radians).
     */
    Twist(Length dx, Length dy, Angle dtheta) noexcept;

    /**
     * @brief Differential translation along X.
     *
     * @return Displacement in meters.
     */
    Length dX() const noexcept;

    /**
     * @brief Differential translation along Y.
     *
     * @return Displacement in meters.
     */
    Length dY() const noexcept;

    /**
     * @brief Differential rotation about +Z (right-handed, CCW positive).
     *
     * @return Angular displacement in radians, normalized to (-π, π].
     */
    Angle dTheta() const noexcept;

    /**
     * @brief Approximate equality check with tight tolerance.
     *
     * Compares translational and rotational components with a tolerance
     * of ~1e-9 m and ~1e-9 rad respectively, using `Point::isApprox`
     * and `Rotation::isApprox`.
     *
     * @param rhs Twist to compare with.
     * @return `true` if both translations and rotation are approximately equal.
     */
    bool isApprox(const Twist& rhs) const noexcept;

  private:
    Length dx = au::ZERO;
    Length dy = au::ZERO;
    Angle dtheta = au::ZERO;
};

}  // namespace rz
