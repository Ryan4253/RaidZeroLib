#pragma once
#include <optional>
#include <utility>

#include "RaidZeroLib/ThirdParty/au/au.hpp"

namespace rz {

/**
 * @brief Sign of a value: 1 if positive, -1 if negative, 0 if zero.
 *
 * Works for arithmetic types and au quantities.
 */
template <typename T>
[[nodiscard]] constexpr int sgn(T val) noexcept {
    const T zero = val * 0;
    return (zero < val) - (val < zero);
}

/// @brief Wraps an angle in degrees to [0, 360).
[[nodiscard]] double constrainAngle360(double angle) noexcept;

/// @brief Wraps an angle in degrees to [-180, 180).
[[nodiscard]] double constrainAngle180(double angle) noexcept;

/// @brief Wraps an angle to [0, 2π).
[[nodiscard]] au::QuantityD<au::Radians> constrainAngle360(au::QuantityD<au::Radians> angle) noexcept;

/// @brief Wraps an angle to [-π, π).
[[nodiscard]] au::QuantityD<au::Radians> constrainAngle180(au::QuantityD<au::Radians> angle) noexcept;

/// @brief sin(x) / x, numerically stable near zero.
[[nodiscard]] double sinc(double x) noexcept;

/**
 * @brief Real roots of ax² + bx + c = 0, smallest first.
 * @return Both roots (equal if the discriminant is zero), or nullopt if there are no real roots.
 */
[[nodiscard]] std::optional<std::pair<double, double>> quadraticFormula(double a, double b, double c) noexcept;

}  // namespace rz
