#include "RaidZeroLib/api/Utility/Math.hpp"
#include <cmath>

namespace rz {

double constrainAngle360(double angle) noexcept {
    return angle - 360.0 * std::floor(angle * (1.0 / 360.0));
}

double constrainAngle180(double angle) noexcept {
    return angle - 360.0 * std::floor((angle + 180.0) * (1.0 / 360.0));
}

au::QuantityD<au::Radians> constrainAngle360(au::QuantityD<au::Radians> angle) noexcept {
    return au::degrees(constrainAngle360(angle.in(au::degrees)));
}

au::QuantityD<au::Radians> constrainAngle180(au::QuantityD<au::Radians> angle) noexcept {
    return au::degrees(constrainAngle180(angle.in(au::degrees)));
}

double sinc(double x) noexcept {
    if (std::abs(x) < 1e-9) {
        return 1.0 - x * x / 6.0;
    }
    return std::sin(x) / x;
}

std::optional<std::pair<double, double>> quadraticFormula(double a, double b, double c) noexcept {
    const double discriminant = b * b - 4 * a * c;
    if (discriminant < 0) {
        return std::nullopt;
    }
    const double root = std::sqrt(discriminant);
    return std::make_pair((-b - root) / (2 * a), (-b + root) / (2 * a));
}

} // namespace rz
