#pragma once
#include "RaidZeroLib/ThirdParty/au/au.hpp"

namespace rz {

/// @name Quantity types used across the library. Any au quantity of the same dimension converts implicitly,
/// e.g. `au::inches(24.0)` → `Length`, `au::milli(au::seconds)(500.0)` → `Duration`.
/// @{
using Length = au::QuantityD<au::Meters>;
using Area = au::QuantityD<au::Squared<au::Meters>>;
using Curvature = au::QuantityD<au::Inverse<au::Meters>>;
using LinearVelocity = au::QuantityD<au::UnitQuotientT<au::Meters, au::Seconds>>;
using Angle = au::QuantityD<au::Radians>;
using AngularVelocity = au::QuantityD<au::UnitQuotientT<au::Radians, au::Seconds>>;
using Voltage = au::QuantityD<au::Volts>;
using Duration = au::QuantityD<au::Seconds>;
using Time = au::QuantityPointD<au::Seconds>;
/// @}

}  // namespace rz
