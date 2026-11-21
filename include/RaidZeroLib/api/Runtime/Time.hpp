#pragma once
#include "RaidZeroLib/ThirdParty/au/au.hpp"

namespace rz {

/**
 * @brief A span of time, and also a point in time measured from runtime start.
 *
 * Any au time quantity converts implicitly, e.g. `au::milli(au::seconds)(500)` or
 * `au::seconds(0.5)`.
 */
using Duration = au::QuantityD<au::Seconds>;

}  // namespace rz
