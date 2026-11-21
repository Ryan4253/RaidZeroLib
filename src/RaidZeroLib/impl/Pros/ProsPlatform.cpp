#include "RaidZeroLib/impl/Pros/ProsPlatform.hpp"

#include <cmath>
#include <cstdint>

#include "pros/rtos.hpp"

namespace rz {

Duration ProsPlatform::now() const { return au::micro(au::seconds)(static_cast<double>(pros::micros())); }

void ProsPlatform::sleepUntil(Duration time) {
    const auto target = static_cast<std::int64_t>(std::ceil(time.in(au::milli(au::seconds))));
    const std::int64_t wait = target - static_cast<std::int64_t>(pros::millis());
    if (wait > 0) {
        pros::delay(static_cast<std::uint32_t>(wait));
    }
}

}  // namespace rz
