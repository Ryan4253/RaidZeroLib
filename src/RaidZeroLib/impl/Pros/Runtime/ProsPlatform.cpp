#include "RaidZeroLib/impl/Pros/Runtime/ProsPlatform.hpp"

#include <cmath>
#include <cstdint>

#include "pros/misc.h"
#include "pros/rtos.hpp"

namespace rz {

Time ProsPlatform::now() const { return Time{} + au::micro(au::seconds)(static_cast<double>(pros::micros())); }

void ProsPlatform::sleepUntil(Time time) {
    const auto target = static_cast<std::int64_t>(std::ceil(time.in(au::Milli<au::Seconds>{})));
    const std::int64_t wait = target - static_cast<std::int64_t>(pros::millis());
    if (wait > 0) {
        pros::delay(static_cast<std::uint32_t>(wait));
    }
}

CompetitionMode ProsPlatform::competitionMode() const {
    if (pros::c::competition_is_disabled()) {
        return CompetitionMode::Disabled;
    }
    return pros::c::competition_is_autonomous() ? CompetitionMode::Autonomous : CompetitionMode::Driver;
}

}  // namespace rz
