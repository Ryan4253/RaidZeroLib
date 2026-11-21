#include "RaidZeroLib/impl/Pros/Runtime/Start.hpp"

#include <utility>

#include "RaidZeroLib/api/Hardware/Device.hpp"
#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/ProsPlatform.hpp"
#include "pros/rtos.hpp"

namespace rz {

void start(CompetitionModes modes) {
    static bool started = false;
    if (started) {
        Log::error("rz::start called more than once; ignoring");
        return;
    }
    started = true;

    Device::validatePorts();

    static CompetitionModes runtimeModes;
    runtimeModes = std::move(modes);
    pros::Task{[] {
                   static ProsPlatform platform;
                   static Runtime runtime{platform};
                   run(runtime, competition(runtimeModes));
               },
               "RaidZeroLib runtime"};
}

}  // namespace rz
