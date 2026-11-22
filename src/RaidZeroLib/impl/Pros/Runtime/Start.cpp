#include "RaidZeroLib/impl/Pros/Runtime/Start.hpp"

#include <cstdlib>
#include <exception>
#include <utility>

#include "RaidZeroLib/api/Logging/Log.hpp"
#include "RaidZeroLib/api/Runtime/Runtime.hpp"
#include "RaidZeroLib/impl/Pros/Runtime/ProsPlatform.hpp"
#include "pros/rtos.hpp"

namespace rz {

void start(RobotConfig config) {
    static bool started = false;
    if (started) {
        Log::error("rz::start called more than once; ignoring");
        return;
    }
    started = true;

    static RobotConfig robotConfig;
    robotConfig = std::move(config);
    pros::Task{[] {
                   static ProsPlatform platform;
                   static Runtime runtime{platform};
                   try {
                       runtime.run(robot(std::move(robotConfig)));
                   } catch (const std::exception& error) {
                       Log::error("RaidZeroLib stopped: {}", error.what());
                   } catch (...) {
                       Log::error("RaidZeroLib stopped: unknown error");
                   }
                   std::exit(1);  // the robot program is gone: end the user program, which stops the hardware
               },
               "RaidZeroLib runtime"};
}

}  // namespace rz
