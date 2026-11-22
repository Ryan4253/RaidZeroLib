#include "RaidZeroLib/api/Odometry/Odometry.hpp"

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

Task<> Odometry::loop() {
    for (;;) {
        co_await sensorsUpdated();
        pose_ = pose_.exp(displacement());
    }
}

}  // namespace rz
