#include "RaidZeroLib/api/Odometry/Odometry.hpp"

#include "RaidZeroLib/api/Runtime/Runtime.hpp"

namespace rz {

Task<> Odometry::loop() {
    for (;;) {
        co_await sensorsUpdated();
        const Twist moved = displacement();
        pose_ = pose_.exp(moved);
        distance_ += moved.dX();
    }
}

}  // namespace rz
