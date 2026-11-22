#pragma once
#include <string_view>

#include "RaidZeroLib/api/Geometry/Pose.hpp"
#include "RaidZeroLib/api/Geometry/Twist.hpp"
#include "RaidZeroLib/api/Runtime/Component.hpp"

namespace rz {

/**
 * @brief Tracks the robot's pose on the field from its sensors.
 *
 * Runs at `sensorsUpdated()`, so everything waiting for `estimatorsUpdated()` sees this tick's pose. Each tick the
 * subclass measures how the robot moved in its own frame (x forward, y left, counterclockwise positive), and that is
 * applied along a constant-curvature arc.
 *
 * Wheels are distance sensors, usually `TrackingWheel`s: a wheel that rolls forward counts up when the robot drives
 * forward, and one that rolls sideways counts up when it moves left.
 */
class Odometry : public Component {
  public:
    [[nodiscard]] const Pose& pose() const noexcept { return pose_; }

    /// @brief Sets where the robot is now, e.g. its starting position at the start of autonomous.
    void setPose(const Pose& pose) noexcept { pose_ = pose; }

  protected:
    explicit Odometry(std::string_view name) : Component(name) {}

    /// @brief How the robot moved in its own frame since the previous tick.
    [[nodiscard]] virtual Twist displacement() = 0;

  private:
    Task<> loop() final;

    Pose pose_;
};

}  // namespace rz
