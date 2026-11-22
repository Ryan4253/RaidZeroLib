#pragma once
#include <string_view>

#include "RaidZeroLib/api/Geometry/Pose.hpp"
#include "RaidZeroLib/api/Geometry/Rotation.hpp"
#include "RaidZeroLib/api/Geometry/Twist.hpp"
#include "RaidZeroLib/api/Hardware/Sensor.hpp"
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
 *
 * Besides the pose, it provides its heading and the distance driven as sensors, for controllers that only need one
 * of them (a turn needs the heading, driving a distance needs the distance).
 */
class Odometry : public Component {
  public:
    [[nodiscard]] const Pose& pose() const noexcept { return pose_; }

    /// @brief Sets where the robot is now, e.g. its starting position at the start of autonomous. `distance()` is
    /// unchanged.
    void setPose(const Pose& pose) noexcept { pose_ = pose; }

    /// @brief The heading on the field (the pose's rotation), counterclockwise positive.
    [[nodiscard]] Sensor<Rotation>& heading() noexcept { return headingSensor; }

    /// @brief How far the robot has driven along its own forward axis in total; driving backward counts down.
    [[nodiscard]] Sensor<Length>& distance() noexcept { return distanceSensor; }

  protected:
    explicit Odometry(std::string_view name) : Component(name) {}

    /// @brief How the robot moved in its own frame since the previous tick.
    [[nodiscard]] virtual Twist displacement() = 0;

  private:
    class HeadingEstimate final : public Sensor<Rotation> {
      public:
        explicit HeadingEstimate(const Odometry& odometry) : odometry(odometry) {}
        [[nodiscard]] bool connected() const override { return true; }

      protected:
        [[nodiscard]] Rotation raw() const override { return odometry.pose_.getRotation(); }

      private:
        const Odometry& odometry;
    };

    class DistanceEstimate final : public Sensor<Length> {
      public:
        explicit DistanceEstimate(const Odometry& odometry) : odometry(odometry) {}
        [[nodiscard]] bool connected() const override { return true; }

      protected:
        [[nodiscard]] Length raw() const override { return odometry.distance_; }

      private:
        const Odometry& odometry;
    };

    Task<> loop() final;

    Pose pose_;
    Length distance_{};
    HeadingEstimate headingSensor{*this};
    DistanceEstimate distanceSensor{*this};
};

}  // namespace rz
