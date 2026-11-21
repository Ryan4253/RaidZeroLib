#include <gtest/gtest.h>

#include <concepts>

#include "RaidZeroLib/api/Units/Units.hpp"

namespace {
template <class A, class B>
concept Addable = requires(A a, B b) {
    a + b;
};
}  // namespace

// Points and spans of time follow time_point/duration rules.
static_assert(std::same_as<decltype(rz::Time{} - rz::Time{}), rz::Duration>);
static_assert(std::same_as<decltype(rz::Time{} + rz::Duration{}), rz::Time>);
static_assert(std::same_as<decltype(rz::Duration{} + rz::Duration{}), rz::Duration>);
static_assert(!Addable<rz::Time, rz::Time>);
static_assert(Addable<rz::Time, rz::Duration>);
static_assert(!std::convertible_to<rz::Time, rz::Duration>);
static_assert(!std::convertible_to<rz::Duration, rz::Time>);

TEST(UnitsTest, OtherUnitsConvertImplicitly) {
    const rz::Length length = au::inches(39.37007874);
    const rz::Duration duration = au::milli(au::seconds)(250.0);
    const rz::Angle angle = au::degrees(180.0);
    EXPECT_NEAR(length.in(au::meters), 1.0, 1e-9);
    EXPECT_NEAR(duration.in(au::seconds), 0.25, 1e-12);
    EXPECT_NEAR(angle.in(au::radians), 3.14159265358979, 1e-12);
}

TEST(UnitsTest, ElapsedTimeIsADuration) {
    const rz::Time start = rz::Time{} + au::seconds(1.0);
    const rz::Time end = start + au::milli(au::seconds)(10.0);
    EXPECT_NEAR((end - start).in(au::milli(au::seconds)), 10.0, 1e-9);
    EXPECT_GT(end, start);
}
