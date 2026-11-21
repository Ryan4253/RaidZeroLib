#include "RaidZeroLib/api/Utility/Math.hpp"
#include <gtest/gtest.h>

constexpr double EPSILON = 0.001;

TEST(MathTest, sign) {
    EXPECT_EQ(1, rz::sgn(1));
    EXPECT_EQ(-1, rz::sgn(-1));
    EXPECT_EQ(0, rz::sgn(0));
    EXPECT_EQ(1, rz::sgn(au::meters(2.0)));
    EXPECT_EQ(0, rz::sgn(au::degrees(0.0)));
    EXPECT_EQ(-1, rz::sgn((au::meters / au::second)(-2.0)));
}

TEST(MathTest, constrainAngle360) {
    EXPECT_NEAR(190, rz::constrainAngle360(au::degrees(190.0)).in(au::degrees), EPSILON);
    EXPECT_NEAR(30, rz::constrainAngle360(au::degrees(390.0)).in(au::degrees), EPSILON);
    EXPECT_NEAR(270, rz::constrainAngle360(au::degrees(-450.0)).in(au::degrees), EPSILON);

    EXPECT_NEAR(190, rz::constrainAngle360(190), EPSILON);
    EXPECT_NEAR(30, rz::constrainAngle360(390), EPSILON);
    EXPECT_NEAR(270, rz::constrainAngle360(-450), EPSILON);
}

TEST(MathTest, constrainAngle180) {
    EXPECT_NEAR(-170, rz::constrainAngle180(au::degrees(190.0)).in(au::degrees), EPSILON);
    EXPECT_NEAR(30, rz::constrainAngle180(au::degrees(390.0)).in(au::degrees), EPSILON);
    EXPECT_NEAR(-90, rz::constrainAngle180(au::degrees(-450.0)).in(au::degrees), EPSILON);

    EXPECT_NEAR(-170, rz::constrainAngle180(190), EPSILON);
    EXPECT_NEAR(30, rz::constrainAngle180(390), EPSILON);
    EXPECT_NEAR(-90, rz::constrainAngle180(-450), EPSILON);
}

TEST(MathTest, sinc) {
    EXPECT_NEAR(1, rz::sinc(0), EPSILON);
    EXPECT_NEAR(0.841471, rz::sinc(1), EPSILON);
}

TEST(MathTest, quadraticFormulaTwoRoot) {
    const auto result = rz::quadraticFormula(1, 2, -3);
    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(-3, result->first, EPSILON);
    EXPECT_NEAR(1, result->second, EPSILON);
}

TEST(MathTest, quadraticFormulaOneRoot) {
    const auto result = rz::quadraticFormula(1, 2, 1);
    ASSERT_TRUE(result.has_value());
    EXPECT_NEAR(-1, result->first, EPSILON);
    EXPECT_NEAR(-1, result->second, EPSILON);
}

TEST(MathTest, quadraticFormulaNoRoot) {
    EXPECT_FALSE(rz::quadraticFormula(1, 2, 3).has_value());
}
