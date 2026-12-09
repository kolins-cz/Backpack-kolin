#include "module_aat_motion.h"

#include <unity.h>
#include <cmath>

void setUp()
{
}

void tearDown()
{
}

static void AssertNear(double expected, double actual, double tolerance = 0.0001)
{
    TEST_ASSERT_TRUE_MESSAGE(std::fabs(expected - actual) <= tolerance,
        "unexpected mechanical angle");
}

void TestModes()
{
    AatMechanicalTarget target;
    TEST_ASSERT_TRUE(AatMechanicalTargetForMode(AatMechanicalMode::Continuous360,
        -179.25, 42.5, target));
    AssertNear(-179.25, target.azimuthDegrees);
    AssertNear(42.5, target.elevationDegrees);

    TEST_ASSERT_TRUE(AatMechanicalTargetForMode(AatMechanicalMode::Clip180,
        -179.0, 30.0, target));
    AssertNear(-90.0, target.azimuthDegrees);

    TEST_ASSERT_TRUE(AatMechanicalTargetForMode(AatMechanicalMode::Flip180,
        -135.0, 30.0, target));
    AssertNear(-45.0, target.azimuthDegrees);
    AssertNear(150.0, target.elevationDegrees);

    TEST_ASSERT_FALSE(AatMechanicalTargetForMode(AatMechanicalMode::Continuous360,
        0.0, 91.0, target));
}

void TestWrappingAndSteps()
{
    TEST_ASSERT_EQUAL_UINT32(0, AatNormalizeAzimuthDegrees(0.0));
    TEST_ASSERT_EQUAL_UINT32(90, AatNormalizeAzimuthDegrees(90.0));
    TEST_ASSERT_EQUAL_UINT32(270, AatNormalizeAzimuthDegrees(-90.0));
    TEST_ASSERT_EQUAL_UINT32(180, AatNormalizeAzimuthDegrees(-180.0));
    TEST_ASSERT_EQUAL_UINT32(350, AatNormalizeAzimuthDegrees(-1090.0));
    TEST_ASSERT_EQUAL_UINT32(10, AatNormalizeAzimuthDegrees(1090.0));
    TEST_ASSERT_EQUAL_UINT32(0, AatNormalizeAzimuthDegrees(359.8));

    AssertNear(181.0, AatNearestEquivalentAngle(179.0, -179.0));
    AssertNear(179.9, AatNearestEquivalentAngle(0.0, 179.9));
    AssertNear(-179.9, AatNearestEquivalentAngle(0.0, -179.9));
    AssertNear(180.0, AatNearestEquivalentAngle(0.0, -180.0));

    TEST_ASSERT_EQUAL_INT32(405, AatDegreesToSteps(10.0, 40.4938271605));
    TEST_ASSERT_EQUAL_INT32(-405, AatDegreesToSteps(-10.0, 40.4938271605));
}

void TestPanUnwrapDoesNotDrift()
{
    const double panStepsPerDegree = 200.0 * 16.0 * (82.0 / 18.0) / 360.0;
    const int32_t turns = 100;

    // Walk the bearing around the tracker one degree at a time, crossing the seam every turn
    double command = 0.0;
    for (int32_t degree = 1; degree <= turns * 360; ++degree)
    {
        const double bearing = (degree + 180) % 360 - 180;
        const double next = AatNearestEquivalentAngle(command, bearing);
        AssertNear(1.0, next - command);
        command = next;
    }

    AssertNear(turns * 360.0, command, 0.0);
    // 100 turns x 200 steps x 16 microsteps x 82/18 = 1457777.78
    TEST_ASSERT_EQUAL_INT32(1457778, AatDegreesToSteps(command, panStepsPerDegree));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(TestModes);
    RUN_TEST(TestWrappingAndSteps);
    RUN_TEST(TestPanUnwrapDoesNotDrift);
    return UNITY_END();
}
