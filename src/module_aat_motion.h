#pragma once

#include <stdint.h>

struct AatMechanicalTarget
{
    double azimuthDegrees;
    double elevationDegrees;
};

enum class AatMechanicalMode : uint8_t
{
    Continuous360 = 0,
    Clip180 = 1,
    Flip180 = 2,
};

bool AatMechanicalTargetForMode(AatMechanicalMode mode, double bearingDegrees,
    double elevationDegrees, AatMechanicalTarget &target);

double AatNearestEquivalentAngle(double currentDegrees, double requestedDegrees);

uint32_t AatNormalizeAzimuthDegrees(double degrees);

int32_t AatDegreesToSteps(double degrees, double stepsPerDegree);
