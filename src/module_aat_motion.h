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

struct AatMechanicalProfile
{
    bool supportsContinuousPan;
    bool supportsClip180Pan;
    bool supportsFlip180;
    double panMinDegrees;
    double panMaxDegrees;
    double tiltMinDegrees;
    double tiltMaxDegrees;
};

bool AatMechanicalTargetForMode(AatMechanicalMode mode, double bearingDegrees,
    double elevationDegrees, AatMechanicalTarget &target);

bool AatMechanicalProfileSupportsMode(const AatMechanicalProfile &profile,
    AatMechanicalMode mode);

double AatStepsPerDegree(double motorStepsPerRevolution, double microsteps,
    double gearRatio);

double AatNearestEquivalentAngle(double currentDegrees, double requestedDegrees,
    double hysteresisDegrees = 0.0);

uint32_t AatNormalizeAzimuthDegrees(double degrees);

int32_t AatDegreesToSteps(double degrees, double stepsPerDegree);
