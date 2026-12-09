#include "module_aat_motion.h"

#include <cmath>

namespace {

bool IsFinite(double value)
{
    return std::isfinite(value);
}

bool ProfileCoversTilt(const AatMechanicalProfile &profile, double minimum,
    double maximum)
{
    return profile.tiltMinDegrees <= minimum && profile.tiltMaxDegrees >= maximum;
}

bool ProfileCoversPan(const AatMechanicalProfile &profile, double minimum,
    double maximum)
{
    return profile.panMinDegrees <= minimum && profile.panMaxDegrees >= maximum;
}

} // namespace

bool AatMechanicalTargetForMode(AatMechanicalMode mode, double bearingDegrees,
    double elevationDegrees, AatMechanicalTarget &target)
{
    if (!IsFinite(bearingDegrees) || !IsFinite(elevationDegrees))
        return false;

    target.azimuthDegrees = bearingDegrees;
    target.elevationDegrees = elevationDegrees;

    switch (mode)
    {
    case AatMechanicalMode::Continuous360:
        return bearingDegrees >= -180.0 && bearingDegrees < 180.0
            && elevationDegrees >= 0.0 && elevationDegrees <= 90.0;

    case AatMechanicalMode::Clip180:
        if (target.azimuthDegrees < -90.0)
            target.azimuthDegrees = -90.0;
        else if (target.azimuthDegrees > 90.0)
            target.azimuthDegrees = 90.0;
        return elevationDegrees >= 0.0 && elevationDegrees <= 90.0;

    case AatMechanicalMode::Flip180:
        if (target.azimuthDegrees < -90.0)
        {
            target.azimuthDegrees = -180.0 - target.azimuthDegrees;
            target.elevationDegrees = 180.0 - target.elevationDegrees;
        }
        else if (target.azimuthDegrees > 90.0)
        {
            target.azimuthDegrees = 180.0 - target.azimuthDegrees;
            target.elevationDegrees = 180.0 - target.elevationDegrees;
        }
        return target.azimuthDegrees >= -90.0 && target.azimuthDegrees <= 90.0
            && target.elevationDegrees >= 0.0 && target.elevationDegrees <= 180.0;
    }

    return false;
}

bool AatMechanicalProfileSupportsMode(const AatMechanicalProfile &profile,
    AatMechanicalMode mode)
{
    if (!IsFinite(profile.panMinDegrees) || !IsFinite(profile.panMaxDegrees)
        || !IsFinite(profile.tiltMinDegrees) || !IsFinite(profile.tiltMaxDegrees))
        return false;

    switch (mode)
    {
    case AatMechanicalMode::Continuous360:
        return profile.supportsContinuousPan
            && profile.panMinDegrees <= -180.0 && profile.panMaxDegrees >= 180.0
            && ProfileCoversTilt(profile, 0.0, 90.0);

    case AatMechanicalMode::Clip180:
        return profile.supportsClip180Pan && ProfileCoversPan(profile, -90.0, 90.0)
            && ProfileCoversTilt(profile, 0.0, 90.0);

    case AatMechanicalMode::Flip180:
        return profile.supportsFlip180 && ProfileCoversPan(profile, -90.0, 90.0)
            && ProfileCoversTilt(profile, 0.0, 180.0);
    }

    return false;
}

double AatStepsPerDegree(double motorStepsPerRevolution, double microsteps,
    double gearRatio)
{
    if (!IsFinite(motorStepsPerRevolution) || !IsFinite(microsteps)
        || !IsFinite(gearRatio) || motorStepsPerRevolution <= 0.0
        || microsteps <= 0.0 || gearRatio <= 0.0)
        return 0.0;

    return motorStepsPerRevolution * microsteps * gearRatio / 360.0;
}

uint32_t AatNormalizeAzimuthDegrees(double degrees)
{
    if (!IsFinite(degrees))
        return 0;

    const int32_t roundedDegrees = static_cast<int32_t>(std::lround(degrees));
    return static_cast<uint32_t>((roundedDegrees % 360 + 360) % 360);
}

double AatNearestEquivalentAngle(double currentDegrees, double requestedDegrees,
    double hysteresisDegrees)
{
    if (!IsFinite(currentDegrees) || !IsFinite(requestedDegrees)
        || !IsFinite(hysteresisDegrees))
        return currentDegrees;

    const double turns = std::floor((currentDegrees - requestedDegrees + 180.0) / 360.0);
    double equivalent = requestedDegrees + turns * 360.0;
    const double distance = equivalent - currentDegrees;

    if (std::fabs(std::fabs(distance) - 180.0) <= hysteresisDegrees)
        return currentDegrees + 180.0;

    return equivalent;
}

int32_t AatDegreesToSteps(double degrees, double stepsPerDegree)
{
    if (!IsFinite(degrees) || !IsFinite(stepsPerDegree) || stepsPerDegree <= 0.0)
        return 0;

    return static_cast<int32_t>(std::lround(degrees * stepsPerDegree));
}
