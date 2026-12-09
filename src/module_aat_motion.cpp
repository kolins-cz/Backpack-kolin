#include "module_aat_motion.h"

#include <cmath>

namespace {

bool IsFinite(double value)
{
    return std::isfinite(value);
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

uint32_t AatNormalizeAzimuthDegrees(double degrees)
{
    if (!IsFinite(degrees))
        return 0;

    const int32_t roundedDegrees = static_cast<int32_t>(std::lround(degrees));
    return static_cast<uint32_t>((roundedDegrees % 360 + 360) % 360);
}

double AatNearestEquivalentAngle(double currentDegrees, double requestedDegrees)
{
    if (!IsFinite(currentDegrees) || !IsFinite(requestedDegrees))
        return currentDegrees;

    const double turns = std::floor((currentDegrees - requestedDegrees + 180.0) / 360.0);
    return requestedDegrees + turns * 360.0;
}

int32_t AatDegreesToSteps(double degrees, double stepsPerDegree)
{
    if (!IsFinite(degrees) || !IsFinite(stepsPerDegree) || stepsPerDegree <= 0.0)
        return 0;

    return static_cast<int32_t>(std::lround(degrees * stepsPerDegree));
}
