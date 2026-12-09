#if defined(AAT_BACKPACK) && !defined(AAT_STEPPER_BACKPACK)
#include "module_aat_actuator.h"
#include "config.h"

#include <Arduino.h>
#if defined(ESP32)
#include "ESP32Servo.h"
#else
#include <Servo.h>
#endif

namespace {

constexpr uint32_t UPDATE_INTERVAL_MS = 10U;
constexpr uint8_t IDX_AZIM = 0;
constexpr uint8_t IDX_ELEV = 1;

#if defined(PIN_SERVO_AZIM)
Servo azimuthServo;
#endif
#if defined(PIN_SERVO_ELEV)
Servo elevationServo;
#endif

uint32_t lastUpdateMs;
uint32_t lastAzimuthFlipMs;
int32_t servoPosition[2];
AatMechanicalTarget estimatedTarget;
bool ready;

int32_t ServoTarget(const AatMechanicalTarget &target, uint8_t index)
{
    const AatMechanicalMode mode = static_cast<AatMechanicalMode>(config.GetAatServoMode());
    if (index == IDX_AZIM)
    {
        if (mode == AatMechanicalMode::Continuous360)
            return map(static_cast<int32_t>(target.azimuthDegrees), -180, 179,
                config.GetAatServoLow(index), config.GetAatServoHigh(index));
        return map(static_cast<int32_t>(target.azimuthDegrees), -90, 90,
            config.GetAatServoLow(index), config.GetAatServoHigh(index));
    }

    return map(static_cast<int32_t>(target.elevationDegrees), 0,
        mode == AatMechanicalMode::Flip180 ? 180 : 90,
        config.GetAatServoLow(index), config.GetAatServoHigh(index));
}

void UpdateEstimatedTarget()
{
    const AatMechanicalMode mode = static_cast<AatMechanicalMode>(config.GetAatServoMode());
    estimatedTarget.azimuthDegrees = mode == AatMechanicalMode::Continuous360
        ? map(servoPosition[IDX_AZIM], config.GetAatServoLow(IDX_AZIM),
            config.GetAatServoHigh(IDX_AZIM), -180, 179)
        : map(servoPosition[IDX_AZIM], config.GetAatServoLow(IDX_AZIM),
            config.GetAatServoHigh(IDX_AZIM), -90, 90);
    estimatedTarget.elevationDegrees = map(servoPosition[IDX_ELEV],
        config.GetAatServoLow(IDX_ELEV), config.GetAatServoHigh(IDX_ELEV), 0,
        mode == AatMechanicalMode::Flip180 ? 180 : 90);
}

} // namespace

namespace AatActuator
{

void Init()
{
    for (uint8_t index = IDX_AZIM; index <= IDX_ELEV; ++index)
        servoPosition[index] = (config.GetAatServoLow(index) + config.GetAatServoHigh(index)) / 2;

#if defined(PIN_SERVO_AZIM)
    azimuthServo.attach(PIN_SERVO_AZIM, 500, 2500);
    azimuthServo.write(servoPosition[IDX_AZIM]);
#endif
#if defined(PIN_SERVO_ELEV)
    elevationServo.attach(PIN_SERVO_ELEV, 500, 2500);
    elevationServo.write(servoPosition[IDX_ELEV]);
#endif
    // Equal endpoints would divide by zero in the mapping
    if (config.GetAatServoEndpointsValid())
        UpdateEstimatedTarget();
    ready = true;
}

void Tick(uint32_t)
{
}

bool Update(const AatMechanicalTarget &target, uint32_t now)
{
    if (!IsReady())
        return false;
    if (now - lastUpdateMs < UPDATE_INTERVAL_MS)
        return true;
    lastUpdateMs = now;

    const int32_t newPosition[] = { ServoTarget(target, IDX_AZIM), ServoTarget(target, IDX_ELEV) };
    for (uint8_t index = IDX_AZIM; index <= IDX_ELEV; ++index)
    {
        const int32_t SMOOTHNESS_US_PER_STEP = config.GetAatServoSmooth() < 3 ? 6 : 4;
        const int32_t range = config.GetAatServoHigh(index) - config.GetAatServoLow(index);
        const int32_t difference = newPosition[index] - servoPosition[index];
        const int32_t maxDifference = (10 - config.GetAatServoSmooth()) * SMOOTHNESS_US_PER_STEP;

        if (config.GetAatAzimuthServoFastFlip() && index == IDX_AZIM
            && (abs(difference) * 100 / range) > 80)
        {
            constexpr uint32_t AZIM_FLIP_MIN_DELAY = 2000U;
            if (now - lastAzimuthFlipMs > AZIM_FLIP_MIN_DELAY)
            {
                servoPosition[index] = newPosition[index];
                lastAzimuthFlipMs = now;
            }
            else if (difference < 0)
                servoPosition[index] = constrain(servoPosition[index] + maxDifference,
                    servoPosition[index], config.GetAatServoHigh(index));
            else
                servoPosition[index] = constrain(servoPosition[index] - maxDifference,
                    config.GetAatServoLow(index), servoPosition[index]);
        }
        else
            servoPosition[index] += constrain(difference, -maxDifference, maxDifference);
    }

#if defined(PIN_SERVO_AZIM)
    azimuthServo.writeMicroseconds(servoPosition[IDX_AZIM]);
#endif
#if defined(PIN_SERVO_ELEV)
    elevationServo.writeMicroseconds(servoPosition[IDX_ELEV]);
#endif
    UpdateEstimatedTarget();
    return true;
}

void StopMotion()
{
}

bool IsReady()
{
    // Equal endpoints would divide by zero in the mapping
    return ready && config.GetAatServoEndpointsValid();
}

bool SupportsMode(AatMechanicalMode mode)
{
    return mode == AatMechanicalMode::Continuous360
        || mode == AatMechanicalMode::Clip180
        || mode == AatMechanicalMode::Flip180;
}

void GetEstimatedTarget(AatMechanicalTarget &target)
{
    target = estimatedTarget;
}

const char *Type()
{
    return "servo";
}

} // namespace AatActuator
#endif
