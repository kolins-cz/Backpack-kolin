#if defined(AAT_BACKPACK) && defined(AAT_STEPPER_BACKPACK)
#include "module_aat_actuator.h"
#include "config.h"

#include <Arduino.h>
#include <FastAccelStepper.h>

#if !defined(PIN_STEPPER_AZIM_STEP) || !defined(PIN_STEPPER_AZIM_DIR) \
    || !defined(PIN_STEPPER_ELEV_STEP) || !defined(PIN_STEPPER_ELEV_DIR) \
    || !defined(AAT_STEPPERS_ACTIVE_LOW) \
    || !defined(AAT_STEPPER_MOTOR_STEPS_PER_REVOLUTION) || !defined(AAT_STEPPER_MICROSTEPS) \
    || !defined(AAT_STEPPER_AZIM_GEAR_RATIO) || !defined(AAT_STEPPER_ELEV_GEAR_RATIO)
#error "Incomplete AAT stepper hardware profile"
#endif
#if !defined(PIN_STEPPER_ENABLE) && !defined(AAT_STEPPER_ALWAYS_ENABLED)
#error "AAT stepper hardware must define an enable pin or fixed enable state"
#endif

namespace {

constexpr double AZIM_STEPS_PER_DEGREE = AAT_STEPPER_MOTOR_STEPS_PER_REVOLUTION
    * AAT_STEPPER_MICROSTEPS * AAT_STEPPER_AZIM_GEAR_RATIO / 360.0;
constexpr double ELEV_STEPS_PER_DEGREE = AAT_STEPPER_MOTOR_STEPS_PER_REVOLUTION
    * AAT_STEPPER_MICROSTEPS * AAT_STEPPER_ELEV_GEAR_RATIO / 360.0;

static_assert(AAT_STEPPER_MOTOR_STEPS_PER_REVOLUTION > 0, "Invalid stepper motor geometry");
static_assert(AAT_STEPPER_MICROSTEPS > 0, "Invalid stepper microstepping");
static_assert(AZIM_STEPS_PER_DEGREE > 0.0 && ELEV_STEPS_PER_DEGREE > 0.0,
    "Invalid stepper gearing");
static_assert(AAT_STEPPER_AZIM_MAX_DEG_PER_SECOND > 0.0,
    "Invalid pan speed");
static_assert(AAT_STEPPER_ELEV_MAX_DEG_PER_SECOND > 0.0,
    "Invalid tilt speed");
static_assert(AAT_STEPPER_AZIM_ACCEL_DEG_PER_SECOND2 > 0.0,
    "Invalid pan acceleration");
static_assert(AAT_STEPPER_ELEV_ACCEL_DEG_PER_SECOND2 > 0.0,
    "Invalid tilt acceleration");
static_assert(AAT_STEPPER_SETTLE_MS >= 0, "Invalid settle delay");
static_assert(AAT_STEPPER_ELEV_INITIAL_DEGREES >= AAT_STEPPER_ELEV_PHYSICAL_MIN_DEGREES
    && AAT_STEPPER_ELEV_INITIAL_DEGREES <= AAT_STEPPER_ELEV_PHYSICAL_MAX_DEGREES,
    "Initial tilt is outside physical travel");
#if defined(AAT_STEPPER_SUPPORT_FLIP180)
static_assert(AAT_STEPPER_ELEV_MAX_DEGREES >= 180.0,
    "Flip180 needs tilt travel up to 180 degrees");
#endif

FastAccelStepperEngine engine;
FastAccelStepper *azimuthStepper;
FastAccelStepper *elevationStepper;
uint32_t initStartedMs;
double panTargetDegrees;
int32_t azimuthCommandSteps;
int32_t elevationCommandSteps;
bool commandsStale;
bool ready;
bool failed;

void SetEnabled(bool enabled)
{
#if !defined(AAT_STEPPER_ALWAYS_ENABLED)
    digitalWrite(PIN_STEPPER_ENABLE,
        enabled == (AAT_STEPPERS_ACTIVE_LOW != 0) ? LOW : HIGH);
#else
    (void)enabled;
#endif
}

bool ConfigureStepper(FastAccelStepper *stepper, uint8_t directionPin,
    bool directionReversed, double stepsPerDegree, double speedDegreesPerSecond,
    double accelerationDegreesPerSecond2)
{
    if (stepper == nullptr)
        return false;
    stepper->setDirectionPin(directionPin, !directionReversed);
    stepper->setAutoEnable(false);
    stepper->setSpeedInHz(static_cast<uint32_t>(speedDegreesPerSecond * stepsPerDegree));
    stepper->setAcceleration(static_cast<uint32_t>(
        accelerationDegreesPerSecond2 * stepsPerDegree));
    return true;
}

void FinishInit()
{
    engine.init();
    azimuthStepper = engine.stepperConnectToPin(PIN_STEPPER_AZIM_STEP);
    elevationStepper = engine.stepperConnectToPin(PIN_STEPPER_ELEV_STEP);
    if (!ConfigureStepper(azimuthStepper, PIN_STEPPER_AZIM_DIR,
            AAT_STEPPER_AZIM_DIRECTION_REVERSED, AZIM_STEPS_PER_DEGREE,
            AAT_STEPPER_AZIM_MAX_DEG_PER_SECOND, AAT_STEPPER_AZIM_ACCEL_DEG_PER_SECOND2)
        || !ConfigureStepper(elevationStepper, PIN_STEPPER_ELEV_DIR,
            AAT_STEPPER_ELEV_DIRECTION_REVERSED, ELEV_STEPS_PER_DEGREE,
            AAT_STEPPER_ELEV_MAX_DEG_PER_SECOND, AAT_STEPPER_ELEV_ACCEL_DEG_PER_SECOND2))
    {
        failed = true;
        SetEnabled(false);
        return;
    }

    panTargetDegrees = AAT_STEPPER_AZIM_INITIAL_DEGREES;
    azimuthCommandSteps = AatDegreesToSteps(panTargetDegrees, AZIM_STEPS_PER_DEGREE);
    elevationCommandSteps = AatDegreesToSteps(
        AAT_STEPPER_ELEV_INITIAL_DEGREES, ELEV_STEPS_PER_DEGREE);
    azimuthStepper->setCurrentPosition(azimuthCommandSteps);
    elevationStepper->setCurrentPosition(elevationCommandSteps);
    SetEnabled(true);
    ready = true;
}

} // namespace

namespace AatActuator
{

void Init()
{
#if !defined(AAT_STEPPER_ALWAYS_ENABLED)
    pinMode(PIN_STEPPER_ENABLE, OUTPUT);
#endif
    SetEnabled(false);
    initStartedMs = millis();
}

void Tick(uint32_t now)
{
    if (!ready && !failed && now - initStartedMs >= AAT_STEPPER_SETTLE_MS)
        FinishInit();
}

bool Update(const AatMechanicalTarget &target, uint32_t now)
{
    Tick(now);
    if (!ready || target.elevationDegrees < AAT_STEPPER_ELEV_MIN_DEGREES
        || target.elevationDegrees > AAT_STEPPER_ELEV_MAX_DEGREES)
    {
        StopMotion();
        return false;
    }

    const AatMechanicalMode mode = static_cast<AatMechanicalMode>(config.GetAatServoMode());
    if (!SupportsMode(mode))
    {
        StopMotion();
        return false;
    }

    if (mode == AatMechanicalMode::Continuous360)
        panTargetDegrees = AatNearestEquivalentAngle(panTargetDegrees, target.azimuthDegrees);
    else
        panTargetDegrees = target.azimuthDegrees;

    const int32_t azimuthSteps = AatDegreesToSteps(panTargetDegrees, AZIM_STEPS_PER_DEGREE);
    const int32_t elevationSteps = AatDegreesToSteps(
        target.elevationDegrees, ELEV_STEPS_PER_DEGREE);
    if (commandsStale || azimuthSteps != azimuthCommandSteps)
    {
        azimuthStepper->moveTo(azimuthSteps);
        azimuthCommandSteps = azimuthSteps;
    }
    if (commandsStale || elevationSteps != elevationCommandSteps)
    {
        elevationStepper->moveTo(elevationSteps);
        elevationCommandSteps = elevationSteps;
    }
    commandsStale = false;
    return true;
}

void StopMotion()
{
    if (azimuthStepper != nullptr)
        azimuthStepper->stopMove();
    if (elevationStepper != nullptr)
        elevationStepper->stopMove();
    // A stopped move ends short of the cached command, so it must be sent again
    commandsStale = true;
}

bool IsReady()
{
    return ready;
}

bool SupportsMode(AatMechanicalMode mode)
{
#if defined(AAT_STEPPER_SUPPORT_CONTINUOUS_PAN)
    if (mode == AatMechanicalMode::Continuous360)
        return true;
#endif
#if defined(AAT_STEPPER_SUPPORT_CLIP180)
    if (mode == AatMechanicalMode::Clip180)
        return true;
#endif
#if defined(AAT_STEPPER_SUPPORT_FLIP180)
    if (mode == AatMechanicalMode::Flip180)
        return true;
#endif
    return false;
}

void GetEstimatedTarget(AatMechanicalTarget &target)
{
    if (!ready)
    {
        target.azimuthDegrees = AAT_STEPPER_AZIM_INITIAL_DEGREES;
        target.elevationDegrees = AAT_STEPPER_ELEV_INITIAL_DEGREES;
        return;
    }

    // Pan is unbounded internally; report it as a -180..180 bearing
    const double azimuth = azimuthStepper->getCurrentPosition() / AZIM_STEPS_PER_DEGREE;
    target.azimuthDegrees = azimuth - 360.0 * floor((azimuth + 180.0) / 360.0);
    target.elevationDegrees = elevationStepper->getCurrentPosition() / ELEV_STEPS_PER_DEGREE;
}

const char *Type()
{
    return "stepper";
}

} // namespace AatActuator
#endif
