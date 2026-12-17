#include "wing_params.h"
#include "wing_config.h"

#include <math.h>

// --------------------------------
// Change notification
// --------------------------------

static ParameterChangedCallback parameterChangedCallback = nullptr;

void setParameterChangedCallback(ParameterChangedCallback callback)
{
    parameterChangedCallback = callback;
}

static void notifyParameterChanged(int id)
{
    if (parameterChangedCallback != nullptr)
        parameterChangedCallback(id);
}

// --------------------------------
// Parameter metadata
// --------------------------------

bool isValidParameterId(int id)
{
    return id >= 0 && id < PARAM_COUNT;
}

bool isDiscreteParameter(int id)
{
    return id == FLAP_WAVEFORM ||
           id == QUICK_RETURN ||
           id == ON_OFF;
}

// --------------------------------
// Read a parameter
// --------------------------------

bool getParameter(int id, float &value)
{
    switch (id)
    {
        case LEFT_NEUTRAL:
            value = WING_CONFIG.LEFT_NEUTRAL_ANGLE;
            return true;

        case RIGHT_NEUTRAL:
            value = WING_CONFIG.RIGHT_NEUTRAL_ANGLE;
            return true;

        case FLAP_FREQUENCY:
            value = WING_CONFIG.FLAP_FREQUENCY;
            return true;

        case FLAP_AMPLITUDE:
            value = WING_CONFIG.FLAP_AMPLITUDE;
            return true;

        case MAX_FLAP_AMPLITUDE:
            value = WING_CONFIG.MAX_FLAP_AMPLITUDE;
            return true;

        case STEERING:
            value = WING_CONFIG.STEERING;
            return true;

        case FLAP_WAVEFORM:
            value = (float)WING_CONFIG.FLAP_WAVEFORM;
            return true;

        case LEFT_MULTIPLIER:
            value = WING_CONFIG.LEFT_AMPLITUDE_MULTIPLIER;
            return true;

        case RIGHT_MULTIPLIER:
            value = WING_CONFIG.RIGHT_AMPLITUDE_MULTIPLIER;
            return true;

        case QUICK_RETURN:
            value = WING_CONFIG.QUICK_RETURN ? 1.0f : 0.0f;
            return true;

        case ON_OFF:
            value = WING_CONFIG.ON_OFF ? 1.0f : 0.0f;
            return true;

        case DOWN_FRACTION:
            value = WING_CONFIG.DOWN_FRACTION;
            return true;

        case LEFT_START_ANGLE:
            value = WING_CONFIG.LEFT_START_ANGLE;
            return true;

        case RIGHT_START_ANGLE:
            value = WING_CONFIG.RIGHT_START_ANGLE;
            return true;

        default:
            return false;
    }
}

// --------------------------------
// Validate and write a parameter
// --------------------------------

bool setParameter(int id, float value)
{
    if (!isfinite(value))
        return false;

    // Set when changing the max amplitude forces the current amplitude down
    bool amplitudeClamped = false;

    switch (id)
    {
        case LEFT_NEUTRAL:
            if (value < LEFT_SERVO_MIN_ANGLE ||
                value > LEFT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.LEFT_NEUTRAL_ANGLE = value;
            break;

        case RIGHT_NEUTRAL:
            if (value < RIGHT_SERVO_MIN_ANGLE ||
                value > RIGHT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.RIGHT_NEUTRAL_ANGLE = value;
            break;

        case FLAP_FREQUENCY:
            if (value <= 0.0f)
                return false;
            WING_CONFIG.FLAP_FREQUENCY = value;
            break;

        case FLAP_AMPLITUDE:
            if (value < 0.0f ||
                value > WING_CONFIG.MAX_FLAP_AMPLITUDE)
                return false;
            WING_CONFIG.FLAP_AMPLITUDE = value;
            break;

        case MAX_FLAP_AMPLITUDE:
            if (value < 0.0f)
                return false;
            WING_CONFIG.MAX_FLAP_AMPLITUDE = value;

            if (WING_CONFIG.FLAP_AMPLITUDE > value)
            {
                WING_CONFIG.FLAP_AMPLITUDE = value;
                amplitudeClamped = true;
            }
            break;

        case STEERING:
            if (value < -MAX_STEERING_INPUT ||
                value > MAX_STEERING_INPUT)
                return false;
            WING_CONFIG.STEERING = value;
            break;

        case FLAP_WAVEFORM:
            if (value == 0.0f)
                WING_CONFIG.FLAP_WAVEFORM = TRIANGLE;
            else if (value == 1.0f)
                WING_CONFIG.FLAP_WAVEFORM = SINE;
            else
                return false;
            break;

        case LEFT_MULTIPLIER:
            if (value < 0.0f)
                return false;
            WING_CONFIG.LEFT_AMPLITUDE_MULTIPLIER = value;
            break;

        case RIGHT_MULTIPLIER:
            if (value < 0.0f)
                return false;
            WING_CONFIG.RIGHT_AMPLITUDE_MULTIPLIER = value;
            break;

        case QUICK_RETURN:
            if (value == 0.0f)
                WING_CONFIG.QUICK_RETURN = false;
            else if (value == 1.0f)
                WING_CONFIG.QUICK_RETURN = true;
            else
                return false;
            break;

        case ON_OFF:
            if (value == 0.0f)
                WING_CONFIG.ON_OFF = false;
            else if (value == 1.0f)
                WING_CONFIG.ON_OFF = true;
            else
                return false;
            break;

        case DOWN_FRACTION:
            if (value <= 0.0f || value >= 1.0f)
                return false;
            WING_CONFIG.DOWN_FRACTION = value;
            break;

        case LEFT_START_ANGLE:
            if (value < LEFT_SERVO_MIN_ANGLE ||
                value > LEFT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.LEFT_START_ANGLE = value;
            break;

        case RIGHT_START_ANGLE:
            if (value < RIGHT_SERVO_MIN_ANGLE ||
                value > RIGHT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.RIGHT_START_ANGLE = value;
            break;

        default:
            return false; // Unknown parameter
    }

    // Always notify on success, even if the value is unchanged, so the
    // sender gets a confirmation for every accepted write.
    notifyParameterChanged(id);

    if (amplitudeClamped)
        notifyParameterChanged(FLAP_AMPLITUDE);

    return true;
}

// --------------------------------
// Emergency stop
// --------------------------------

void emergencyStop()
{
    WING_CONFIG.ON_OFF = false;
    notifyParameterChanged(ON_OFF);
}