#ifndef WING_PARAMS_H
#define WING_PARAMS_H

#include <Arduino.h>

// ==========================================
// PARAMETER IDS
// ==========================================
//
// These IDs are the BLE protocol. The order is also the field order of the
// state snapshot CSV (field N of the snapshot is parameter ID N).
// Do not renumber without updating the website.

enum ConfigParameter : int {
    LEFT_NEUTRAL = 0,
    RIGHT_NEUTRAL = 1,
    FLAP_FREQUENCY = 2,
    FLAP_AMPLITUDE = 3,
    MAX_FLAP_AMPLITUDE = 4,
    STEERING = 5,
    FLAP_WAVEFORM = 6,
    LEFT_MULTIPLIER = 7,
    RIGHT_MULTIPLIER = 8,
    QUICK_RETURN = 9,
    ON_OFF = 10,
    DOWN_FRACTION = 11,
    LEFT_START_ANGLE = 12,
    RIGHT_START_ANGLE = 13
};

// Number of parameters (valid IDs are 0 .. PARAM_COUNT - 1)
const int PARAM_COUNT = RIGHT_START_ANGLE + 1;


// ==========================================
// CHANGE NOTIFICATION
// ==========================================

// Called after every successful change, whatever its source (BLE, serial,
// failsafe). Receives the ID of the parameter that changed.
typedef void (*ParameterChangedCallback)(int id);

void setParameterChangedCallback(ParameterChangedCallback callback);


// ==========================================
// PARAMETER ACCESS
// ==========================================

// True if id is a known parameter.
bool isValidParameterId(int id);

// True for parameters that are integers or flags (waveform, quick return,
// on/off) rather than continuous values.
bool isDiscreteParameter(int id);

// Reads the current value of a parameter. Returns false for an unknown ID.
bool getParameter(int id, float &value);

// Validates and applies a new value. Returns false (and changes nothing)
// if the ID is unknown or the value is rejected. On success the changed
// callback fires for the parameter, and also for any other parameter that
// had to be adjusted as a side effect (e.g. amplitude clamped by a new max).
bool setParameter(int id, float value);

// Immediately stops flapping (ON_OFF = false) and notifies.
void emergencyStop();

#endif