#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

#include "wing_config.h"
#include "wing_params.h"
#include "serial_config.h"

static String inputBuffer = "";

// --------------------------------
// Parameter name table
// --------------------------------

// Maps serial command names to parameter IDs, so every parameter
// (including the newer ones) is settable by name.
struct SerialParameter
{
    const char* name;
    int id;
};

static const SerialParameter SERIAL_PARAMETERS[] =
{
    { "LEFT_NEUTRAL",  LEFT_NEUTRAL },
    { "RIGHT_NEUTRAL", RIGHT_NEUTRAL },
    { "FREQ",          FLAP_FREQUENCY },
    { "AMP",           FLAP_AMPLITUDE },
    { "MAX_AMP",       MAX_FLAP_AMPLITUDE },
    { "STEERING",      STEERING },
    { "WAVEFORM",      FLAP_WAVEFORM },     // SINE / TRIANGLE (or 1 / 0)
    { "LEFT_MULT",     LEFT_MULTIPLIER },
    { "RIGHT_MULT",    RIGHT_MULTIPLIER },
    { "QUICK_RETURN",  QUICK_RETURN },      // 0 / 1
    { "ON",            ON_OFF },            // 0 / 1
    { "DOWN_FRACTION", DOWN_FRACTION },
    { "LEFT_START",    LEFT_START_ANGLE },
    { "RIGHT_START",   RIGHT_START_ANGLE }
};

static const int SERIAL_PARAMETER_COUNT =
    sizeof(SERIAL_PARAMETERS) / sizeof(SERIAL_PARAMETERS[0]);

static const SerialParameter* findSerialParameter(const String& name)
{
    for (int i = 0; i < SERIAL_PARAMETER_COUNT; i++)
    {
        if (name == SERIAL_PARAMETERS[i].name)
            return &SERIAL_PARAMETERS[i];
    }

    return nullptr;
}

// --------------------------------
// Display configuration
// --------------------------------

static void showConfig()
{
    Serial.println("--- WING CONFIGURATION ---");

    for (int i = 0; i < SERIAL_PARAMETER_COUNT; i++)
    {
        float value;

        if (!getParameter(SERIAL_PARAMETERS[i].id, value))
            continue;

        Serial.print(SERIAL_PARAMETERS[i].name);
        Serial.print(": ");

        if (SERIAL_PARAMETERS[i].id == FLAP_WAVEFORM)
            Serial.println(value == 1.0f ? "SINE" : "TRIANGLE");
        else if (isDiscreteParameter(SERIAL_PARAMETERS[i].id))
            Serial.println((int)value);
        else
            Serial.println(value, 3);
    }
}

// --------------------------------
// Process completed command
// --------------------------------

// Commands:
//   SHOW
//   STOP
//   SET <NAME> <VALUE>
static void processCommand(String command)
{
    command.trim();

    if (command == "SHOW")
    {
        showConfig();
        return;
    }

    if (command == "STOP")
    {
        emergencyStop();
        Serial.println("Stopped.");
        return;
    }

    if (!command.startsWith("SET "))
    {
        Serial.println("Unknown command.");
        return;
    }

    int separator = command.indexOf(' ', 4);

    if (separator == -1)
    {
        Serial.println("Invalid command format.");
        return;
    }

    String parameterName = command.substring(4, separator);
    String valueString = command.substring(separator + 1);

    parameterName.trim();
    parameterName.toUpperCase();
    valueString.trim();

    const SerialParameter* parameter = findSerialParameter(parameterName);

    if (parameter == nullptr)
    {
        Serial.println("Unknown parameter.");
        return;
    }

    float value;

    // The waveform can be given by name.
    if (parameter->id == FLAP_WAVEFORM)
    {
        valueString.toUpperCase();

        if (valueString == "SINE")
            valueString = "1";
        else if (valueString == "TRIANGLE")
            valueString = "0";
    }

    // Validate numerical input
    if (valueString.length() == 0)
    {
        Serial.println("Missing value.");
        return;
    }

    char *endPointer;
    value = strtof(valueString.c_str(), &endPointer);

    if (endPointer == valueString.c_str() ||
        *endPointer != '\0' ||
        !isfinite(value))
    {
        Serial.println("Invalid numerical value.");
        return;
    }

    // Same validation, and same BLE notification, as a BLE write.
    if (!setParameter(parameter->id, value))
    {
        Serial.println("Value rejected (out of range or invalid).");
        return;
    }

    Serial.println("Configuration updated.");
}

// --------------------------------
// Nonblocking serial interface
// --------------------------------

void processSerialConfig()
{
    while (Serial.available() > 0)
    {
        char incoming = Serial.read();

        if (incoming == '\n')
        {
            processCommand(inputBuffer);
            inputBuffer = "";
        }
        else if (incoming != '\r')
        {
            if (inputBuffer.length() < 64)
                inputBuffer += incoming;
            else
            {
                inputBuffer = "";
                Serial.println("Command too long.");
            }
        }
    }
}