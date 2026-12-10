#include "ble_control.h"
#include "wing_config.h"

#include <ArduinoBLE.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// --------------------------------
// BLE identifiers
// --------------------------------

static BLEService ornithopterService(
    "19B10000-E8F2-537E-4F6C-D104768A1214"
);

// characteristic for receiving commands from app
static BLECharacteristic commandCharacteristic(
    "19B10001-E8F2-537E-4F6C-D104768A1214",
    BLEWrite,
    20,
    false
);

// characteristic for reading state snapshots on app
// accommodates full wing config in CSV string
static BLECharacteristic stateCharacteristic(
    "19B10002-E8F2-537E-4F6C-D104768A1214",
    BLERead,
    64,
    false
);

// characteristic for sending invidual parameter updates to app
static BLECharacteristic stateUpdateCharacteristic(
    "19B10003-E8F2-537E-4F6C-D104768A1214",
    BLENotify,
    20,
    false
);

static char receivedPacket[21];

static char statePacket[65];

// --------------------------------
// Parameter IDs
// --------------------------------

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

// --------------------------------
// Parameter validation and updates
// --------------------------------

static bool updateParameter(int id, float value)
{
    if (!isfinite(value))
        return false;
    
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
            if (value <= 0.0)
                return false;
            WING_CONFIG.FLAP_FREQUENCY = value;
            break;

        case FLAP_AMPLITUDE:
            if (value < 0.0 ||
                 value > WING_CONFIG.MAX_FLAP_AMPLITUDE)
                return false;
            WING_CONFIG.FLAP_AMPLITUDE = value;
            break;

        case MAX_FLAP_AMPLITUDE:
            if (value < 0.0)
                return false;
            WING_CONFIG.MAX_FLAP_AMPLITUDE = value;

            if (WING_CONFIG.FLAP_AMPLITUDE > value)
                WING_CONFIG.FLAP_AMPLITUDE = value;
            break;

        case STEERING:
            if (value < -MAX_STEERING_INPUT || value > MAX_STEERING_INPUT)
                return false;
            WING_CONFIG.STEERING = value;
            break;

        case FLAP_WAVEFORM:
            if (value == 0.0)
                WING_CONFIG.FLAP_WAVEFORM = TRIANGLE;
            else if (value == 1.0)
                WING_CONFIG.FLAP_WAVEFORM = SINE;
            else
                return false;
            break;

        case LEFT_MULTIPLIER:
            if (value < 0.0)
                return false;
            WING_CONFIG.LEFT_AMPLITUDE_MULTIPLIER = value;
            break;

        case RIGHT_MULTIPLIER:
            if (value < 0.0)
                return false;
            WING_CONFIG.RIGHT_AMPLITUDE_MULTIPLIER = value;
            break;

        case QUICK_RETURN:
            if (value == 0.0)
                WING_CONFIG.QUICK_RETURN = false;
            else if (value == 1.0)
                WING_CONFIG.QUICK_RETURN = true;
            else
                return false;
            break;

        case DOWN_FRACTION:
            if (value <= 0.0 || value >= 1.0)
                return false;
            WING_CONFIG.DOWN_FRACTION = value;
            break;

        case LEFT_START_ANGLE:
            if (value < LEFT_SERVO_MIN_ANGLE || value > LEFT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.LEFT_START_ANGLE = value;
            break;

        case RIGHT_START_ANGLE:
            if (value < RIGHT_SERVO_MIN_ANGLE || value > RIGHT_SERVO_MAX_ANGLE)
                return false;
            WING_CONFIG.RIGHT_START_ANGLE = value;
            break;

        case ON_OFF:
            if (value == 0.0)
                WING_CONFIG.ON_OFF = false;
            else if (value == 1.0)
                WING_CONFIG.ON_OFF = true;
            else
                return false;
            break;

        default:
            return false; // Unknown parameter
    }

    return true; // Parameter updated successfully
};

// --------------------------------
// State serialization
// --------------------------------

// Converts WING_CONFIG into a full CSV string
//
// Order:
// 0: LEFT_NEUTRAL
// 1: RIGHT_NEUTRAL
// 2: FLAP_FREQUENCY
// 3: FLAP_AMPLITUDE
// 4: MAX_FLAP_AMPLITUDE
// 5: STEERING
// 6: FLAP_WAVEFORM
// 7: LEFT_MULTIPLIER
// 8: RIGHT_MULTIPLIER
// 9: QUICK_RETURN
// 10: ON_OFF
static bool serializeState()
{
    int written = snprintf(
        statePacket,
        sizeof(statePacket),
        "%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%d,%.2f,%.2f,%d,%d",
        WING_CONFIG.LEFT_NEUTRAL_ANGLE,
        WING_CONFIG.RIGHT_NEUTRAL_ANGLE,
        WING_CONFIG.FLAP_FREQUENCY,
        WING_CONFIG.FLAP_AMPLITUDE,
        WING_CONFIG.MAX_FLAP_AMPLITUDE,
        WING_CONFIG.STEERING,
        (int)WING_CONFIG.FLAP_WAVEFORM,
        WING_CONFIG.LEFT_AMPLITUDE_MULTIPLIER,
        WING_CONFIG.RIGHT_AMPLITUDE_MULTIPLIER,
        (int)WING_CONFIG.QUICK_RETURN,
        (int)WING_CONFIG.ON_OFF
    );

    return (written > 0 && written < (int)sizeof(statePacket));
}

// Publish full state snapshot
static bool publishStateSnapshot()
{
    if (!serializeState())
        return false;

    return stateCharacteristic.writeValue(
        (const uint8_t*)statePacket,
        strlen(statePacket)
    );
}

// Notify individual parameter update
// Sends an individual ID value pair notification
static bool notifyParameterValue(int id, float value)
{
    char updatePacket[21];

    int written = snprintf(
        updatePacket,
        sizeof(updatePacket),
        "%d,%.2f",
        id,
        value
    );

    if (written <= 0 || written >= (int)sizeof(updatePacket))
        return false;

    return stateUpdateCharacteristic.writeValue(
        (const uint8_t*)updatePacket,
        written
    );
}

// Notify the updated parameter
static void publishParameterUpdate(int id)
{
    float updatedValue;

    switch (id)
    {
        case LEFT_NEUTRAL:
            updatedValue = WING_CONFIG.LEFT_NEUTRAL_ANGLE;
            break;

        case RIGHT_NEUTRAL:
            updatedValue = WING_CONFIG.RIGHT_NEUTRAL_ANGLE;
            break;

        case FLAP_FREQUENCY:
            updatedValue = WING_CONFIG.FLAP_FREQUENCY;
            break;

        case FLAP_AMPLITUDE:
            updatedValue = WING_CONFIG.FLAP_AMPLITUDE;
            break;

        case MAX_FLAP_AMPLITUDE:
            updatedValue = WING_CONFIG.MAX_FLAP_AMPLITUDE;
            break;

        case STEERING:
            updatedValue = WING_CONFIG.STEERING;
            break;

        case FLAP_WAVEFORM:
            updatedValue = (float)WING_CONFIG.FLAP_WAVEFORM;
            break;

        case LEFT_MULTIPLIER:
            updatedValue = WING_CONFIG.LEFT_AMPLITUDE_MULTIPLIER;
            break;

        case RIGHT_MULTIPLIER:
            updatedValue = WING_CONFIG.RIGHT_AMPLITUDE_MULTIPLIER;
            break;

        case QUICK_RETURN:
            updatedValue = (float)WING_CONFIG.QUICK_RETURN;
            break;

        case ON_OFF:
            updatedValue = (float)WING_CONFIG.ON_OFF;
            break;

        default:
            return; // Unknown parameter
    }

    // Notify the parameter that was successfully changed
    notifyParameterValue(id, updatedValue);

    // Maximum amplitude clamping flapping amplitude if necessary
    if (id == MAX_FLAP_AMPLITUDE)
    {
        if (WING_CONFIG.FLAP_AMPLITUDE > WING_CONFIG.MAX_FLAP_AMPLITUDE)
        {
            notifyParameterValue(FLAP_AMPLITUDE, WING_CONFIG.MAX_FLAP_AMPLITUDE);
        }
    }

    // Refresh the full snapshot for future reads
    publishStateSnapshot();
}

// --------------------------------
// Parse incoming text packet
// --------------------------------

// Packet format: "<id>,<value>"

static bool processPacket(const char* packet)
{
    char packetBuffer[21];

    strncpy(packetBuffer, packet, 20);
    packetBuffer[20] = '\0';

    char* separator = strchr(packetBuffer, ',');

    if (separator == nullptr)
    {
        WING_CONFIG.FLAP_FREQUENCY = 0.0; // Emergency stop
        return false;
    }
    *separator = '\0';

    char* idEnd;
    char* valueEnd;

    long id = strtol(packetBuffer, &idEnd, 10);
    float value = strtof(separator + 1, &valueEnd);

    if (idEnd == packetBuffer || *idEnd != '\0')
        return false;

    if (valueEnd == separator + 1 || *valueEnd != '\0')
        return false;

    if (id < LEFT_NEUTRAL || id > RIGHT_START_ANGLE)
        return false;

    return updateParameter((int)id, value);
};

// --------------------------------
// BLE initialization
// --------------------------------

bool initBLE()
{
    Serial.println("Initializing BLE...");

    if(!BLE.begin())
    {
        Serial.println("BLE initialization failed!");
        return false;
    }

    BLE.setLocalName("LenGreenMoth");
    BLE.setAdvertisedService(ornithopterService);

    ornithopterService.addCharacteristic(commandCharacteristic);
    ornithopterService.addCharacteristic(stateCharacteristic);
    ornithopterService.addCharacteristic(stateUpdateCharacteristic);

    BLE.addService(ornithopterService);

    commandCharacteristic.writeValue("Ready");

    BLE.advertise();

    Serial.println("BLE READY");

    return true;
}

// --------------------------------
// BLE update loop
// --------------------------------

bool updateBLE()
{
    // Process pending BLE events
    BLE.poll();

    if (!commandCharacteristic.written())
        return false;
    
    int packetLength = commandCharacteristic.valueLength();

    if (packetLength <= 0 || packetLength > 20)
    {
        Serial.println("Invalid packet length received.");
        return false;
    }

    commandCharacteristic.readValue(
        (uint8_t*)receivedPacket,
        packetLength
    );

    receivedPacket[packetLength] = '\0';

    Serial.print("BLE packet received: ");
    Serial.println(receivedPacket);

    if(processPacket(receivedPacket))
    {
        Serial.println("Configuration updated!");
        
        int updatedID = atoi(receivedPacket);
        publishParameterUpdate(updatedID);

        return true;
    }
    else
    {
        Serial.print("Invalid packet received from BLE: ");
        Serial.println(receivedPacket);
        return false;
    }
}