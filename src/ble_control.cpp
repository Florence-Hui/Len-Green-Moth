#include "ble_control.h"
#include "wing_config.h"
#include "wing_params.h"

#include <ArduinoBLE.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// --------------------------------
// Sizes
// --------------------------------

// Incoming commands and notifications are limited to the default
// 20-byte BLE payload.
static const int COMMAND_PACKET_MAX = 20;

// Full state snapshot (14 values). The worst case is about 90 characters,
// so this leaves comfortable headroom.
static const int STATE_PACKET_MAX = 128;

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
    COMMAND_PACKET_MAX,
    false
);

// characteristic for reading state snapshots on app
// holds every parameter as a CSV string, in parameter ID order
static BLECharacteristic stateCharacteristic(
    "19B10002-E8F2-537E-4F6C-D104768A1214",
    BLERead,
    STATE_PACKET_MAX,
    false
);

// characteristic for sending individual parameter updates to app
static BLECharacteristic stateUpdateCharacteristic(
    "19B10003-E8F2-537E-4F6C-D104768A1214",
    BLENotify,
    COMMAND_PACKET_MAX,
    false
);

static char receivedPacket[COMMAND_PACKET_MAX + 1];

static char statePacket[STATE_PACKET_MAX + 1];

// True once initBLE() has finished successfully. Parameter changes made
// before then (or if BLE failed to start) skip the BLE publishing.
static bool bleReady = false;

// Set by the disconnect handler; advertising is restarted from updateBLE()
// rather than from inside the event handler.
static bool advertisingRestartNeeded = false;

// --------------------------------
// Value formatting
// --------------------------------

// Writes one value as text: integers for flags/enums, 3 decimals otherwise.
// Used by both the snapshot and the individual notifications so the two
// always agree. Returns snprintf's result.
static int formatParameterValue(
    int id,
    float value,
    char* out,
    size_t size)
{
    if (isDiscreteParameter(id))
        return snprintf(out, size, "%d", (int)value);

    return snprintf(out, size, "%.3f", value);
}

// --------------------------------
// State serialization
// --------------------------------

// Converts the whole configuration into a CSV string.
//
// Field N is parameter ID N (see wing_params.h):
// 0: LEFT_NEUTRAL        7: LEFT_MULTIPLIER
// 1: RIGHT_NEUTRAL       8: RIGHT_MULTIPLIER
// 2: FLAP_FREQUENCY      9: QUICK_RETURN
// 3: FLAP_AMPLITUDE     10: ON_OFF
// 4: MAX_FLAP_AMPLITUDE 11: DOWN_FRACTION
// 5: STEERING           12: LEFT_START_ANGLE
// 6: FLAP_WAVEFORM      13: RIGHT_START_ANGLE
static bool serializeState()
{
    size_t used = 0;

    for (int id = 0; id < PARAM_COUNT; id++)
    {
        float value;

        if (!getParameter(id, value))
            return false;

        // Comma between fields
        if (id > 0)
        {
            if (used + 1 >= sizeof(statePacket))
                return false;

            statePacket[used++] = ',';
            statePacket[used] = '\0';
        }

        int written = formatParameterValue(
            id,
            value,
            statePacket + used,
            sizeof(statePacket) - used
        );

        if (written < 0 || (size_t)written >= sizeof(statePacket) - used)
            return false; // would not fit

        used += (size_t)written;
    }

    return true;
}

// Publish full state snapshot
static bool publishStateSnapshot()
{
    if (!serializeState())
    {
        Serial.println("State snapshot too large for buffer!");
        return false;
    }

    return stateCharacteristic.writeValue(
        (const uint8_t*)statePacket,
        strlen(statePacket)
    );
}

// --------------------------------
// Notifications
// --------------------------------

// Sends an individual "<id>,<value>" notification
static bool notifyParameterValue(int id, float value)
{
    char updatePacket[COMMAND_PACKET_MAX + 1];

    int written = snprintf(updatePacket, sizeof(updatePacket), "%d,", id);

    if (written <= 0 || written >= (int)sizeof(updatePacket))
        return false;

    int valueWritten = formatParameterValue(
        id,
        value,
        updatePacket + written,
        sizeof(updatePacket) - written
    );

    if (valueWritten <= 0 ||
        written + valueWritten >= (int)sizeof(updatePacket))
        return false;

    return stateUpdateCharacteristic.writeValue(
        (const uint8_t*)updatePacket,
        written + valueWritten
    );
}

// Sends the current actual value of a parameter. Used to tell the app
// when its write was rejected, so it can roll its control back.
static void echoCurrentValue(int id)
{
    float value;

    if (getParameter(id, value))
        notifyParameterValue(id, value);
}

// Called by setParameter()/emergencyStop() after every accepted change,
// no matter where it came from (BLE, serial or failsafe).
// Refreshes the snapshot first so an app that re-reads it right after the
// notification never gets stale data.
static void onParameterChanged(int id)
{
    if (!bleReady)
        return;

    publishStateSnapshot();
    echoCurrentValue(id);
}

// --------------------------------
// Connection events
// --------------------------------

static void onBleConnected(BLEDevice central)
{
    Serial.print("BLE connected: ");
    Serial.println(central.address());

    // Make sure the first read after connecting returns current state.
    publishStateSnapshot();
}

static void onBleDisconnected(BLEDevice central)
{
    Serial.print("BLE disconnected: ");
    Serial.println(central.address());

    // Failsafe: stop flapping when the controller disappears.
    if (WING_CONFIG.ON_OFF)
    {
        Serial.println("Link lost - stopping flapping.");
        setParameter(ON_OFF, 0.0f);
    }

    advertisingRestartNeeded = true;
}

// --------------------------------
// Parse incoming text packet
// --------------------------------

// Packet format: "<id>,<value>"

enum PacketParseResult
{
    PACKET_OK,            // id and value parsed
    PACKET_NO_SEPARATOR,  // no comma: treated as a corrupt/unsafe packet
    PACKET_BAD_FORMAT     // comma present but id or value unreadable
};

// On PACKET_OK, id and value are set. On PACKET_BAD_FORMAT, id is set if
// the ID part was valid (so the caller can echo that parameter's current
// value) and is -1 otherwise.
static PacketParseResult parsePacket(
    const char* packet,
    int& id,
    float& value)
{
    id = -1;
    value = 0.0f;

    char packetBuffer[COMMAND_PACKET_MAX + 1];

    strncpy(packetBuffer, packet, COMMAND_PACKET_MAX);
    packetBuffer[COMMAND_PACKET_MAX] = '\0';

    char* separator = strchr(packetBuffer, ',');

    if (separator == nullptr)
        return PACKET_NO_SEPARATOR;

    *separator = '\0';

    char* idEnd;
    char* valueEnd;

    long parsedId = strtol(packetBuffer, &idEnd, 10);

    if (idEnd == packetBuffer || *idEnd != '\0')
        return PACKET_BAD_FORMAT;

    if (parsedId < 0 || parsedId >= PARAM_COUNT)
        return PACKET_BAD_FORMAT;

    id = (int)parsedId;

    float parsedValue = strtof(separator + 1, &valueEnd);

    if (valueEnd == separator + 1 || *valueEnd != '\0')
        return PACKET_BAD_FORMAT;

    value = parsedValue;

    return PACKET_OK;
}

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

    BLE.setLocalName("NotLenGreenMoth");
    BLE.setAdvertisedService(ornithopterService);

    ornithopterService.addCharacteristic(commandCharacteristic);
    ornithopterService.addCharacteristic(stateCharacteristic);
    ornithopterService.addCharacteristic(stateUpdateCharacteristic);

    BLE.addService(ornithopterService);

    BLE.setEventHandler(BLEConnected, onBleConnected);
    BLE.setEventHandler(BLEDisconnected, onBleDisconnected);

    commandCharacteristic.writeValue("Ready");

    // Publish the initial snapshot so the very first read is valid.
    publishStateSnapshot();

    // From here on, every parameter change (BLE or serial) is published.
    setParameterChangedCallback(onParameterChanged);
    bleReady = true;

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

    // Resume advertising after a disconnect so the app can reconnect.
    // (Harmless if the library has already restarted it.)
    if (advertisingRestartNeeded)
    {
        advertisingRestartNeeded = false;
        BLE.advertise();
    }

    if (!commandCharacteristic.written())
        return false;

    int packetLength = commandCharacteristic.valueLength();

    if (packetLength <= 0 || packetLength > COMMAND_PACKET_MAX)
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

    int id;
    float value;

    PacketParseResult result = parsePacket(receivedPacket, id, value);

    // A packet with no separator is treated as corrupt: stop flapping.
    // emergencyStop() notifies the ON_OFF change to the app.
    if (result == PACKET_NO_SEPARATOR)
    {
        Serial.print("Malformed packet, emergency stop: ");
        Serial.println(receivedPacket);
        emergencyStop();
        return false;
    }

    // setParameter() validates, applies, and (through the changed callback)
    // publishes the notification and the refreshed snapshot.
    if (result == PACKET_OK && setParameter(id, value))
    {
        Serial.println("Configuration updated!");
        return true;
    }

    // Rejected: report the real value for that parameter so the app can
    // roll its control back. If the ID itself was unreadable (id == -1)
    // there is nothing to report.
    Serial.print("Invalid packet received from BLE: ");
    Serial.println(receivedPacket);

    if (isValidParameterId(id))
        echoCurrentValue(id);

    return false;
}