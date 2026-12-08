
#include "MiniArm_ctl.h"
#include "Ultrasound.h"

#include <stdlib.h>
#include <string.h>
#include <ctype.h>

// Hiwonder hardware interfaces
MiniArm_ctl mi_ctl;
Ultrasound ultrasound;

// Serial communication
constexpr unsigned long BAUD_RATE = 115200;
constexpr unsigned long SENSOR_INTERVAL_MS = 100;

// Input buffer
constexpr size_t BUFFER_SIZE = 64;
char inputBuffer[BUFFER_SIZE];
size_t inputIndex = 0;

// Timing
unsigned long lastSensorRead = 0;

// --------------------------------------------------
// Validate and parse one servo angle (0-180)
// --------------------------------------------------
bool parseAngle(char* token, int& angle) {
    if (token == nullptr) {
        return false;
    }

    char* end = nullptr;
    long value = strtol(token, &end, 10);

    while (*end != '\0' && isspace(*end)) {
        ++end;
    }

    if (end == token || *end != '\0' ||
        value < 0 || value > 180) {
        return false;
    }

    angle = static_cast<int>(value);
    return true;
}

// --------------------------------------------------
// Process MOVE command
// Format: MOVE,a,b,c,d,e
// --------------------------------------------------
void processMove(char* command) {
    int angles[5];

    char* token = strtok(command, ",");

    if (token == nullptr || strcmp(token, "MOVE") != 0) {
        Serial.println("ERR,BAD_COMMAND");
        return;
    }

    uint8_t servoAngles[5];

    for (int i = 0; i < 5; ++i) {
        token = strtok(nullptr, ",");

        if (!parseAngle(token, angles[i])) {
            Serial.println("ERR,INVALID_ANGLE");
            return;
        }

        servoAngles[i] = static_cast<uint8_t>(angles[i]);
    }

    // Reject additional parameters.
    if (strtok(nullptr, ",") != nullptr) {
        Serial.println("ERR,TOO_MANY_VALUES");
        return;
    }

    mi_ctl.set_angles(servoAngles);

    // This confirms transmission, not movement completion.
    Serial.println("ACCEPTED");
}

// --------------------------------------------------
// Read actual servo positions
// --------------------------------------------------
void processRead() {
    uint8_t angles[5] = {0, 0, 0, 0, 0};

    if (!mi_ctl.read_angles(angles)) {
        Serial.println("ERR,READ_FAILED");
        return;
    }

    Serial.print("ANGLES");

    for (int i = 0; i < 5; ++i) {
        Serial.print(",");
        Serial.print(angles[i]);
    }

    Serial.println();
}

// --------------------------------------------------
// Process incoming host commands
// --------------------------------------------------
void processCommand(char* command) {
    if (strcmp(command, "READ") == 0) {
        processRead();
    }
    else if (strncmp(command, "MOVE,", 5) == 0) {
        processMove(command);
    }
    else {
        Serial.println("ERR,UNKNOWN_COMMAND");
    }
}

// --------------------------------------------------
// Read line-based commands without waiting
// --------------------------------------------------
void receiveCommands() {
    while (Serial.available() > 0) {
        char incoming = Serial.read();

        if (incoming == '\r') {
            continue;
        }

        if (incoming == '\n') {
            inputBuffer[inputIndex] = '\0';

            if (inputIndex > 0) {
                processCommand(inputBuffer);
            }

            inputIndex = 0;
            continue;
        }

        if (inputIndex < BUFFER_SIZE - 1) {
            inputBuffer[inputIndex++] = incoming;
        }
        else {
            inputIndex = 0;
            Serial.println("ERR,COMMAND_TOO_LONG");
        }
    }
}

// --------------------------------------------------
// Periodic ultrasonic measurement
// --------------------------------------------------
void updateDistance() {
    unsigned long now = millis();

    if (now - lastSensorRead < SENSOR_INTERVAL_MS) {
        return;
    }

    lastSensorRead = now;

    int distance = ultrasound.Filter();

    Serial.print("DIST,");
    Serial.println(distance);
}

// --------------------------------------------------
// Arduino initialization
// --------------------------------------------------
void setup() {
    Serial.begin(BAUD_RATE);

    mi_ctl.serial_begin();

    Serial.println("READY");
}

// --------------------------------------------------
// Main loop
// --------------------------------------------------
void loop() {
    receiveCommands();
    updateDistance();
}
