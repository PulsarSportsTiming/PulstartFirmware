#pragma once

#include "LampCommands.h"
#include <HardwareSerial.h>

// Global stage active flags
extern bool leftStageActive;
extern bool rightStageActive;

// External hook implemented in the main sketch to publish the command over MQTT
extern void broadcastOutputCommand(char cmd);

// Helper: Send command only if state changed
inline void controlLamp(HardwareSerial& serial, bool inputActive, char onCommand, char offCommand, bool& lastState) {
    if (inputActive != lastState) {
        lastState = inputActive;
        char cmd = inputActive ? onCommand : offCommand;
        serial.println(cmd);
        // publish the exact same single-character command to MQTT (implemented in main)
        broadcastOutputCommand(cmd);
    }
}

// Persistent state variables for each lamp
static bool lastLeftPreStage = false;
static bool lastLeftStage    = false;
static bool lastRightPreStage = false;
static bool lastRightStage    = false;
static bool lastReadyState = false;
static bool lastBothGreensState = false;

inline void invalidateLampStateCache() {
    lastLeftPreStage = false;
    lastLeftStage = false;
    lastRightPreStage = false;
    lastRightStage = false;
    lastReadyState = false;
    lastBothGreensState = false;
}

inline void updateLamps(HardwareSerial& serial,
                        bool leftPreStage,
                        bool leftStageActive,
                        bool rightPreStage,
                        bool rightStageActive) {
    
    // PreStage: ON when input is LOW
    controlLamp(serial, leftPreStage, outLeftPreStageOn, outLeftPreStageOff, lastLeftPreStage);
    controlLamp(serial, rightPreStage, outRightPreStageOn, outRightPreStageOff, lastRightPreStage);

    controlLamp(serial, leftStageActive, outLeftStageOn, outLeftStageOff, lastLeftStage);
    controlLamp(serial, rightStageActive, outRightStageOn, outRightStageOff, lastRightStage);
}