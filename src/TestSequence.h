#pragma once
#include "LampCommands.h"
#include <HardwareSerial.h>

// Allow TestSequence to call the MQTT publish hook implemented in the main sketch
extern void broadcastOutputCommand(char cmd);

struct LampStep {
    char onCommand;
    char offCommand;
};

constexpr LampStep testSequence[] = {
    // Intro phase
    {allLampsOn,  allLampsOff},
    {allLampsOff, allLampsOff}, // Blank step, lamps stay off

    // Individual lamp test steps
    {outRightRedOn,      outRightRedOff},
    {outLeftRedOn,       outLeftRedOff},
    {outRightGreenOn,    outRightGreenOff},
    {outLeftGreenOn,     outLeftGreenOff},
    {outRightAmber3On,   outRightAmber3Off},
    {outLeftAmber3On,    outLeftAmber3Off},
    {outRightAmber2On,   outRightAmber2Off},
    {outLeftAmber2On,    outLeftAmber2Off},
    {outRightAmber1On,   outRightAmber1Off},
    {outLeftAmber1On,    outLeftAmber1Off},
    {outRightStageOn,    outRightStageOff},
    {outLeftStageOn,     outLeftStageOff},
    {outRightPreStageOn, outRightPreStageOff},
    {outLeftPreStageOn,  outLeftPreStageOff},
    {outReadyOn,         outReadyOff},
    {leftRedRightGreenOn,leftRedRightGreenOff},
    {leftGreenRightRedOn,leftGreenRightRedOff},
    {bothRedsOn,         bothRedsOff},
    {bothGreensOn,       bothGreensOff},
    {bothThirdAmbersOn,  bothThirdAmbersOff},
    {bothSecondAmbersOn, bothSecondAmbersOff},
    {bothFirstAmbersOn,  bothFirstAmbersOff},
    {allLeftAmbersOn,    allLeftAmbersOff},
    {allRightAmbersOn,   allRightAmbersOff},
    {allAmbersOn,        allAmbersOff}
};

constexpr size_t NUM_STEPS = sizeof(testSequence) / sizeof(testSequence[0]);
constexpr unsigned long STEP_INTERVAL = 1000;

inline unsigned long lastStepTime = 0;
inline size_t currentStep = 0;
inline bool testSequenceRunning = false;

inline void resetTestSequence() {
    currentStep = 0;
    lastStepTime = millis();
    testSequenceRunning = true;
}

inline void stopTestSequence(HardwareSerial& serial) {
    if (testSequenceRunning) {
        // Force all lamps off when stopping
        serial.println(allLampsOff);
        // Also broadcast the all-off command over MQTT
        broadcastOutputCommand(allLampsOff);
        Serial.println("Test sequence stopped. All lamps off.");
    }
    testSequenceRunning = false;
    currentStep = 0;
}

inline void runTestSequence(HardwareSerial& serial) {
    if (!testSequenceRunning) return;

    unsigned long now = millis();

    if (currentStep < NUM_STEPS) {
        if (now - lastStepTime >= STEP_INTERVAL) {
            // Turn OFF previous lamp (skip for first step)
            if (currentStep > 0) {
                char offCmd = testSequence[currentStep - 1].offCommand;
                serial.println(offCmd);
                // publish the same off command over MQTT
                broadcastOutputCommand(offCmd);
                Serial.print("Lamp OFF: ");
                Serial.println(offCmd);
            }

            // Turn ON current lamp (skip ON for blank step)
            if (!(currentStep == 1)) {
                char onCmd = testSequence[currentStep].onCommand;
                serial.println(onCmd);
                // publish the same on command over MQTT
                broadcastOutputCommand(onCmd);
                Serial.print("Lamp ON: ");
                Serial.println(onCmd);
            }

            lastStepTime = now;
            currentStep++;
        }
    }
    else if (currentStep == NUM_STEPS) {
        // Final step: ensure last lamp is off
        if (now - lastStepTime >= STEP_INTERVAL) {
            char offCmd = testSequence[NUM_STEPS - 1].offCommand;
            serial.println(offCmd);
            // publish the same off command over MQTT
            broadcastOutputCommand(offCmd);
            Serial.print("Lamp OFF: ");
            Serial.println(offCmd);

            // Restart from beginning
            currentStep = 0;
            lastStepTime = now;
        }
    }
}