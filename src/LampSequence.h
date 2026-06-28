#pragma once
#include <Arduino.h>
#include "RunConfigVars.h"

#define MAX_COMMANDS_PER_STEP 4
#define MAX_SEQ_STEPS 32

struct SequenceStep {
    uint32_t timeMs;
    char commands[MAX_COMMANDS_PER_STEP];
    uint8_t numCommands;
    bool completed;

    SequenceStep() : timeMs(0), numCommands(0), completed(false) {}
};

struct LampSequence {
    SequenceStep steps[MAX_SEQ_STEPS];
    uint8_t numSteps;

    LampSequence() : numSteps(0) {}
};

extern LampSequence leftSequence;
extern LampSequence rightSequence;

extern int leftHoldTime;
extern int rightHoldTime;

void buildSequences();
void calcHoldTimes();
void buildSequence(const RunConfigSide& cfg, LampSequence& sequence, const char* name, bool isLeft);
void resetSequenceState(LampSequence& sequence);
bool runSequenceLane(Stream& treeSerial, uint32_t startMicros, uint32_t currentMicros, LampSequence& sequence, bool isLeft, bool& greenReached);
bool isSequenceComplete(const LampSequence& sequence);
void abortSequence(LampSequence& sequence);