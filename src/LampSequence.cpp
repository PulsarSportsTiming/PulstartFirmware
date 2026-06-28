#include "LampSequence.h"
#include "LampCommands.h"
#include "RunConfigVars.h"

extern void broadcastOutputCommand(char cmd);
// -------------------
// Sequences
LampSequence leftSequence;
LampSequence rightSequence;
LampSequence bothSequence;

int leftHoldTime = 0;
int rightHoldTime = 0;

// -------------------
// Debug utility: print a single sequence
void printSequence(const char* name, const LampSequence& sequence) {
    Serial.printf("Sequence: %s\n", name);
    Serial.printf("Number of steps: %u\n", sequence.numSteps);

    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        const SequenceStep& s = sequence.steps[step];
        Serial.printf("  Step %u:\n", step);
        Serial.printf("    Time Delay: %u ms\n", s.timeMs);
        Serial.printf("    Commands: ");
        for (uint8_t cmd = 0; cmd < s.numCommands; ++cmd) {
            Serial.printf("%c ", s.commands[cmd]);
        }
        Serial.println();
    }
    Serial.println();
}

// -------------------
// Helper: calculate total time for a sequence
uint32_t totalSequenceTime(const RunConfigSide& cfg) {
    switch (cfg.seqType) {
        case SeqType::Pro: return cfg.seqSpeed;
        case SeqType::Full:
        case SeqType::Delay:
        case SeqType::XOver: return cfg.seqSpeed * 3;
    }
    return 0; // fallback
}

// -------------------
// Build a sequence (generalized for left/right)
void buildSequence(const RunConfigSide& cfg, LampSequence& sequence, const char* name, bool isLeft) {
    sequence.numSteps = 0;

    // Clear all commands
    for (int s = 0; s < MAX_SEQ_STEPS; ++s) {
        sequence.steps[s].numCommands = 0;
        sequence.steps[s].completed = false;
    }

    switch (cfg.seqType) {
        case SeqType::Pro:
            sequence.numSteps = 2;

            sequence.steps[0].timeMs = 0 + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[0].commands[0] = isLeft ? allLeftAmbersOn : allRightAmbersOn;
            sequence.steps[0].numCommands = 1;

            sequence.steps[1].timeMs = cfg.seqSpeed + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[1].commands[0] = isLeft ? allLeftAmbersOff : allRightAmbersOff;
            sequence.steps[1].commands[1] = isLeft ? outLeftGreenOn : outRightGreenOn;
            sequence.steps[1].numCommands = 2;
            break;

        case SeqType::Full:
        case SeqType::Delay:
        case SeqType::XOver: // XOver same as Full/Delay for now
            sequence.numSteps = 4;

            sequence.steps[0].timeMs = runConfigSetup.delayTime + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[0].commands[0] = isLeft ? outLeftAmber1On : outRightAmber1On;
            sequence.steps[0].numCommands = 1;

            sequence.steps[1].timeMs = cfg.seqSpeed + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[1].commands[0] = isLeft ? outLeftAmber1Off : outRightAmber1Off;
            sequence.steps[1].commands[1] = isLeft ? outLeftAmber2On : outRightAmber2On;
            sequence.steps[1].numCommands = 2;

            sequence.steps[2].timeMs = (cfg.seqSpeed * 2) + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[2].commands[0] = isLeft ? outLeftAmber2Off : outRightAmber2Off;
            sequence.steps[2].commands[1] = isLeft ? outLeftAmber3On : outRightAmber3On;
            sequence.steps[2].numCommands = 2;

            sequence.steps[3].timeMs = (cfg.seqSpeed * 3) + (isLeft ? leftHoldTime : rightHoldTime);
            sequence.steps[3].commands[0] = isLeft ? outLeftAmber3Off : outRightAmber3Off;
            sequence.steps[3].commands[1] = isLeft ? outLeftGreenOn : outRightGreenOn;
            sequence.steps[3].numCommands = 2;
            break;
    }

    // Debug print
    printSequence(name, sequence);
}

// -------------------
// Build both sequences and calculate hold times
void buildSequences() {
    calcHoldTimes();
    buildSequence(runConfigLeft, leftSequence, "Left Sequence", true);
    buildSequence(runConfigRight, rightSequence, "Right Sequence", false);

    resetSequenceState(leftSequence);
    resetSequenceState(rightSequence);

    // Optional: prepare bothSequence if needed later
    // bothSequence = leftSequence; // placeholder
}

// -------------------
// Calculate hold times between lanes
void calcHoldTimes() {
    leftHoldTime = 0;
    rightHoldTime = 0;

    // Staggered start hold time calculations
    if ((runConfigSetup.mode == RunMode::Elim || runConfigSetup.mode == RunMode::QEC || runConfigSetup.staggered)
        && runConfigRight.indexMs != runConfigLeft.indexMs) {
        if (runConfigRight.indexMs > runConfigLeft.indexMs) {
            leftHoldTime = runConfigRight.indexMs - runConfigLeft.indexMs;
        } else {
            rightHoldTime = runConfigLeft.indexMs - runConfigRight.indexMs;
        }
    }
    // If sequence types differ, calculate hold based on total sequence duration
    else if (runConfigLeft.seqType != runConfigRight.seqType || runConfigLeft.seqSpeed != runConfigRight.seqSpeed) {
        uint32_t leftSeqTotal = totalSequenceTime(runConfigLeft);
        uint32_t rightSeqTotal = totalSequenceTime(runConfigRight);

        if (leftSeqTotal > rightSeqTotal) {
            rightHoldTime = leftSeqTotal - rightSeqTotal;
        } else if (rightSeqTotal > leftSeqTotal) {
            leftHoldTime = rightSeqTotal - leftSeqTotal;
        }
    }
}

void resetSequenceState(LampSequence& sequence) {
    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        sequence.steps[step].completed = false;
    }
}

bool isSequenceComplete(const LampSequence& sequence) {
    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        if (!sequence.steps[step].completed) {
            return false;
        }
    }
    return true;
}

void abortSequence(LampSequence& sequence) {
    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        sequence.steps[step].completed = true;
    }
}

bool runSequenceLane(Stream& treeSerial, uint32_t startMicros, uint32_t currentMicros, LampSequence& sequence, bool isLeft, bool& greenReached) {
    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        SequenceStep& s = sequence.steps[step];
        if (!s.completed && (currentMicros - startMicros) >= (s.timeMs * 1000UL)) {
            for (uint8_t cmd = 0; cmd < s.numCommands; ++cmd) {
                const char command = s.commands[cmd];
                treeSerial.println(command);
                broadcastOutputCommand(command);
                if ((isLeft && command == outLeftGreenOn) || (!isLeft && command == outRightGreenOn)) {
                    greenReached = true;
                }
            }
            s.completed = true;
        }
    }

    return isSequenceComplete(sequence);
}