#include "Inputs.h"
#include "soc/gpio_struct.h"

volatile bool leftInputTriggered = false;
volatile bool rightInputTriggered = false;

static volatile LaneInputState leftInputState = { false, false, false, false, 0 };
static volatile LaneInputState rightInputState = { false, false, false, false, 0 };

volatile unsigned long lastLeftInterruptTime = 0;
volatile unsigned long lastRightInterruptTime = 0;

static inline bool IRAM_ATTR readPinLevelFast(uint8_t pin) {
    if (pin < 32) {
        return ((GPIO.in >> pin) & 0x1U) != 0;
    }
    return ((GPIO.in1.val >> (pin - 32)) & 0x1U) != 0;
}

static inline void IRAM_ATTR captureLeftInputState(uint32_t nowMicros) {
    leftInputState.preStage = !readPinLevelFast(leftPreStagePin);
    leftInputState.stage = !readPinLevelFast(leftStagePin);
    leftInputState.guardA = !readPinLevelFast(leftGuardAPin);
    leftInputState.guardB = !readPinLevelFast(leftGuardBPin);
    leftInputState.updatedMicros = nowMicros;
}

static inline void IRAM_ATTR captureRightInputState(uint32_t nowMicros) {
    rightInputState.preStage = !readPinLevelFast(rightPreStagePin);
    rightInputState.stage = !readPinLevelFast(rightStagePin);
    rightInputState.guardA = !readPinLevelFast(rightGuardAPin);
    rightInputState.guardB = !readPinLevelFast(rightGuardBPin);
    rightInputState.updatedMicros = nowMicros;
}

void setupInputs() {
    pinMode(leftPreStagePin, INPUT_PULLUP);
    pinMode(leftStageLockPin, INPUT_PULLUP);
    pinMode(leftStagePin, INPUT_PULLUP);
    pinMode(leftGuardAPin, INPUT_PULLUP);
    pinMode(leftGuardBPin, INPUT_PULLUP);

    pinMode(rightPreStagePin, INPUT_PULLUP);
    pinMode(rightStageLockPin, INPUT_PULLUP);
    pinMode(rightStagePin, INPUT_PULLUP);
    pinMode(rightGuardAPin, INPUT_PULLUP);
    pinMode(rightGuardBPin, INPUT_PULLUP);

    pinMode(rsPresent, INPUT_PULLUP);
    pinMode(rsAuto, INPUT_PULLUP);
    pinMode(rsStart, INPUT_PULLUP);

    pinMode(testSequenceTriggerPin, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(leftPreStagePin), handleLeftInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(leftStageLockPin), handleLeftInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(leftStagePin), handleLeftInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(leftGuardAPin), handleLeftInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(leftGuardBPin), handleLeftInputs, CHANGE);

    attachInterrupt(digitalPinToInterrupt(rightPreStagePin), handleRightInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(rightStageLockPin), handleRightInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(rightStagePin), handleRightInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(rightGuardAPin), handleRightInputs, CHANGE);
    attachInterrupt(digitalPinToInterrupt(rightGuardBPin), handleRightInputs, CHANGE);

        uint32_t now = micros();
        noInterrupts();
        captureLeftInputState(now);
        captureRightInputState(now);
        leftInputTriggered = false;
        rightInputTriggered = false;
        interrupts();
}

void IRAM_ATTR handleLeftInputs() {
    unsigned long currentTime = micros();
    lastLeftInterruptTime = currentTime;
    captureLeftInputState(currentTime);
    leftInputTriggered = true;
}

void IRAM_ATTR handleRightInputs() {
    unsigned long currentTime = micros();
    lastRightInterruptTime = currentTime;
    captureRightInputState(currentTime);
    rightInputTriggered = true;
}

bool isInputLow(uint8_t pin) {
    return digitalRead(pin) == LOW;
}

bool isInputHigh(uint8_t pin) {
    return digitalRead(pin) == HIGH;
}

bool consumeLeftInputChange() {
    bool changed;
    noInterrupts();
    changed = leftInputTriggered;
    leftInputTriggered = false;
    interrupts();
    return changed;
}

bool consumeRightInputChange() {
    bool changed;
    noInterrupts();
    changed = rightInputTriggered;
    rightInputTriggered = false;
    interrupts();
    return changed;
}

void getLaneInputStates(LaneInputState& left, LaneInputState& right) {
    noInterrupts();
    left = {
        leftInputState.preStage,
        leftInputState.stage,
        leftInputState.guardA,
        leftInputState.guardB,
        leftInputState.updatedMicros
    };
    right = {
        rightInputState.preStage,
        rightInputState.stage,
        rightInputState.guardA,
        rightInputState.guardB,
        rightInputState.updatedMicros
    };
    interrupts();
}