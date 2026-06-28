#pragma once

#include "PulstartIo.h"
#include <Arduino.h>

extern volatile bool leftInputTriggered;
extern volatile bool rightInputTriggered;

struct LaneInputState {
	bool preStage;
	bool stage;
	bool guardA;
	bool guardB;
	uint32_t updatedMicros;
};

constexpr uint8_t leftPreStagePin = inA1;
constexpr uint8_t leftStageLockPin = inA2;
constexpr uint8_t leftStagePin = inA3;
constexpr uint8_t leftGuardAPin = inA4;
constexpr uint8_t leftGuardBPin = inA5;

constexpr uint8_t rightPreStagePin = inA6;
constexpr uint8_t rightStageLockPin = inB1;
constexpr uint8_t rightStagePin = inB3;
constexpr uint8_t rightGuardAPin = inB4;
constexpr uint8_t rightGuardBPin = inB5;

constexpr uint8_t runStartPin = logicOut1;

constexpr uint8_t testSequenceTriggerPin = 45;

void setupInputs();

void IRAM_ATTR handleLeftInputs();
void IRAM_ATTR handleRightInputs();

bool isInputLow(uint8_t pin);
bool isInputHigh(uint8_t pin);

bool consumeLeftInputChange();
bool consumeRightInputChange();
void getLaneInputStates(LaneInputState& left, LaneInputState& right);