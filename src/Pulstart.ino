#include "LampCommands.h"
#include "Inputs.h"
#include "LampController.h"
#include "LampSequence.h"
#include "TestSequence.h"
#include "MqttHandler.h"
#include "RunConfigVars.h"
#include "LampCommands.h"

#include <SPI.h>
#include <Ethernet.h>
#include <ArduinoJson.h>
#include <esp_timer.h>

constexpr uint8_t TXD = 17;
constexpr uint8_t RXD = 16;

HardwareSerial treeSerial(1);

#define W5500_CS     14
#define W5500_RST     9
#define W5500_MISO   12
#define W5500_MOSI   11
#define W5500_SCK    13

IPAddress STATIC_IP(192, 168, 20, 50);
IPAddress STATIC_DNS(0, 0, 0, 0);
IPAddress STATIC_GATEWAY(0, 0, 0, 0);
IPAddress STATIC_SUBNET(255, 255, 255, 0);
byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };

bool lastTriggerState = HIGH;
const int outReadyPin = 5;

bool leftStageActive = false;
bool rightStageActive = false;

bool systemEngaged = false;
bool runArmed = false;
bool readyLampOn = false;
bool sequenceActive = false;
uint32_t sequenceStartMicros = 0;

bool leftSequenceStarted = false;
bool rightSequenceStarted = false;
bool leftSequenceCompleted = true;
bool rightSequenceCompleted = true;
bool leftGreenReached = false;
bool rightGreenReached = false;
bool leftFaultedBeforeGreen = false;
bool rightFaultedBeforeGreen = false;
bool leftEmptyLaneFoulActive = false;
bool rightEmptyLaneFoulActive = false;
bool leftSequenceStartedSinceReady = false;
bool rightSequenceStartedSinceReady = false;
bool leftLaneStartEventSent = false;
bool rightLaneStartEventSent = false;
bool postRunActive = false;
uint32_t postRunStartMillis = 0;
bool runStartPulseActive = false;
uint32_t runStartPulseStartMillis = 0;

bool lastLeftStageActive = false;
bool lastRightStageActive = false;
bool lastRunStartInputState = LOW;

volatile bool sequenceTickDue = false;
esp_timer_handle_t sequenceTickTimer = nullptr;

constexpr uint32_t postRunDelayMs = 5000;
constexpr uint32_t runStartPulseDurationMs = 1000;

static void resetRunState();

static void IRAM_ATTR onSequenceTick(void* arg) {
    (void)arg;
    sequenceTickDue = true;
}

static inline void sendTreeCommand(char cmd) {
    treeSerial.println(cmd);
    broadcastOutputCommand(cmd);
}

static void setReadyLamp(bool on) {
    if (readyLampOn == on) {
        return;
    }

    readyLampOn = on;
    sendTreeCommand(on ? outReadyOn : outReadyOff);
}

void applyEngageState(bool engaged, const char* reason) {
    systemEngaged = engaged;
    runArmed = engaged;
    setReadyLamp(engaged);

    if (engaged) {
        leftSequenceStartedSinceReady = false;
        rightSequenceStartedSinceReady = false;
        leftLaneStartEventSent = false;
        rightLaneStartEventSent = false;
    }

    if (reason != nullptr) {
        broadcastRunEvent(engaged ? "engaged" : "disengaged", micros(), reason);
    }
}

static void refreshStageIndicatorsFromInputs() {
    LaneInputState leftState = {};
    LaneInputState rightState = {};
    getLaneInputStates(leftState, rightState);

    bool leftStageNow = leftState.stage && (!leftState.guardA || !leftState.guardB);
    bool rightStageNow = rightState.stage && (!rightState.guardA || !rightState.guardB);
    updateLamps(treeSerial, leftState.preStage, leftStageNow, rightState.preStage, rightStageNow);
}

static bool nextLaneStepDelayUs(const LampSequence& sequence, uint32_t startMicros, uint32_t currentMicros, uint32_t& delayUs) {
    bool found = false;
    uint32_t bestDelayUs = 0;
    const uint32_t elapsedUs = currentMicros - startMicros;

    for (uint8_t step = 0; step < sequence.numSteps; ++step) {
        const SequenceStep& s = sequence.steps[step];
        if (s.completed) {
            continue;
        }

        const uint32_t dueUs = s.timeMs * 1000UL;
        const uint32_t candidateDelayUs = (elapsedUs >= dueUs) ? 0 : (dueUs - elapsedUs);
        if (!found || candidateDelayUs < bestDelayUs) {
            found = true;
            bestDelayUs = candidateDelayUs;
        }
    }

    if (found) {
        delayUs = bestDelayUs;
    }
    return found;
}

static void stopSequenceTickTimer() {
    if (sequenceTickTimer == nullptr) {
        return;
    }
    esp_timer_stop(sequenceTickTimer);
}

static void scheduleNextSequenceTick() {
    if (!sequenceActive || sequenceTickTimer == nullptr) {
        return;
    }

    uint32_t bestDelayUs = 0;
    bool hasPendingStep = false;
    const uint32_t nowMicros = micros();

    if (leftSequenceStarted && !leftSequenceCompleted) {
        uint32_t leftDelayUs = 0;
        if (nextLaneStepDelayUs(leftSequence, sequenceStartMicros, nowMicros, leftDelayUs)) {
            bestDelayUs = leftDelayUs;
            hasPendingStep = true;
        }
    }

    if (rightSequenceStarted && !rightSequenceCompleted) {
        uint32_t rightDelayUs = 0;
        if (nextLaneStepDelayUs(rightSequence, sequenceStartMicros, nowMicros, rightDelayUs)) {
            if (!hasPendingStep || rightDelayUs < bestDelayUs) {
                bestDelayUs = rightDelayUs;
            }
            hasPendingStep = true;
        }
    }

    if (!hasPendingStep) {
        stopSequenceTickTimer();
        return;
    }

    if (bestDelayUs < 50) {
        bestDelayUs = 50;
    }

    stopSequenceTickTimer();
    esp_timer_start_once(sequenceTickTimer, bestDelayUs);
}

static void transitionToPostRun() {
    sequenceActive = false;
    postRunActive = true;
    postRunStartMillis = millis();
    stopSequenceTickTimer();
    char info[64];
    snprintf(info, sizeof(info), "Lf=%d,Rf=%d", leftFaultedBeforeGreen, rightFaultedBeforeGreen);
    broadcastRunEvent("run_complete", micros(), info);
    Serial.printf("Run complete micros=%lu\n", micros());
}

void cancelActiveRun(const char* reason) {
    if (!sequenceActive && !postRunActive) {
        return;
    }

    stopSequenceTickTimer();
    sequenceTickDue = false;
    abortSequence(leftSequence);
    abortSequence(rightSequence);
    sendTreeCommand(allLampsOff);
    invalidateLampStateCache();
    refreshStageIndicatorsFromInputs();
    setReadyLamp(false);
    digitalWrite(runStartPin, LOW);
    runStartPulseActive = false;
    resetRunState();

    if (reason != nullptr) {
        broadcastRunEvent("run_cancel", micros(), reason);
        Serial.printf("Run cancelled: %s\n", reason);
    }
}

static void initSequenceTickTimer() {
    if (sequenceTickTimer != nullptr) {
        return;
    }

    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = &onSequenceTick;
    timerArgs.arg = nullptr;
    timerArgs.name = "seq_tick";

    esp_timer_create(&timerArgs, &sequenceTickTimer);
}

static void resetRunState() {
    sequenceActive = false;
    postRunActive = false;
    leftSequenceStarted = false;
    rightSequenceStarted = false;
    leftSequenceCompleted = true;
    rightSequenceCompleted = true;
    leftGreenReached = false;
    rightGreenReached = false;
    leftFaultedBeforeGreen = false;
    rightFaultedBeforeGreen = false;
    leftEmptyLaneFoulActive = false;
    rightEmptyLaneFoulActive = false;
}

bool lastRsStartState = LOW;
bool lastRsAutoState = LOW;
bool lastRsPresentState = LOW;

void setup() {
    pinMode(4, OUTPUT); digitalWrite(4, HIGH);
    pinMode(0, OUTPUT); digitalWrite(0, HIGH);
    delay(500);
    Serial.begin(115200);
    Serial.println("Serial active...");
    // Avoid blocking forever when running headless (no USB host attached).
    unsigned long serialWaitStart = millis();
    while (!Serial && (millis() - serialWaitStart < 2000)) { delay(2); }
    treeSerial.begin(19200, SERIAL_8N1, RXD, TXD); delay(200);

    setupInputs();
    treeSerial.println(allLampsOff);
    pinMode(outReadyPin, OUTPUT); digitalWrite(outReadyPin, LOW);
    pinMode(runStartPin, OUTPUT); digitalWrite(runStartPin, LOW);
    pinMode(heartbeat, OUTPUT); digitalWrite(heartbeat, LOW);
    initSequenceTickTimer();

    // Seed RS state trackers so MQTT only emits on real edges after boot.
    lastRsStartState = digitalRead(rsStart);
    lastRunStartInputState = lastRsStartState;
    lastRsAutoState = digitalRead(rsAuto);
    lastRsPresentState = digitalRead(rsPresent);

    Serial.println("Initializing SPI and W5500...");
    SPI.begin(W5500_SCK, W5500_MISO, W5500_MOSI, W5500_CS);
    if (W5500_RST >= 0) {
        pinMode(W5500_RST, OUTPUT);
        digitalWrite(W5500_RST, LOW); delay(50);
        digitalWrite(W5500_RST, HIGH); delay(200);
    }
    Ethernet.init(W5500_CS);
    Ethernet.begin(mac, STATIC_IP, STATIC_DNS, STATIC_GATEWAY, STATIC_SUBNET); delay(200);

    Serial.print("Hardware status: ");
    auto hw = Ethernet.hardwareStatus();
    if (hw == EthernetNoHardware) Serial.println("No hardware");
    else if (hw == EthernetW5100) Serial.println("W5100");
    else if (hw == EthernetW5200) Serial.println("W5200");
    else if (hw == EthernetW5500) Serial.println("W5500");
    else Serial.println("Unknown");

    Serial.print("Link status: ");
    auto ls = Ethernet.linkStatus();
    if (ls == LinkON) Serial.println("ON");
    else if (ls == LinkOFF) Serial.println("OFF");
    else Serial.println("UNKNOWN");

    Serial.print("MAC (provided): ");
    for (int i=0;i<6;i++) { if (i) Serial.print(':'); Serial.print(mac[i], HEX); }
    Serial.println();

    Serial.print("IP: "); Serial.println(Ethernet.localIP());

    setupMqtt("192.168.20.100", 1883, mac);
    mqttClient.setCallback(mqttCallback);
}

void loop() {
    bool testTriggerState = digitalRead(testSequenceTriggerPin);
    bool remoteStartGoState = digitalRead(rsStart);
    bool runStartRisingEdge = (remoteStartGoState == HIGH && lastRunStartInputState == LOW);
    lastRunStartInputState = remoteStartGoState;

    bool rsAutoState = digitalRead(rsAuto);
    bool rsPresentState = digitalRead(rsPresent);
    if (remoteStartGoState != lastRsStartState) {
        broadcastRsEdge("treeserver/rs/Start", remoteStartGoState == HIGH);
        lastRsStartState = remoteStartGoState;
    }
    if (rsAutoState != lastRsAutoState) {
        broadcastRsEdge("treeserver/rs/Auto", rsAutoState == HIGH);
        lastRsAutoState = rsAutoState;
    }
    if (rsPresentState != lastRsPresentState) {
        broadcastRsEdge("treeserver/rs/Present", rsPresentState == HIGH);
        lastRsPresentState = rsPresentState;
    }

    if (testTriggerState == HIGH && lastTriggerState == LOW) {
        cancelActiveRun("test input start");
        applyEngageState(false, "test input start");
        resetTestSequence();
    } else if (testTriggerState == LOW && lastTriggerState == HIGH) {
        stopTestSequence(treeSerial);
        invalidateLampStateCache();
    }
    lastTriggerState = testTriggerState;

    if (testSequenceRunning) runTestSequence(treeSerial);
    else if (!testSequenceRunning) {
        consumeLeftInputChange();
        consumeRightInputChange();

        LaneInputState leftState = {};
        LaneInputState rightState = {};
        getLaneInputStates(leftState, rightState);

        // Stage: ON only if stage beam blocked AND not both guards blocked
        leftStageActive = leftState.stage && (!leftState.guardA || !leftState.guardB);
        rightStageActive = rightState.stage && (!rightState.guardA || !rightState.guardB);

        if (lastLeftStageActive && !leftStageActive && leftSequenceStartedSinceReady && !leftLaneStartEventSent) {
            if (!leftState.stage) {
                broadcastLaneStartEvent(true, "Stage");
                leftLaneStartEventSent = true;
            } else if (leftState.guardA && leftState.guardB) {
                broadcastLaneStartEvent(true, "Guard");
                leftLaneStartEventSent = true;
            }
        }
        if (lastRightStageActive && !rightStageActive && rightSequenceStartedSinceReady && !rightLaneStartEventSent) {
            if (!rightState.stage) {
                broadcastLaneStartEvent(false, "Stage");
                rightLaneStartEventSent = true;
            } else if (rightState.guardA && rightState.guardB) {
                broadcastLaneStartEvent(false, "Guard");
                rightLaneStartEventSent = true;
            }
        }

        if (sequenceActive) {
            if (leftSequenceStarted && !leftSequenceCompleted && !leftGreenReached && lastLeftStageActive && !leftStageActive) {
                leftFaultedBeforeGreen = true;
                leftSequenceCompleted = true;
                abortSequence(leftSequence);
                sendTreeCommand(outLeftRedOn);
                broadcastRunEvent("lane_fault", micros(), "left_before_green");
            }
            if (rightSequenceStarted && !rightSequenceCompleted && !rightGreenReached && lastRightStageActive && !rightStageActive) {
                rightFaultedBeforeGreen = true;
                rightSequenceCompleted = true;
                abortSequence(rightSequence);
                sendTreeCommand(outRightRedOn);
                broadcastRunEvent("lane_fault", micros(), "right_before_green");
            }
        }

        lastLeftStageActive = leftStageActive;
        lastRightStageActive = rightStageActive;
        
        updateLamps(treeSerial, leftState.preStage, leftStageActive, rightState.preStage, rightStageActive);
    }

    if (systemEngaged && runArmed && readyLampOn && (leftStageActive || rightStageActive) && !sequenceActive && runStartRisingEdge)
    {
        LaneInputState startLeftState = {};
        LaneInputState startRightState = {};
        getLaneInputStates(startLeftState, startRightState);

        applyEngageState(false, "one_shot_consumed");
        // Keep ready lit during the active run and post-run hold window.
        setReadyLamp(true);
        sequenceActive = true;
        postRunActive = false;
        sequenceStartMicros = micros();
        const bool leftDeepStageBypass = runConfigSetup.deepStageFoul && leftStageActive && !startLeftState.preStage;
        const bool rightDeepStageBypass = runConfigSetup.deepStageFoul && rightStageActive && !startRightState.preStage;

        leftSequenceStarted = leftStageActive && !leftDeepStageBypass;
        rightSequenceStarted = rightStageActive && !rightDeepStageBypass;
        leftSequenceCompleted = !leftSequenceStarted;
        rightSequenceCompleted = !rightSequenceStarted;
        leftGreenReached = false;
        rightGreenReached = false;
        leftFaultedBeforeGreen = false;
        rightFaultedBeforeGreen = false;
        leftEmptyLaneFoulActive = false;
        rightEmptyLaneFoulActive = false;
        if (leftSequenceStarted) {
            leftSequenceStartedSinceReady = true;
        }
        if (rightSequenceStarted) {
            rightSequenceStartedSinceReady = true;
        }

        const bool leftEmptyLaneFoul = runConfigSetup.foulInEmpty && !leftStageActive && rightSequenceStarted;
        const bool rightEmptyLaneFoul = runConfigSetup.foulInEmpty && !rightStageActive && leftSequenceStarted;

        if (leftDeepStageBypass) {
            leftFaultedBeforeGreen = true;
            sendTreeCommand(outLeftRedOn);
            broadcastRunEvent("lane_fault", sequenceStartMicros, "left_deep_stage_no_prestage");
            Serial.println("Left deep-stage foul at start - bypassing sequence to red");
        }
        if (rightDeepStageBypass) {
            rightFaultedBeforeGreen = true;
            sendTreeCommand(outRightRedOn);
            broadcastRunEvent("lane_fault", sequenceStartMicros, "right_deep_stage_no_prestage");
            Serial.println("Right deep-stage foul at start - bypassing sequence to red");
        }

        if (leftEmptyLaneFoul) {
            leftEmptyLaneFoulActive = true;
            sendTreeCommand(outLeftRedOn);
            broadcastRunEvent("lane_fault", sequenceStartMicros, "left_empty_lane_foul");
            Serial.println("Left foul-in-empty at start - holding red");
        }
        if (rightEmptyLaneFoul) {
            rightEmptyLaneFoulActive = true;
            sendTreeCommand(outRightRedOn);
            broadcastRunEvent("lane_fault", sequenceStartMicros, "right_empty_lane_foul");
            Serial.println("Right foul-in-empty at start - holding red");
        }

        if (leftSequenceStarted) {
            resetSequenceState(leftSequence);
        }
        if (rightSequenceStarted) {
            resetSequenceState(rightSequence);
        }

        digitalWrite(runStartPin, HIGH);
        runStartPulseActive = true;
        runStartPulseStartMillis = millis();
        sequenceTickDue = true;
        scheduleNextSequenceTick();
        char info[64];
        snprintf(info, sizeof(info), "L=%d,R=%d", leftSequenceStarted, rightSequenceStarted);
        broadcastRunEvent("run_start", sequenceStartMicros, info);
        Serial.printf("Run start micros=%lu left=%d right=%d\n", sequenceStartMicros, leftSequenceStarted, rightSequenceStarted);

        if (!leftSequenceStarted && !rightSequenceStarted) {
            transitionToPostRun();
        }
    }

    if (runStartPulseActive && (millis() - runStartPulseStartMillis >= runStartPulseDurationMs)) {
        digitalWrite(runStartPin, LOW);
        runStartPulseActive = false;
    }

    if (sequenceActive && sequenceTickDue) {
        noInterrupts();
        sequenceTickDue = false;
        interrupts();

        const uint32_t nowMicros = micros();

        if (leftSequenceStarted && !leftSequenceCompleted) {
            leftSequenceCompleted = runSequenceLane(treeSerial, sequenceStartMicros, nowMicros, leftSequence, true, leftGreenReached);
        }
        if (rightSequenceStarted && !rightSequenceCompleted) {
            rightSequenceCompleted = runSequenceLane(treeSerial, sequenceStartMicros, nowMicros, rightSequence, false, rightGreenReached);
        }

        if (leftSequenceCompleted && rightSequenceCompleted) {
            transitionToPostRun();
        } else {
            scheduleNextSequenceTick();
        }
    }

    if (sequenceActive && leftSequenceCompleted && rightSequenceCompleted) {
        transitionToPostRun();
    }

    if (postRunActive && (millis() - postRunStartMillis >= postRunDelayMs)) {
        postRunActive = false;
        sendTreeCommand(allLampsOff);
        setReadyLamp(false);
        invalidateLampStateCache();

        refreshStageIndicatorsFromInputs();
        broadcastRunEvent("post_run_cleanup", micros(), nullptr);

        resetRunState();
    }

    mqttLoop();

    // Debugging ethernet if offline
    if (Ethernet.linkStatus() != LinkON || Ethernet.localIP() == IPAddress(0,0,0,0)) {
        static unsigned long lastPrint = 0;
        if (millis() - lastPrint > 2000) {
            lastPrint = millis();
            Serial.print("Ethernet link: ");
            if (Ethernet.linkStatus() == LinkON) Serial.print("ON");
            else if (Ethernet.linkStatus() == LinkOFF) Serial.print("OFF");
            else Serial.print("UNKNOWN");
            Serial.print("  IP: ");
            Serial.println(Ethernet.localIP());
        }
    }
    // Heartbeat LED: non-blocking 1 Hz toggle
    static unsigned long lastHeartbeat = 0;
    static bool heartbeatState = false;
    if (millis() - lastHeartbeat >= 500) {
        lastHeartbeat = millis();
        heartbeatState = !heartbeatState;
        digitalWrite(heartbeat, heartbeatState);
    }

    delay(0);
}