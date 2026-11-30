#include "MqttHandler.h"
#include "LampCommands.h"
#include "LampController.h"
#include "RunConfigVars.h"
#include "LampSequence.h"
#include "TestSequence.h"

#include <ArduinoJson.h>
#include <HardwareSerial.h>

EthernetClient ethClient;
PubSubClient mqttClient(ethClient);

const char* topicRunConfig      = "runconfig/setup";
const char* topicRunConfigLeft  = "runconfig/left";
const char* topicRunConfigRight = "runconfig/right";
const char* topicRunConfigReset = "runconfig/reset";
const char* topicTreeOutputs    = "treeserver/outputs";
const char* topicPulstartTest   = "pulstart/test";
const char* topicRunEvents      = "treeserver/run/events";
const char* topicLaneStartLeft  = "lanestart/left";
const char* topicLaneStartRight = "lanestart/right";

static byte _mac[6];

extern HardwareSerial treeSerial;
extern bool systemEngaged;
extern void cancelActiveRun(const char* reason);
extern void applyEngageState(bool engaged, const char* reason);

RunConfigSetup runConfigSetup = {};
RunConfigSide runConfigLeft = {};
RunConfigSide runConfigRight = {};

// -------------------
// Helper: safely deserialize int -> enum
template<typename E>
E jsonEnum(const JsonDocument& doc, const char* key, int maxVal) {
    int val = doc[key] | 0;
    if (val < 0 || val > maxVal) val = 0; // fallback if invalid
    return static_cast<E>(val);
}

// Helper: convert seconds string to milliseconds
inline uint32_t convertIndex(const char* idxStr) {
    if (!idxStr || !idxStr[0]) return 0;
    float seconds = atof(idxStr);
    return static_cast<uint32_t>(seconds * 1000.0f);
}

// -------------------
// Update functions
void updateRunConfigSetup(RunConfigSetup& cfg, const JsonDocument& doc) {
    cfg.mode      = jsonEnum<RunMode>(doc, "mode", 3);
    cfg.staggered = doc["staggered"] | false;
    cfg.startMode = jsonEnum<StartMode>(doc, "startMode", 3);
    cfg.stageFreeze = doc["stageFreeze"] | false;
    cfg.deepStageFoul = doc["deepStageFoul"] | false;
    cfg.worstFoul = doc["worstFoul"] | false;
    cfg.foulInEmpty = doc["foulInEmpty"] | false;
    cfg.stageSettle = doc["stageSettle"] | 0;
    cfg.autoStartStageToStart = doc["autoStartStageToStart"] | 0;
    cfg.autoStartVariance  = doc["autoStartVariance"] | 0;
    cfg.autoStartTimeout   = doc["autoStartTimeout"] | 0;
    cfg.delayTime          = doc["delayTime"] | 0;
}

void updateRunConfigSide(RunConfigSide& side, const JsonDocument& doc) {
    side.seqType  = jsonEnum<SeqType>(doc, "seqType", 3);
    side.seqSpeed = doc["seqSpeed"] | 0;
    const char* idx = doc["index"] | "";
    side.indexMs = convertIndex(idx);
}

// -------------------
void setupMqtt(const char* server, int port, byte mac[6]) {
    memcpy(_mac, mac, 6);
    mqttClient.setServer(server, port);
    mqttClient.setBufferSize(1024);
}

void connectToMqtt() {
    if (Ethernet.linkStatus() != LinkON || Ethernet.localIP() == IPAddress(0,0,0,0))
        return;

    while (!mqttClient.connected()) {
        String clientId = "ESP32Client-";
        clientId += String(_mac[3], HEX);
        clientId += String(_mac[4], HEX);
        clientId += String(_mac[5], HEX);

        if (mqttClient.connect(clientId.c_str())) {
            mqttClient.subscribe("runconfig/#");
            mqttClient.subscribe(topicRunConfigReset);
            mqttClient.subscribe(topicPulstartTest);
        } else {
            delay(2000);
        }
    }
}

void mqttLoop() {
    if (Ethernet.linkStatus() == LinkON && Ethernet.localIP() != IPAddress(0,0,0,0)) {
        if (!mqttClient.connected())
            connectToMqtt();
        mqttClient.loop();
    }
}

void broadcastOutputCommand(char cmd) {
    char payload[2] = { cmd, '\0' };
    if (Ethernet.linkStatus() == LinkON && mqttClient.connected()) {
        mqttClient.publish(topicTreeOutputs, payload);
    }
}

void broadcastRsEdge(const char* topic, bool isHigh) {
    const char* payload = isHigh ? "1" : "0";
    if (Ethernet.linkStatus() == LinkON && mqttClient.connected()) {
        mqttClient.publish(topic, payload);
    }
}

void broadcastRunEvent(const char* eventName, uint32_t runMicros, const char* info) {
    if (Ethernet.linkStatus() != LinkON || !mqttClient.connected() || eventName == nullptr) {
        return;
    }

    const char* safeInfo = (info != nullptr) ? info : "";
    char payload[192];
    snprintf(payload, sizeof(payload),
             "{\"event\":\"%s\",\"runMicros\":%lu,\"info\":\"%s\"}",
             eventName,
             static_cast<unsigned long>(runMicros),
             safeInfo);
    mqttClient.publish(topicRunEvents, payload);
}

void broadcastLaneStartEvent(bool isLeftLane, const char* payload) {
    if (Ethernet.linkStatus() != LinkON || !mqttClient.connected() || payload == nullptr) {
        return;
    }

    mqttClient.publish(isLeftLane ? topicLaneStartLeft : topicLaneStartRight, payload);
}

// -------------------
void handleMqttMessage(const char* topic, const byte* payload, unsigned int length) {
    StaticJsonDocument<1024> doc;
    char msg[1024];

    if (length >= sizeof(msg)) length = sizeof(msg) - 1;
    memcpy(msg, payload, length);
    msg[length] = '\0';

    // Corrected for your ArduinoJson version
    DeserializationError error = deserializeJson(doc, msg);
    if (error) {
        Serial.print("JSON parse failed: ");
        Serial.println(error.c_str());
        return;
    }

    String t(topic);

    if (t == String(topicRunConfig)) {
        updateRunConfigSetup(runConfigSetup, doc);
        buildSequences(); // runConfig is sent last, don't build sequences until all MQTT messages have been received
        applyEngageState(true, "mqtt engage");
    } 
    else if (t == String(topicRunConfigLeft)) {
        updateRunConfigSide(runConfigLeft, doc);
    } 
    else if (t == String(topicRunConfigRight)) {
        updateRunConfigSide(runConfigRight, doc);
    }
}

// -------------------
void mqttCallback(char* topic, byte* payload, unsigned int length) {
    Serial.print("Message arrived ["); Serial.print(topic); Serial.print("]: ");
    for (unsigned int i = 0; i < length; i++) Serial.print((char)payload[i]);
    Serial.println();

    String t(topic);
    String message;
    for (unsigned int i = 0; i < length; i++) message += (char)payload[i];

    if (t == String(topicRunConfig) || t == String(topicRunConfigLeft) || t == String(topicRunConfigRight)) {
        handleMqttMessage(topic, payload, length);
    } 
    else if (t == String(topicRunConfigReset)) {
        String trimmed = message; trimmed.trim();
        if (trimmed == "0") {
            cancelActiveRun("mqtt reset");
            Serial.println("runconfig/reset = 0 received - ready lamp OFF");
            applyEngageState(false, "mqtt reset");
        } else {
            Serial.print("runconfig/reset received with payload: "); Serial.println(trimmed);
        }
    }
    else if (t == String(topicPulstartTest)) {
        String trimmed = message; trimmed.trim();
        if (trimmed == "1") {
            cancelActiveRun("mqtt test start");
            resetTestSequence();
            Serial.println("pulstart/test = 1 received - test sequence started");
        } else if (trimmed == "0") {
            stopTestSequence(treeSerial);
            invalidateLampStateCache();
            Serial.println("pulstart/test = 0 received - test sequence stopped");
        } else {
            Serial.print("pulstart/test received unsupported payload: "); Serial.println(trimmed);
        }
    }
}
