#pragma once

#include <PubSubClient.h>
#include <Ethernet.h>

void setupMqtt(const char* server, int port, byte mac[6]);
void connectToMqtt();
void mqttLoop();

extern const char* topicRunConfig;
extern const char* topicRunConfigLeft;
extern const char* topicRunConfigRight;
extern const char* topicRunConfigReset;
extern const char* topicTreeOutputs;
extern const char* topicPulstartTest;
extern const char* topicRunEvents;

// MQTT helpers
void broadcastOutputCommand(char cmd);
void broadcastRsEdge(const char* topic, bool isHigh);
void broadcastRunEvent(const char* eventName, uint32_t runMicros, const char* info = nullptr);
void broadcastLaneStartEvent(bool isLeftLane, const char* payload);
void handleMqttMessage(const char* topic, const byte* payload, unsigned int length);
void mqttCallback(char* topic, byte* payload, unsigned int length);

// Export MQTT client pointers if needed elsewhere
extern PubSubClient mqttClient;
extern EthernetClient ethClient;