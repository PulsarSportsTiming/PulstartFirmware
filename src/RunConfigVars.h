#pragma once
#include <Arduino.h>

enum class RunMode : uint8_t {
    Practice = 0,
    Qual = 1,
    Elim = 2,
    QEC = 3
};

enum class SeqType : uint8_t {
    Pro = 0,
    Full = 1,
    Delay = 2,
    XOver = 3
};

enum class StartMode : uint8_t {
    RemoteLock = 0, // Remote, console as a backup if remote start is not present
    RemoteOrConsole = 1, // Remote or console at any time
    ConsoleLock = 2, // Console only, remote start locked out
    AutoStart = 3 // Autostart, requires remote start to activate
};

// runconfig/setup fields
struct RunConfigSetup {
    RunMode mode;
    bool staggered;
    StartMode startMode;
    bool stageFreeze;
    bool deepStageFoul;
    bool worstFoul;
    bool foulInEmpty;
    int stageSettle;
    int autoStartStageToStart;
    int autoStartVariance;
    int autoStartTimeout;
    int delayTime;
};

// runconfig/left/right fields
struct RunConfigSide {
    SeqType seqType;
    int seqSpeed;
    uint32_t indexMs;  // converted seconds → ms
};

extern RunConfigSetup runConfigSetup;
extern RunConfigSide runConfigLeft;
extern RunConfigSide runConfigRight;