#pragma once
#include <Arduino.h>
#include "../temperature/Settings.h"

namespace bench {
enum class ProbeState { Unavailable, Open, Shorted, Invalid, Valid };
enum class HeatCommand { None, Start, Stop, Trial };
enum class TrialPhase { Idle, Pending, Baseline, Heating, Cooling, Complete, Failed };

struct HeatStatus {
    uint32_t sampleAt = 0;
    float celsius = NAN;
    float millivolts = NAN;
    float requestedPercent = 0;
    const char *message = "Stopped";
    bool running = false;
    const char *blockingFault = nullptr;
    bool trialActive = false;
    TrialPhase trialPhase = TrialPhase::Idle;
    uint32_t trialSequence = 0;
    const char *trialMessage = nullptr;
    ProbeState probe = ProbeState::Unavailable;
};

bool beginHeat();
void commandHeat(HeatCommand command);
bool serviceHeat(uint32_t now);
void sampleHeat(uint32_t now, const temperature::Settings &settings, bool logSample = true);
void applyHeat();
void pauseHeatOutput();
const HeatStatus &heatStatus();
bool trialInProgress();
void cancelHeatTrial(const char *reason);
}
