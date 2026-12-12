#pragma once
#include <Arduino.h>
#include "../temperature/Settings.h"

namespace bench {
enum class ProbeState { Unavailable, Open, Shorted, Invalid, Valid };
enum class HeatCommand { None, Start, Stop, Trial };

struct HeatStatus {
    uint32_t sampleAt = 0;
    float celsius = NAN;
    float millivolts = NAN;
    float requestedPercent = 0;
    const char *message = "Stopped";
    bool running = false;
    bool trialActive = false;
    const char *trialMessage = nullptr;
    ProbeState probe = ProbeState::Unavailable;
};

void beginHeat();
void commandHeat(HeatCommand command);
bool serviceHeat(uint32_t now);
void sampleHeat(uint32_t now, const temperature::Settings &settings);
void applyHeat();
void pauseHeatOutput();
const HeatStatus &heatStatus();
}
