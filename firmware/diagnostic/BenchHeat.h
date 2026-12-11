#pragma once
#include <Arduino.h>
#include "../temperature/Settings.h"

namespace bench {
enum class ProbeState { Unavailable, Open, Shorted, Invalid, Valid };
enum class HeatCommand { None, Start, Stop };

struct HeatStatus {
    float celsius = NAN;
    float millivolts = NAN;
    float requestedPercent = 0;
    const char *message = "ARRET";
    bool running = false;
    ProbeState probe = ProbeState::Unavailable;
};

void beginHeat();
void commandHeat(HeatCommand command);
bool serviceHeat(uint32_t now);
void sampleHeat(uint32_t now, const temperature::Settings &settings);
void applyHeat();
const HeatStatus &heatStatus();
}
