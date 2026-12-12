#pragma once
#include "BenchHeat.h"
#include "BenchNetwork.h"

namespace bench {
struct PcContext {
    const temperature::Settings &control;
    const NetworkSettings &network;
    const NetworkStatus &status;
    float ambientC;
    bool storageFault;
    const char *networkNotice;
    bool backlight;
    bool (*saveControl)(const temperature::Settings &);
    bool (*saveNetwork)(const NetworkSettings &);
    bool (*saveBacklight)(bool);
    void (*command)(HeatCommand);
};

void beginPc();
void handlePcLine(const char *line, const PcContext &context);
void flushPcReply();
void servicePcTarget(uint32_t now);
void clearPcTarget();
bool pcAcquisitionActive();
float effectivePcTarget(float configured);
}
