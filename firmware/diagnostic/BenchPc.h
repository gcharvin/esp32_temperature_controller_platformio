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
    bool (*saveOtaKey)(const char *);
    bool (*saveBacklight)(bool);
    void (*command)(HeatCommand);
    bool gainBackupAvailable;
    bool (*savePreviousGains)();
    const char *(*restorePreviousGains)();
};

void beginPc();
void handlePcLine(const char *line, const PcContext &context);
void flushPcReply();
void servicePcControl(uint32_t now);
bool consumePcRestart();
void clearPcTarget();
bool pcAcquisitionActive();
float effectivePcTarget(float configured);
}
