#include "BenchHeat.h"
#include "BenchAdc.h"
#include "Ntc.h"
#include <PID_v2.h>
#include <driver/gpio.h>
#include <esp_arduino_version.h>
#ifdef BENCH_ESPHOME
#include <esp_timer.h>
#endif

namespace bench {
namespace {
constexpr uint32_t sampleMs = 250, staleMs = 500;
constexpr uint8_t pwmChannel = 0, pwmBits = 8, maxDuty = 25;
constexpr uint16_t pwmHz = 500;
constexpr float maxPercent = 100.0f * maxDuty / 255.0f;
constexpr uint32_t baselineMs = 20000, trialHeatMs = 120000, coastMs = 120000;
constexpr uint8_t trialDuty = 12;
constexpr float trialRise = 3.0f, trialMargin = 3.0f;
static_assert(trialDuty < maxDuty, "Trial duty must be below the bench cap");

PID_v2 pid(3.0, 0.15, 0.0, PID::Direct);
HeatStatus status;
bool pwmReady = false;
HeatCommand startPending = HeatCommand::None;
uint8_t duty = 0;
uint32_t measuredAt = 0, lastSampleAt = 0;
uint32_t trialStartedAt = 0, coastStartedAt = 0;
float trialCeiling = NAN;
bool coasting = false;

#ifdef BENCH_ESPHOME
// Native ESPHome services can occupy the main loop, including during an update.
// The timer only revokes the hardware enable. The main loop handles the fault and PID.
portMUX_TYPE enableLock = portMUX_INITIALIZER_UNLOCKED;
esp_timer_handle_t enableWatchdog = nullptr;
int64_t sampleStartedUs = 0;
int64_t enableDeadlineUs = 0;
const char *enableFault = nullptr;

void checkEnableWatchdog(void *) {
    portENTER_CRITICAL(&enableLock);
    if (enableDeadlineUs) {
        if (gpio_get_level(gpio_num_t(faultPin)) == 0) enableFault = "FAULT_N active";
        else if (esp_timer_get_time() >= enableDeadlineUs) enableFault = "Stale temperature";
        if (enableFault) {
            gpio_set_level(gpio_num_t(enablePin), 0);
            enableDeadlineUs = 0;
        }
    }
    portEXIT_CRITICAL(&enableLock);
}

bool beginEnableWatchdog() {
    esp_timer_create_args_t config{};
    config.callback = checkEnableWatchdog;
    config.name = "heater-enable";
    if (esp_timer_create(&config, &enableWatchdog) != ESP_OK) return false;
    if (esp_timer_start_periodic(enableWatchdog, 10000) == ESP_OK) return true;
    esp_timer_delete(enableWatchdog);
    return false;
}

const char *takeEnableFault() {
    portENTER_CRITICAL(&enableLock);
    const char *reason = enableFault;
    enableFault = nullptr;
    portEXIT_CRITICAL(&enableLock);
    return reason;
}
#endif

bool writeDuty(uint8_t value) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    return ledcWriteChannel(pwmChannel, value);
#else
    ledcWrite(pwmChannel, value);
    return true;
#endif
}

void inhibit() {
#ifdef BENCH_ESPHOME
    portENTER_CRITICAL(&enableLock);
    gpio_set_level(gpio_num_t(enablePin), 0);
    enableDeadlineUs = 0;
    portEXIT_CRITICAL(&enableLock);
#else
    digitalWrite(enablePin, LOW);
#endif
    if (pwmReady) writeDuty(0);
}

void failTrial(const char *reason) {
    status.trialActive = false;
    status.trialPhase = TrialPhase::Failed;
    status.trialMessage = reason;
    Serial.printf("TUNE ERROR %s\n", reason);
}

void stopRun(const char *reason) {
    inhibit();
    duty = 0;
    status.requestedPercent = 0;
    status.running = false;
    if (status.trialActive) failTrial(reason);
    pid.SetMode(PID::Manual);
    status.message = reason;
    Serial.printf("STOP %s\n", reason);
}

void startTrial(uint32_t now, const temperature::Settings &settings) {
    trialCeiling = min(status.celsius + trialRise, settings.maxTemperature - trialMargin);
    if (trialCeiling - status.celsius < 0.75f) {
        failTrial("Too near temperature limit");
        return;
    }
    trialStartedAt = now;
    coasting = false;
    status.running = status.trialActive = true;
    Serial.println("TUNE BEGIN");
}

uint8_t sampleTrial(uint32_t now) {
    const uint32_t elapsed = now - trialStartedAt;
    uint8_t drive = 0;
    if (!coasting && status.celsius >= trialCeiling) {
        coasting = true;
        coastStartedAt = now;
    } else if (!coasting && elapsed >= baselineMs + trialHeatMs) {
        coasting = true;
        coastStartedAt = now;
    }

    if (coasting) {
        status.trialPhase = TrialPhase::Cooling;
        status.trialMessage = "Trial: cooling";
    } else if (elapsed < baselineMs) {
        status.trialPhase = TrialPhase::Baseline;
        status.trialMessage = "Trial: baseline";
    } else {
        status.trialPhase = TrialPhase::Heating;
        status.trialMessage = "Trial: heating";
        drive = trialDuty;
    }
    status.message = status.trialMessage;

    Serial.printf("TUNE SAMPLE,%lu,%.3f,%.3f\n", static_cast<unsigned long>(elapsed),
                  status.celsius, 100.0f * drive / 255.0f);
    if (coasting && uint32_t(now - coastStartedAt) >= coastMs) {
        status.trialActive = false;
        status.trialPhase = TrialPhase::Complete;
        status.trialMessage = "Trial complete";
        stopRun("Stopped");
        Serial.println("TUNE COMPLETE");
    }
    return drive;
}

bool checkRun(uint32_t now) {
#ifdef BENCH_ESPHOME
    const char *fault = takeEnableFault();
    if (status.running && fault) stopRun(fault);
#endif
    if (!status.running) return false;
    if (uint32_t(now - measuredAt) >= staleMs) stopRun("Stale temperature");
    else if (digitalRead(faultPin) == LOW) stopRun("FAULT_N active");
    return status.running;
}

void measureTemperature(const temperature::Settings &settings) {
    status.probe = ProbeState::Unavailable;
    status.millivolts = NAN;
    status.celsius = NAN;
    if (!startAdc()) return;
    delay(adcConversionMs);
    uint16_t raw = 0;
    if (!readAdc(raw)) return;
    status.millivolts = adcMillivolts(raw);
    if (status.millivolts <= temperature::openProbeMv) {
        status.probe = ProbeState::Open;
    } else if (status.millivolts >= temperature::shortedProbeMv) {
        status.probe = ProbeState::Shorted;
    } else {
        status.celsius = temperature::ntcCelsius(status.millivolts, settings.r25, settings.beta);
        status.probe = isfinite(status.celsius) && status.celsius >= temperature::minimumSetpoint
                           ? ProbeState::Valid : ProbeState::Invalid;
    }
}

const char *heatingFault(const temperature::Settings &settings) {
    switch (status.probe) {
        case ProbeState::Unavailable: return "PCB B ADC offline";
        case ProbeState::Open: return "NTC disconnected";
        case ProbeState::Shorted: return "NTC short circuit";
        case ProbeState::Invalid: return "NTC out of range";
        case ProbeState::Valid: break;
    }
    if (!isfinite(settings.maxTemperature) ||
        settings.maxTemperature < temperature::minimumTemperatureLimit ||
        settings.maxTemperature > temperature::maximumTemperatureLimit) return "Invalid temp limit";
    if (status.celsius >= settings.maxTemperature) return "Temperature cutoff";
    if (!isfinite(settings.setpoint) || settings.setpoint < temperature::minimumSetpoint ||
        settings.setpoint > settings.maxTemperature - temperature::setpointMargin) return "Invalid setpoint";
    if (!pwmReady) return "PWM fault";
    if (digitalRead(faultPin) == LOW) return "FAULT_N active";
    return nullptr;
}
}

bool beginHeat() {
    gpio_set_level(gpio_num_t(enablePin), 0);
    gpio_set_level(gpio_num_t(pwmPin), 0);
    pinMode(enablePin, OUTPUT);
    pinMode(pwmPin, OUTPUT);
    pinMode(faultPin, INPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    pwmReady = ledcAttachChannel(pwmPin, pwmHz, pwmBits, pwmChannel);
#else
    pwmReady = ledcSetup(pwmChannel, pwmHz, pwmBits) > 0;
    if (pwmReady) {
        ledcWrite(pwmChannel, 0);
        ledcAttachPin(pwmPin, pwmChannel);
    }
#endif
    inhibit();
#ifdef BENCH_ESPHOME
    pwmReady = pwmReady && beginEnableWatchdog();
#endif
    pid.SetSampleTime(sampleMs);
    pid.SetOutputLimits(0, maxPercent);
    return pwmReady;
}

void commandHeat(HeatCommand command) {
    if (command == HeatCommand::Stop) {
        if (trialInProgress()) {
            cancelHeatTrial("Trial cancelled");
            return;
        }
        startPending = HeatCommand::None;
        if (status.running) stopRun("Stopped");
    } else if ((command == HeatCommand::Start || command == HeatCommand::Trial) &&
               !status.running && !trialInProgress()) {
        startPending = command;
        if (command == HeatCommand::Trial) {
            ++status.trialSequence;
            status.trialPhase = TrialPhase::Pending;
            status.trialMessage = "Trial pending";
        }
    }
}

bool serviceHeat(uint32_t now) {
    checkRun(now);
    return uint32_t(now - lastSampleAt) >= sampleMs;
}

void sampleHeat(uint32_t now, const temperature::Settings &settings, bool logSample) {
    inhibit();
#ifdef BENCH_ESPHOME
    sampleStartedUs = esp_timer_get_time();
#endif
    lastSampleAt = now;
    measureTemperature(settings);
    measuredAt = now;
    status.sampleAt = now;
    const HeatCommand startRequested = startPending;
    startPending = HeatCommand::None;

    status.blockingFault = heatingFault(settings);
    const char *fault = status.blockingFault;
    if (!fault && settings.enabled != 1) fault = "Heating disabled";

    if (fault) {
        if (status.running) stopRun(fault);
        if (startRequested == HeatCommand::Trial) failTrial(fault);
        status.message = fault;
    } else if (startRequested == HeatCommand::Trial && !status.running) {
        startTrial(now, settings);
    } else if (startRequested == HeatCommand::Start && !status.running) {
        pid.SetTunings(settings.kp, settings.ki, settings.kd);
        pid.Start(status.celsius, 0.0, settings.setpoint);
        status.running = true;
        status.message = "PID running";
        Serial.printf("START PID Kp=%.2f Ki=%.2f Kd=%.2f R25=%.0f Beta=%.0f Tmax=%.1f\n",
                      settings.kp, settings.ki, settings.kd, settings.r25,
                      settings.beta, settings.maxTemperature);
    } else if (!status.running) {
        status.message = "Stopped";
    }

    duty = 0;
    if (checkRun(millis()) && status.trialActive) {
        duty = sampleTrial(now);
    } else if (status.running) {
        pid.Setpoint(settings.setpoint);
        const double percent = pid.Run(status.celsius);
        if (isfinite(percent)) {
            duty = uint8_t(constrain(lround(percent * 255.0 / 100.0), 0L, long(maxDuty)));
        } else {
            stopRun("Invalid PID output");
        }
    }
    status.requestedPercent = 100.0f * duty / 255.0f;
    if (logSample) {
        Serial.printf("%lu ms NTC=%.2f C cible=%.1f C demande=%.1f %% %s\n",
                      static_cast<unsigned long>(measuredAt), status.celsius, settings.setpoint,
                      status.requestedPercent, status.message);
    }
}

void applyHeat() {
    if (checkRun(millis()) && duty) {
        if (!writeDuty(duty)) {
            pwmReady = false;
            stopRun("PWM fault");
            return;
        }
#ifdef BENCH_ESPHOME
        const int64_t deadline = sampleStartedUs + int64_t(staleMs) * 1000;
        portENTER_CRITICAL(&enableLock);
        if (enableFault == nullptr && deadline > esp_timer_get_time() &&
            gpio_get_level(gpio_num_t(faultPin)) != 0) {
            enableDeadlineUs = deadline;
            gpio_set_level(gpio_num_t(enablePin), 1);
        }
        portEXIT_CRITICAL(&enableLock);
        checkRun(millis());
#else
        digitalWrite(enablePin, HIGH);
#endif
    }
}

const HeatStatus &heatStatus() { return status; }
bool trialInProgress() { return status.trialActive || status.trialPhase == TrialPhase::Pending; }
void cancelHeatTrial(const char *reason) {
    if (status.trialPhase == TrialPhase::Pending) {
        startPending = HeatCommand::None;
        failTrial(reason);
    } else if (status.trialActive) {
        stopRun(reason);
    }
}
void pauseHeatOutput() { inhibit(); }
}
