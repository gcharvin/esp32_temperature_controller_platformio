#include "BenchPc.h"
#ifndef BENCH_ESPHOME
#include "BenchOta.h"
#endif
#include <ArduinoJson.h>
#include <esp_attr.h>
#include <esp_system.h>

namespace bench {
namespace {
char bootId[9]{};
char replyBuffer[1400]{};
size_t replySize = 0;
float target = NAN;
uint32_t renewedAt = 0;
char owner[33]{};
constexpr uint32_t targetTimeoutMs = 15000;
char trialToken[33]{};
uint32_t trialContactAt = 0;
constexpr uint32_t trialTimeoutMs = 8000;
constexpr uint32_t pcRestartMagic = 0x50435253;
RTC_NOINIT_ATTR uint32_t pcRestartMarker;
bool restartPending = false;
uint32_t restartRequestedAt = 0;

struct ControlField {
    const char *name;
    float temperature::Settings::*member;
    float minimum, maximum;
};

constexpr ControlField controlFields[] = {
    {"setpoint", &temperature::Settings::setpoint, temperature::minimumSetpoint,
     temperature::maximumTemperatureLimit - temperature::setpointMargin},
    {"kp", &temperature::Settings::kp, 0, 20},
    {"ki", &temperature::Settings::ki, 0, 2},
    {"kd", &temperature::Settings::kd, 0, 10},
    {"r25", &temperature::Settings::r25, temperature::minimumR25, temperature::maximumR25},
    {"max_temperature", &temperature::Settings::maxTemperature,
     temperature::minimumTemperatureLimit, temperature::maximumTemperatureLimit},
};

const char *trialPhaseName(TrialPhase phase) {
    switch (phase) {
        case TrialPhase::Pending: return "pending";
        case TrialPhase::Baseline: return "baseline";
        case TrialPhase::Heating: return "heating";
        case TrialPhase::Cooling: return "cooling";
        case TrialPhase::Complete: return "complete";
        case TrialPhase::Failed: return "failed";
        default: return "idle";
    }
}

void fillState(JsonObject result, const PcContext &ctx) {
    const auto &heat = heatStatus();
    const auto &net = ctx.network;
    const auto &active = ctx.status;
    const uint32_t now = millis();
    const bool valid = heat.probe == ProbeState::Valid && uint32_t(now - heat.sampleAt) < 500;
    auto values = result["values"].to<JsonObject>();
    values["temperature_c"] = valid ? heat.celsius : NAN;
    values["ambient_c"] = ctx.ambientC;
    values["setpoint_c"] = effectivePcTarget(ctx.control.setpoint);
    values["output_percent"] = heat.requestedPercent;
    values["running"] = heat.running;
    values["trial_active"] = heat.trialActive;
    values["trial_phase"] = trialPhaseName(heat.trialPhase);
    values["trial_sequence"] = heat.trialSequence;
    values["trial_message"] = heat.trialMessage;
    values["gain_backup"] = ctx.gainBackupAvailable;
    values["message"] = heat.message;
    values["program_running"] = active.programRunning;
    values["wifi_ip"] = active.staIp;
    values["wifi_mac"] = active.staMac;
    values["ap_ip"] = active.apIp;
    values["ap_mac"] = active.apMac;
    values["network_notice"] = ctx.networkNotice;
    values["control_storage_fault"] = ctx.storageFault;
#ifdef BENCH_ESPHOME
    values["wifi_tools"] = true;
    values["ota_supported"] = false;
    values["firmware"] = "esphome";
    values["control_owner"] = owner[0] ? "usb" : nullptr;
#else
    values["wifi_tools"] = true;
    values["ota_supported"] = true;
#endif
    result["boot_id"] = bootId;
    result["uptime_ms"] = now;
    result["sample_uptime_ms"] = heat.sampleAt;
    result["measurement_valid"] = valid;

    auto config = result["settings"].to<JsonObject>();
    for (const auto &field : controlFields) config[field.name] = ctx.control.*field.member;
    config["enabled"] = bool(ctx.control.enabled);
    config["backlight"] = ctx.backlight;
    config["beta"] = ctx.control.beta;
    config["ssid"] = net.ssid;
    config["password_set"] = bool(net.password[0]);
#ifndef BENCH_ESPHOME
    config["ap_enabled"] = bool(net.apEnabled);
    config["ap_ssid"] = net.apSsid;
    config["ap_password_set"] = bool(net.apPassword[0]);
    config["ap_channel"] = net.apChannel;
#endif
    config["baud"] = net.baud;
    config["framing"] = serialFrames[net.framing];
    config["mqtt_enabled"] = bool(net.mqttEnabled);
#ifndef BENCH_ESPHOME
    config["ota_key_set"] = otaKeyConfigured();
#endif
}

bool validNumber(JsonVariantConst value, float minimum, float maximum) {
    if (!value.is<float>() || value.is<bool>()) return false;
    const float number = value.as<float>();
    return isfinite(number) && number >= minimum && number <= maximum;
}

template <size_t Size>
bool copyText(JsonVariantConst value, char (&dest)[Size], size_t minimum = 0) {
    if (!value.is<const char *>()) return false;
    const auto text = value.as<JsonString>();
    if (text.size() >= Size || (text.size() && text.size() < minimum)) return false;
    for (size_t i = 0; i < text.size(); ++i) {
        const unsigned char byte = text.c_str()[i];
        if (byte < 32 || byte == 127) return false;
    }
    memcpy(dest, text.c_str(), text.size() + 1);
    return true;
}

const char *setNetwork(const char *key, JsonVariantConst value, const PcContext &ctx) {
    auto next = ctx.network;
    if (strcmp(key, "ssid") == 0) {
        if (!copyText(value, next.ssid)) return "Invalid SSID";
    } else if (strcmp(key, "password") == 0) {
        if (!copyText(value, next.password)) return "Invalid password";
#ifndef BENCH_ESPHOME
    } else if (strcmp(key, "ap_ssid") == 0) {
        if (!copyText(value, next.apSsid)) return "Invalid SSID";
    } else if (strcmp(key, "ap_password") == 0) {
        if (!copyText(value, next.apPassword, 8)) return "Invalid access point password (at least 8 bytes)";
    } else if (strcmp(key, "ap_channel") == 0 && value.is<uint8_t>()) {
        next.apChannel = value.as<uint8_t>();
    } else if (strcmp(key, "baud") == 0 && value.is<uint32_t>()) {
        next.baud = value.as<uint32_t>();
    } else if (strcmp(key, "framing") == 0 && value.is<const char *>()) {
        next.framing = serialFrameCount;
        for (int i = 0; i < serialFrameCount; ++i) {
            if (value == serialFrames[i]) next.framing = i;
        }
    } else if (strcmp(key, "ap_enabled") == 0 && value.is<bool>()) {
        next.apEnabled = value.as<bool>();
    } else if (strcmp(key, "mqtt_enabled") == 0 && value.is<bool>()) {
        next.mqttEnabled = value.as<bool>();
#endif
    } else {
        return "Unknown setting or invalid value type";
    }
    if (!validNetworkSettings(next)) return "Network setting out of range";
    return ctx.saveNetwork(next) ? nullptr : "Could not save network settings";
}

const char *setSetting(const char *key, JsonVariantConst value, const PcContext &ctx) {
    if (owner[0]) return "Acquisition running";
    if (trialInProgress()) return "Heat trial in progress";
    if (strcmp(key, "backlight") == 0) {
        if (!value.is<bool>()) return "Expected a boolean value";
        return ctx.saveBacklight(value.as<bool>()) ? nullptr : "Could not save LCD backlight";
    }
    if (strcmp(key, "ota_key") == 0) {
        if (heatStatus().running || acquisitionProgramRunning()) return "Stop the PID and any acquisition before changing the OTA key";
        char hex[65]{};
        if (!copyText(value, hex, 64) || strspn(hex, "0123456789abcdef") != strlen(hex))
            return "The OTA key must contain 64 lowercase hexadecimal characters";
        return ctx.saveOtaKey(hex) ? nullptr : "Could not save the OTA key";
    }
    auto next = ctx.control;
    if (strcmp(key, "enabled") == 0) {
        if (!value.is<bool>()) return "Expected a boolean value";
        next.enabled = value.as<bool>();
    } else {
        for (const auto &field : controlFields) {
            if (strcmp(key, field.name) != 0) continue;
            const bool setpoint = strcmp(key, "setpoint") == 0;
            const bool limit = strcmp(key, "max_temperature") == 0;
            if (heatStatus().running && (!setpoint || heatStatus().trialActive)) return "Stop the PID before changing this setting";
            const float high = setpoint ? next.maxTemperature - temperature::setpointMargin : field.maximum;
            if (!validNumber(value, field.minimum, high)) return "Value out of range";
            next.*field.member = value.as<float>();
            if (limit) next.setpoint = min(next.setpoint, next.maxTemperature - temperature::setpointMargin);
            return ctx.saveControl(next) ? nullptr : "Could not save control settings";
        }
        return setNetwork(key, value, ctx);
    }
    return ctx.saveControl(next) ? nullptr : "Could not save control settings";
}

const char *saveWifi(const JsonDocument &request, const PcContext &ctx) {
    if (owner[0] || acquisitionProgramRunning()) return "Acquisition running";
    if (trialInProgress()) return "Heat trial in progress";
    auto next = ctx.network;
    if (!copyText(request["ssid"], next.ssid) || !next.ssid[0]) return "Invalid SSID";
    if (!copyText(request["password"], next.password, 8)) return "Invalid password";
    return ctx.saveNetwork(next) ? nullptr : "Could not save network settings";
}

bool canRestart() {
    return !heatStatus().running && !owner[0] && !trialInProgress() && !acquisitionProgramRunning();
}

void fillWifiScan(JsonObject result) {
    const auto &scan = wifiScan();
    if (scan.state == WifiScan::State::Running) {
        result["status"] = "running";
    } else if (scan.state == WifiScan::State::Complete) {
        result["status"] = "complete";
        auto networks = result["networks"].to<JsonArray>();
        for (uint8_t i = 0; i < scan.count; ++i) {
            auto network = networks.add<JsonObject>();
            network["ssid"] = scan.networks[i].ssid;
            network["rssi"] = scan.networks[i].rssi;
        }
    } else {
        result["status"] = scan.state == WifiScan::State::Idle ? "idle" : "failed";
    }
}

const char *acquisition(const char *op, const JsonDocument &request, const PcContext &ctx) {
    const auto token = request["owner"].as<JsonString>();
    if (token.size() != 32 || strlen(token.c_str()) != 32) return "Invalid session ID";
    if (owner[0] && strcmp(owner, token.c_str()) != 0) return "An acquisition is already active";
    if (strcmp(op, "release") == 0) {
        clearPcTarget();
        return nullptr;
    }
    if (!heatStatus().running || heatStatus().trialActive) return "The PID is unavailable for acquisition";
    if (strcmp(op, "renew") == 0) {
        if (!owner[0]) return "Session expired";
    } else {
        const auto value = request["value"];
        if (!validNumber(value, temperature::minimumSetpoint,
                         ctx.control.maxTemperature - temperature::setpointMargin)) return "Setpoint out of range";
        memcpy(owner, token.c_str(), sizeof(owner));
        target = value.as<float>();
    }
    renewedAt = millis();
    return nullptr;
}

const char *startPcTrial(const JsonDocument &request, const PcContext &ctx) {
    if (owner[0] || heatStatus().running || trialInProgress()) return "Stop the PID before starting a heat trial";
    if (!ctx.control.enabled || ctx.storageFault) return "Enable heating before starting a heat trial";
    const auto token = request["trial_token"].as<JsonString>();
    if (token.size() != 32 || strlen(token.c_str()) != 32) return "Invalid heat-trial session ID";
    if (!ctx.savePreviousGains()) return "Could not back up the PID gains";
    memcpy(trialToken, token.c_str(), sizeof(trialToken));
    trialContactAt = millis();
    ctx.command(HeatCommand::Trial);
    return nullptr;
}

const char *applyTrialGains(const JsonDocument &request, const PcContext &ctx) {
    const auto &heat = heatStatus();
    if (owner[0] || heat.running || trialInProgress()) return "Stop the PID before changing the gains";
    if (heat.trialPhase != TrialPhase::Complete || !ctx.gainBackupAvailable ||
        !request["trial_sequence"].is<uint32_t>() || request["trial_sequence"].as<uint32_t>() != heat.trialSequence) {
        return "These gains do not belong to the controller’s latest completed heat trial";
    }
    auto next = ctx.control;
    const auto gains = request["gains"].as<JsonObjectConst>();
    for (const auto &field : controlFields) {
        if (field.member != &temperature::Settings::kp && field.member != &temperature::Settings::ki &&
            field.member != &temperature::Settings::kd) continue;
        const auto value = gains[field.name];
        if (!validNumber(value, field.minimum, field.maximum)) return "PID gain out of range";
        next.*field.member = value.as<float>();
    }
    return ctx.saveControl(next) ? nullptr : "Could not save PID gains";
}
}

void beginPc() {
    snprintf(bootId, sizeof(bootId), "%08lx", static_cast<unsigned long>(esp_random()));
}

void handlePcLine(const char *line, const PcContext &ctx) {
    if (replySize) return;
    JsonDocument request;
    if (deserializeJson(request, line, DeserializationOption::NestingLimit(3)) ||
        request["pc"].as<JsonVariantConst>() != 1 || !request["id"].is<uint32_t>()) return;

    const char *op = request["op"] | "";
    const char *error = nullptr;
    if (strcmp(op, "state") == 0) {
        if (trialToken[0] && strcmp(request["boot_id"] | "", bootId) == 0 &&
            strcmp(request["trial_token"] | "", trialToken) == 0) trialContactAt = millis();
    } else if (strcmp(request["boot_id"] | "", bootId) != 0) {
        error = "The controller restarted";
    } else if (restartPending) {
        error = "The controller is restarting";
    } else if (strcmp(op, "wifi_configure") == 0) {
        error = saveWifi(request, ctx);
    } else if (strcmp(op, "wifi_scan_start") == 0 || strcmp(op, "wifi_scan_status") == 0) {
        if (strcmp(op, "wifi_scan_start") == 0) {
            if (owner[0] || acquisitionProgramRunning()) error = "Acquisition running";
            else if (trialInProgress()) error = "Heat trial in progress";
            else startWifiScan();
        }
    } else if (strcmp(op, "restart") == 0) {
        if (!canRestart()) error = "Stop the PID and any acquisition before restarting";
        else {
            ctx.command(HeatCommand::Stop);
            restartPending = true;
            restartRequestedAt = millis();
        }
    } else if (strcmp(op, "set") == 0) {
        error = setSetting(request["key"] | "", request["value"], ctx);
    } else if (strcmp(op, "stop") == 0) {
        clearPcTarget();
        ctx.command(HeatCommand::Stop);
    } else if (strcmp(op, "start") == 0) {
        if (!ctx.control.enabled || ctx.storageFault || heatStatus().running || trialInProgress()) error = "Cannot start the PID";
        else ctx.command(HeatCommand::Start);
    } else if (strcmp(op, "trial_start") == 0) {
        error = startPcTrial(request, ctx);
    } else if (strcmp(op, "trial_apply") == 0) {
        error = applyTrialGains(request, ctx);
    } else if (strcmp(op, "trial_restore") == 0) {
        if (owner[0] || heatStatus().running || trialInProgress()) error = "Stop the PID before restoring gains";
        else {
            ctx.command(HeatCommand::Stop);
            error = ctx.restorePreviousGains();
        }
    } else if (strcmp(op, "target") == 0 || strcmp(op, "renew") == 0 || strcmp(op, "release") == 0) {
        error = acquisition(op, request, ctx);
    } else {
        error = "Unknown command";
    }
    JsonDocument response;
    response["pc"] = 1;
    response["id"] = request["id"].as<uint32_t>();
    response["ok"] = error == nullptr;
    if (error) response["error"] = error;
    else if (strcmp(op, "state") == 0) fillState(response["result"].to<JsonObject>(), ctx);
    else if (strcmp(op, "wifi_scan_start") == 0 || strcmp(op, "wifi_scan_status") == 0)
        fillWifiScan(response["result"].to<JsonObject>());
    if (measureJson(response) >= sizeof(replyBuffer)) return;
    replySize = serializeJson(response, replyBuffer);
    replyBuffer[replySize++] = '\n';
}

void flushPcReply() {
    if (replySize && size_t(Serial.availableForWrite()) >= replySize) {
        Serial.write(reinterpret_cast<const uint8_t *>(replyBuffer), replySize);
        replySize = 0;
    }
}

void servicePcControl(uint32_t now) {
    if (restartPending && !replySize && uint32_t(now - restartRequestedAt) >= 200) {
        restartPending = false;
        if (canRestart()) {
            pauseHeatOutput();
            Serial.flush();
            pcRestartMarker = pcRestartMagic;
            esp_restart();
        }
    }
#ifndef BENCH_ESPHOME
    serviceWifiScan();
#endif
    if (trialToken[0]) {
        if (trialInProgress() && uint32_t(now - trialContactAt) >= trialTimeoutMs) cancelHeatTrial("PC connection lost");
        if (!trialInProgress()) trialToken[0] = 0;
    }
    if (!owner[0]) return;
    if (uint32_t(now - renewedAt) >= targetTimeoutMs) commandHeat(HeatCommand::Stop);
    if (!heatStatus().running) clearPcTarget();
}

bool consumePcRestart() {
    const bool requested = esp_reset_reason() == ESP_RST_SW && pcRestartMarker == pcRestartMagic;
    pcRestartMarker = 0;
    return requested;
}

void clearPcTarget() {
    owner[0] = 0;
    target = NAN;
}

bool pcAcquisitionActive() { return owner[0] != 0; }

float effectivePcTarget(float configured) {
    return isfinite(target) ? target : configured;
}
}
