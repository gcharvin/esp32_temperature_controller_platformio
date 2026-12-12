#include "BenchPc.h"
#include <ArduinoJson.h>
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
    values["message"] = heat.message;
    values["program_running"] = active.programRunning;
    values["wifi_ip"] = active.staIp;
    values["wifi_mac"] = active.staMac;
    values["ap_ip"] = active.apIp;
    values["ap_mac"] = active.apMac;
    values["network_notice"] = ctx.networkNotice;
    values["control_storage_fault"] = ctx.storageFault;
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
    config["ap_enabled"] = bool(net.apEnabled);
    config["ap_ssid"] = net.apSsid;
    config["ap_password_set"] = bool(net.apPassword[0]);
    config["ap_channel"] = net.apChannel;
    config["baud"] = net.baud;
    config["framing"] = serialFrames[net.framing];
    config["mqtt_enabled"] = bool(net.mqttEnabled);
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
        if (!copyText(value, next.ssid)) return "SSID invalide";
    } else if (strcmp(key, "password") == 0) {
        if (!copyText(value, next.password)) return "Mot de passe invalide";
    } else if (strcmp(key, "ap_ssid") == 0) {
        if (!copyText(value, next.apSsid)) return "SSID invalide";
    } else if (strcmp(key, "ap_password") == 0) {
        if (!copyText(value, next.apPassword, 8)) return "Mot de passe AP invalide (8 octets minimum)";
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
    } else {
        return "Paramètre inconnu ou type invalide";
    }
    if (!validNetworkSettings(next)) return "Paramètre réseau hors limites";
    return ctx.saveNetwork(next) ? nullptr : "Enregistrement réseau impossible";
}

const char *setSetting(const char *key, JsonVariantConst value, const PcContext &ctx) {
    if (owner[0]) return "Acquisition en cours";
    if (strcmp(key, "backlight") == 0) {
        if (!value.is<bool>()) return "Expected a boolean value";
        return ctx.saveBacklight(value.as<bool>()) ? nullptr : "Could not save LCD backlight";
    }
    auto next = ctx.control;
    if (strcmp(key, "enabled") == 0) {
        if (!value.is<bool>()) return "Valeur booléenne attendue";
        next.enabled = value.as<bool>();
    } else {
        for (const auto &field : controlFields) {
            if (strcmp(key, field.name) != 0) continue;
            const bool setpoint = strcmp(key, "setpoint") == 0;
            const bool limit = strcmp(key, "max_temperature") == 0;
            if (heatStatus().running && (!setpoint || heatStatus().trialActive)) return "Arrêter le PID";
            const float high = setpoint ? next.maxTemperature - temperature::setpointMargin : field.maximum;
            if (!validNumber(value, field.minimum, high)) return "Valeur hors limites";
            next.*field.member = value.as<float>();
            if (limit) next.setpoint = min(next.setpoint, next.maxTemperature - temperature::setpointMargin);
            return ctx.saveControl(next) ? nullptr : "Enregistrement du contrôle impossible";
        }
        return setNetwork(key, value, ctx);
    }
    return ctx.saveControl(next) ? nullptr : "Enregistrement du contrôle impossible";
}

const char *acquisition(const char *op, const JsonDocument &request, const PcContext &ctx) {
    const auto token = request["owner"].as<JsonString>();
    if (token.size() != 32 || strlen(token.c_str()) != 32) return "Identifiant de session invalide";
    if (owner[0] && strcmp(owner, token.c_str()) != 0) return "Acquisition déjà active";
    if (strcmp(op, "release") == 0) {
        clearPcTarget();
        return nullptr;
    }
    if (!heatStatus().running || heatStatus().trialActive) return "PID indisponible pour l’acquisition";
    if (strcmp(op, "renew") == 0) {
        if (!owner[0]) return "Session expirée";
    } else {
        const auto value = request["value"];
        if (!validNumber(value, temperature::minimumSetpoint,
                         ctx.control.maxTemperature - temperature::setpointMargin)) return "Consigne hors limites";
        memcpy(owner, token.c_str(), sizeof(owner));
        target = value.as<float>();
    }
    renewedAt = millis();
    return nullptr;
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
        // A state request is a read-only probe, including after a controller reboot.
    } else if (strcmp(request["boot_id"] | "", bootId) != 0) {
        error = "Le contrôleur a redémarré";
    } else if (strcmp(op, "set") == 0) {
        error = setSetting(request["key"] | "", request["value"], ctx);
    } else if (strcmp(op, "stop") == 0) {
        clearPcTarget();
        ctx.command(HeatCommand::Stop);
    } else if (strcmp(op, "start") == 0) {
        if (!ctx.control.enabled || ctx.storageFault || heatStatus().running) error = "Démarrage PID indisponible";
        else ctx.command(HeatCommand::Start);
    } else if (strcmp(op, "target") == 0 || strcmp(op, "renew") == 0 || strcmp(op, "release") == 0) {
        error = acquisition(op, request, ctx);
    } else {
        error = "Commande inconnue";
    }
    JsonDocument response;
    response["pc"] = 1;
    response["id"] = request["id"].as<uint32_t>();
    response["ok"] = error == nullptr;
    if (error) response["error"] = error;
    else if (strcmp(op, "state") == 0) fillState(response["result"].to<JsonObject>(), ctx);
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

void servicePcTarget(uint32_t now) {
    if (!owner[0]) return;
    if (uint32_t(now - renewedAt) >= targetTimeoutMs) commandHeat(HeatCommand::Stop);
    if (!heatStatus().running) clearPcTarget();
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
