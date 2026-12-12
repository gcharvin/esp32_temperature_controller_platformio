#include "BenchOta.h"
#include <Arduino.h>
#include <WiFi.h>
#include <atomic>
#include <esp_http_server.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <mbedtls/md.h>
#include <mbedtls/sha256.h>

namespace bench {
namespace {
constexpr char product[] = "noirbleu-bench-pid-esp32-v1";
constexpr uint16_t otaPort = 8208;
constexpr int64_t nonceLifetimeUs = 30LL * 1000000;
constexpr int64_t uploadLifetimeUs = 90LL * 1000000;
enum class Stage : uint8_t { Idle, Requested, Ready, Rejected, Failed, Complete };
std::atomic<Stage> stage{Stage::Idle};
httpd_handle_t server = nullptr;
portMUX_TYPE keyLock = portMUX_INITIALIZER_UNLOCKED;
uint8_t otaKey[32]{};
bool keyConfigured = false;
char nonce[33]{};
int64_t nonceExpiresAt = 0;
uint32_t serverBootId = 0;

int digit(char value) {
    if (value >= '0' && value <= '9') return value - '0';
    if (value >= 'a' && value <= 'f') return value - 'a' + 10;
    return -1;
}

bool decode(const char *hex, uint8_t *bytes, size_t count) {
    if (strlen(hex) != count * 2) return false;
    for (size_t i = 0; i < count; ++i) {
        const int hi = digit(hex[2 * i]);
        const int lo = digit(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        bytes[i] = uint8_t(hi * 16 + lo);
    }
    return true;
}

bool equal(const uint8_t *left, const uint8_t *right, size_t count) {
    uint8_t diff = 0;
    for (size_t i = 0; i < count; ++i) diff |= left[i] ^ right[i];
    return diff == 0;
}

esp_err_t reply(httpd_req_t *request, const char *status, const char *json) {
    httpd_resp_set_status(request, status);
    httpd_resp_set_type(request, "application/json");
    httpd_resp_set_hdr(request, "Cache-Control", "no-store");
    httpd_resp_set_hdr(request, "Connection", "close");
    return httpd_resp_sendstr(request, json);
}

esp_err_t challenge(httpd_req_t *request) {
    if (!otaKeyConfigured()) return reply(request, "403 Forbidden", "{\"error\":\"OTA is disabled\"}");
    if (stage.load() != Stage::Idle) return reply(request, "409 Conflict", "{\"error\":\"An update is in progress\"}");
    uint8_t random[16];
    esp_fill_random(random, sizeof(random));
    for (size_t i = 0; i < sizeof(random); ++i) snprintf(nonce + i * 2, 3, "%02x", random[i]);
    nonceExpiresAt = esp_timer_get_time() + nonceLifetimeUs;
    uint8_t mac[6]{};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char body[192];
    snprintf(body, sizeof(body),
             "{\"product\":\"%s\",\"nonce\":\"%s\",\"boot_id\":\"%08lx\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\"}",
             product, nonce, static_cast<unsigned long>(serverBootId), mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return reply(request, "200 OK", body);
}

bool authenticate(httpd_req_t *request, uint8_t (&digest)[32]) {
    char suppliedNonce[33], hash[65], mac[65];
    uint8_t supplied[32], expected[32], key[32];
    if (esp_timer_get_time() >= nonceExpiresAt ||
        httpd_req_get_hdr_value_str(request, "X-Bench-Nonce", suppliedNonce, sizeof(suppliedNonce)) != ESP_OK ||
        strcmp(nonce, suppliedNonce) != 0 ||
        httpd_req_get_hdr_value_str(request, "X-Bench-SHA256", hash, sizeof(hash)) != ESP_OK ||
        httpd_req_get_hdr_value_str(request, "X-Bench-Auth", mac, sizeof(mac)) != ESP_OK ||
        !decode(hash, digest, sizeof(digest)) || !decode(mac, supplied, sizeof(supplied))) return false;

    portENTER_CRITICAL(&keyLock);
    const bool configured = keyConfigured;
    memcpy(key, otaKey, sizeof(key));
    portEXIT_CRITICAL(&keyLock);
    if (!configured) return false;
    char message[160];
    const int length = snprintf(message, sizeof(message), "%s:%s:%u:%s", product, nonce,
                                static_cast<unsigned>(request->content_len), hash);
    const bool computed = mbedtls_md_hmac(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), key, sizeof(key),
                                          reinterpret_cast<const uint8_t *>(message), length, expected) == 0;
    if (!computed || !equal(expected, supplied, sizeof(expected))) return false;
    nonceExpiresAt = 0;
    return true;
}

bool writeImage(httpd_req_t *request, const esp_partition_t *target, const uint8_t (&expected)[32]) {
    esp_ota_handle_t handle;
    if (esp_ota_begin(target, request->content_len, &handle) != ESP_OK) return false;
    mbedtls_sha256_context hash;
    mbedtls_sha256_init(&hash);
    bool ok = mbedtls_sha256_starts_ret(&hash, 0) == 0;
    size_t remaining = request->content_len;
    uint8_t buffer[2048];
    const int64_t deadline = esp_timer_get_time() + uploadLifetimeUs;
    while (ok && remaining && esp_timer_get_time() < deadline) {
        const int received = httpd_req_recv(request, reinterpret_cast<char *>(buffer),
                                           remaining < sizeof(buffer) ? remaining : sizeof(buffer));
        if (received <= 0) break;
        ok = mbedtls_sha256_update_ret(&hash, buffer, received) == 0 &&
             esp_ota_write(handle, buffer, received) == ESP_OK;
        remaining -= received;
    }
    uint8_t actual[32];
    ok = ok && remaining == 0 && mbedtls_sha256_finish_ret(&hash, actual) == 0 &&
         equal(actual, expected, sizeof(actual));
    mbedtls_sha256_free(&hash);
    if (!ok) {
        esp_ota_abort(handle);
        return false;
    }
    esp_app_desc_t app{};
    return esp_ota_end(handle) == ESP_OK &&
           esp_ota_get_partition_description(target, &app) == ESP_OK &&
           esp_ota_set_boot_partition(target) == ESP_OK;
}

esp_err_t upload(httpd_req_t *request) {
    if (stage.load() != Stage::Idle) return reply(request, "409 Conflict", "{\"error\":\"An update is in progress\"}");
    const auto *target = esp_ota_get_next_update_partition(nullptr);
    if (!target || !request->content_len || request->content_len > target->size)
        return reply(request, "400 Bad Request", "{\"error\":\"Image does not fit the firmware partition\"}");
    uint8_t digest[32];
    if (!authenticate(request, digest))
        return reply(request, "401 Unauthorized", "{\"error\":\"Incorrect OTA key or expired challenge\"}");

    stage.store(Stage::Requested);
    const int64_t deadline = esp_timer_get_time() + 2000000;
    while (stage.load() == Stage::Requested && esp_timer_get_time() < deadline) vTaskDelay(pdMS_TO_TICKS(20));
    if (stage.load() != Stage::Ready) {
        Stage expected = Stage::Requested;
        if (stage.compare_exchange_strong(expected, Stage::Idle) || expected == Stage::Rejected) {
            stage.store(Stage::Idle);
            return reply(request, "409 Conflict", "{\"error\":\"Stop any acquisition or calibration before updating\"}");
        }
    }
    if (!writeImage(request, target, digest)) {
        stage.store(Stage::Failed);
        return reply(request, "400 Bad Request", "{\"error\":\"Firmware transfer or integrity check failed\"}");
    }
    const auto sent = reply(request, "200 OK", "{\"status\":\"accepted\"}");
    stage.store(Stage::Complete);
    return sent;
}

void startServer() {
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = otaPort;
    config.stack_size = 8192;
    config.recv_wait_timeout = 5;
    config.send_wait_timeout = 5;
    config.lru_purge_enable = true;
    if (httpd_start(&server, &config) != ESP_OK) return;
    serverBootId = esp_random();
    httpd_uri_t route{};
    route.uri = "/ota";
    route.method = HTTP_GET;
    route.handler = challenge;
    httpd_register_uri_handler(server, &route);
    route.method = HTTP_POST;
    route.handler = upload;
    httpd_register_uri_handler(server, &route);
}
}

bool configureOtaKey(const char *hex) {
    uint8_t key[32]{};
    if (hex[0] && !decode(hex, key, sizeof(key))) return false;
    portENTER_CRITICAL(&keyLock);
    memcpy(otaKey, key, sizeof(otaKey));
    keyConfigured = hex[0] != 0;
    portEXIT_CRITICAL(&keyLock);
    return true;
}

bool otaKeyConfigured() {
    portENTER_CRITICAL(&keyLock);
    const bool configured = keyConfigured;
    portEXIT_CRITICAL(&keyLock);
    return configured;
}

void serviceOta(bool (*prepare)(), void (*finishFailed)()) {
    static uint32_t lastStart = 0;
    static int64_t rebootAt = 0;
    if (!server && millis() - lastStart >= 1000 && otaKeyConfigured() && WiFi.status() == WL_CONNECTED) {
        lastStart = millis();
        startServer();
    }
    switch (stage.load()) {
        case Stage::Requested: {
            const bool ready = prepare();
            auto requested = Stage::Requested;
            if (!stage.compare_exchange_strong(requested, ready ? Stage::Ready : Stage::Rejected) && ready)
                finishFailed();
            break;
        }
        case Stage::Failed:
            finishFailed();
            stage.store(Stage::Idle);
            break;
        case Stage::Complete:
            if (!rebootAt) rebootAt = esp_timer_get_time() + 300000;
            if (esp_timer_get_time() >= rebootAt) esp_restart();
            break;
        default:
            break;
    }
}
}
