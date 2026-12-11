#pragma once
#include <stdint.h>

namespace temperature {
struct Settings {
    float setpoint = 30.0f;
    float kp = 3.0f;
    float ki = 0.15f;
    float kd = 0.0f;
    float r25 = 15000.0f;
    float beta = 3920.0f;
    float maxTemperature = 40.0f;
    uint8_t enabled = 1;
};

constexpr float minimumSetpoint = 5.0f;
constexpr float minimumTemperatureLimit = 10.0f;
constexpr float maximumTemperatureLimit = 40.0f;
constexpr float setpointMargin = 1.0f;
constexpr float minimumR25 = 1000.0f;
constexpr float maximumR25 = 100000.0f;
}
