#pragma once
#include <math.h>

namespace temperature {
constexpr float excitationMv = 3300.0f;
constexpr float openProbeMv = 10.0f;
constexpr float shortedProbeMv = excitationMv - 100.0f;

inline float ntcCelsius(float millivolts, float referenceOhms = 15000.0f,
                        float betaK = 3920.0f) {
    constexpr float referenceK = 298.15f;
    constexpr float pullDownOhms = 8450.0f;

    // Reject invalid settings and voltages consistent with an open or shorted NTC.
    if (!isfinite(referenceOhms) || referenceOhms <= 0.0f || !isfinite(millivolts) ||
        !isfinite(betaK) || betaK <= 0.0f ||
        millivolts <= openProbeMv || millivolts >= shortedProbeMv) {
        return NAN;
    }
    const float resistance = pullDownOhms * (excitationMv / millivolts - 1.0f);
    return 1.0f / (1.0f / referenceK + logf(resistance / referenceOhms) / betaK) - 273.15f;
}
}
