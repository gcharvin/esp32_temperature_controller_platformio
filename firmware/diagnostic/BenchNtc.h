#pragma once
#include <math.h>

namespace bench {
inline float ntcCelsius(float millivolts) {
    constexpr float excitationMv = 3300.0f;
    constexpr float referenceK = 298.15f;
    constexpr float betaK = 3920.0f;
    constexpr float pullDownOhms = 8450.0f;
    constexpr float referenceOhms = 15000.0f;

    // Reject voltages consistent with an open or shorted NTC.
    if (!isfinite(millivolts) || millivolts <= 10.0f || millivolts >= excitationMv - 100.0f) {
        return NAN;
    }
    const float resistance = pullDownOhms * (excitationMv / millivolts - 1.0f);
    return 1.0f / (1.0f / referenceK + logf(resistance / referenceOhms) / betaK) - 273.15f;
}
}
