#pragma once

namespace bench {
void setupController();
void serviceController();
void stopController();
void beginNetworkUpdate();
void cancelNetworkUpdate();
float currentTemperature();
float effectiveSetpoint();
bool setRemoteSetpoint(float celsius);
}
