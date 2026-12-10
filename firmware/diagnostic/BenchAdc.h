#pragma once
#include <Wire.h>
#include "BenchPolicy.h"

namespace bench {
constexpr uint8_t adsAddress = 0x49;
constexpr uint32_t adcConversionMs = 12;

inline bool writeRegister(uint8_t address, uint8_t reg, uint16_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(uint8_t(value >> 8));
    Wire.write(uint8_t(value));
    return Wire.endTransmission() == 0;
}

inline bool readRegister(uint8_t address, uint8_t reg, uint16_t &value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(address, uint8_t(2)) != 2) return false;
    value = uint16_t(Wire.read()) << 8;
    value |= uint8_t(Wire.read());
    return true;
}

// ADS1115 AIN0/GND, ±4.096 V, single shot, 128 SPS, comparator disabled.
constexpr uint16_t adcConfig = 0x4383;
constexpr uint16_t adcReadyBit = 0x8000;

inline bool startAdc() {
    return writeRegister(adsAddress, 1, adcConfig | adcReadyBit);
}

inline bool readAdc(uint16_t &raw) {
    uint16_t config = 0;
    return readRegister(adsAddress, 1, config) &&
           config == (adcConfig | adcReadyBit) && readRegister(adsAddress, 0, raw);
}

constexpr float adcMillivolts(uint16_t raw) {
    return signedAdc(raw) * 0.125f;
}
}
