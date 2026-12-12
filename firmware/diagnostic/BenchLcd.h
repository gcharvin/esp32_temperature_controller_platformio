#pragma once
#include <Arduino.h>
#include <Wire.h>

namespace bench {
class BenchLcd {
public:
    uint8_t address() const { return address_; }
    bool backlight() const { return backlight_; }
    void invalidate() { address_ = 0; }

    bool begin() {
        address_ = responds(0x27) ? 0x27 : responds(0x3f) ? 0x3f : 0;
        if (!address_) return false;
        delay(50);
        if (!nibble(0x30, false)) return false;
        delay(5);
        if (!nibble(0x30, false)) return false;
        delay(1);
        if (!nibble(0x30, false) || !nibble(0x20, false) ||
            !byte(0x28) || !byte(0x0c) || !byte(0x01)) return false;
        delay(2);
        return byte(0x06);
    }

    void setBacklight(bool on) {
        backlight_ = on;
        if (address_) write(on ? 8 : 0);
    }

    bool defineGlyph(uint8_t slot, const uint8_t (&rows)[8]) {
        if (!byte(0x40 | ((slot & 7) << 3))) return false;
        for (const uint8_t row : rows) {
            if (!byte(row, true)) return false;
        }
        return true;
    }

    void line(uint8_t row, const String &text) {
        constexpr uint8_t offsets[] = {0x00, 0x40, 0x14, 0x54};
        if (!byte(0x80 | offsets[row])) return;
        for (uint8_t i = 0; i < 20; ++i) {
            if (!byte(i < text.length() ? text[i] : ' ', true)) return;
        }
    }

private:
    uint8_t address_ = 0;
    bool backlight_ = true;

    static bool responds(uint8_t address) {
        Wire.beginTransmission(address);
        return Wire.endTransmission() == 0;
    }

    bool write(uint8_t value) {
        if (!address_) return false;
        Wire.beginTransmission(address_);
        Wire.write(value);
        if (Wire.endTransmission() == 0) return true;
        invalidate();
        return false;
    }

    bool nibble(uint8_t upper, bool data) {
        // Freenove PCF8574: P0 RS, P1 RW, P2 E, P3 backlight, P4..7 data.
        const uint8_t value = (upper & 0xf0) | (data ? 1 : 0) | (backlight_ ? 8 : 0);
        if (!write(value) || !write(value | 4)) return false;
        delayMicroseconds(1);
        if (!write(value)) return false;
        delayMicroseconds(40);
        return true;
    }

    bool byte(uint8_t value, bool data = false) {
        return nibble(value, data) && nibble(uint8_t(value << 4), data);
    }
};
}
