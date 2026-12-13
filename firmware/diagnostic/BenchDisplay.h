#pragma once
#include "BenchHeat.h"
#include "BenchLcd.h"
#include "BenchNetwork.h"
#include "BenchPolicy.h"

namespace bench {
class BenchDisplay {
public:
    void begin() {
        pinMode(encoderA, INPUT_PULLUP);
        pinMode(encoderB, INPUT_PULLUP);
        pinMode(encoderButton, INPUT_PULLUP);
        previousEncoder_ = encoderState();
        attachInterruptArg(encoderA, encoderEdge, this, CHANGE);
        attachInterruptArg(encoderB, encoderEdge, this, CHANGE);
        buttonChangedAt_ = millis();
    }

    HeatCommand update(uint32_t now, const HeatStatus &heat, temperature::Settings &settings,
                       NetworkSettings &network, bool backlight) {
        HeatCommand command = HeatCommand::None;
        const int steps = readSteps();
        const bool raw = digitalRead(encoderButton) == LOW;
        if (raw != rawPressed_) {
            rawPressed_ = raw;
            buttonChangedAt_ = now;
        }
        if (raw != pressed_ && uint32_t(now - buttonChangedAt_) >= debounceMs) {
            pressed_ = raw;
            if (pressed_) {
                pressedAt_ = now;
                usedPress_ = false;
            } else {
                if (!usedPress_ && uint32_t(now - pressedAt_) < holdMs) {
                    command = click(settings, network, heat, backlight);
                }
                usedPress_ = false;
            }
        }

        if (pressed_ && raw && !usedPress_ && uint32_t(now - pressedAt_) >= holdMs) {
            usedPress_ = true;
            if (page() == Page::Home) enter(Page::Main);
            else back();
        }
        if (steps && !raw && !pressed_) {
            rotate(steps, settings);
            notice_ = nullptr;
            dirty_ = true;
        }
        return command;
    }

    bool takeControlChange() {
        const bool changed = controlChanged_;
        controlChanged_ = false;
        return changed;
    }

    bool takeBacklightChange(bool &enabled) {
        if (pendingBacklight_ < 0) return false;
        enabled = pendingBacklight_ == 1;
        pendingBacklight_ = -1;
        return true;
    }

    void setBacklight(bool enabled) { lcd_.setBacklight(enabled); }

    bool showFlashing() {
        lcd_.setBacklight(true);
        return showSystemPage("Flashing...", "Don't turn off", "the device", "");
    }

    bool showSystemPage(const String &first, const String &second,
                        const String &third, const String &fourth) {
        if (!ensureLcd()) return false;
        lcd_.line(0, first);
        lcd_.line(1, second);
        lcd_.line(2, third);
        lcd_.line(3, fourth);
        for (auto &row : shownRows_) row.remove(0);
        dirty_ = true;
        return lcd_.address() != 0;
    }

    void resumeAfterFlash(bool backlight) {
        lcd_.invalidate();
        lcd_.setBacklight(backlight);
        dirty_ = true;
    }

    bool takeRestoreGains() {
        const bool requested = restoreGains_;
        restoreGains_ = false;
        return requested;
    }

    void showNotice(const char *text) {
        notice_ = text;
        dirty_ = true;
    }

    bool takeNetworkChange() {
        const bool changed = networkChanged_;
        networkChanged_ = false;
        return changed;
    }

    void render(uint32_t now, const HeatStatus &heat, const temperature::Settings &settings,
                const NetworkStatus &network, float ambientC, bool storageFault, const char *networkNotice) {
        const bool adcReachable = heat.probe != ProbeState::Unavailable;
        if (adcWasReachable_ && !adcReachable) lcd_.invalidate();
        adcWasReachable_ = adcReachable;
        const bool pidActive = heat.running && !heat.trialActive;
        const bool animate = pidActive && (page() == Page::Home || page() == Page::Setpoint);
        const auto refreshMs = animate || page() == Page::Setpoint ? spinnerMs : 1000U;
        if (!dirty_ && heat.message == displayedMessage_ &&
            uint32_t(now - displayedAt_) < refreshMs) return;
        displayedAt_ = now;
        displayedMessage_ = heat.message;
        dirty_ = false;
        if (!ensureLcd()) return;

        switch (page()) {
            case Page::Home:
            case Page::Setpoint: {
                const bool editing = page() == Page::Setpoint;
                const bool blinkOff = editing && (now / 500) % 2;
                const String shownSet = temperatureText(editing ? draft_ : settings.setpoint);
                String set = shownSet;
                if (blinkOff) {
                    for (unsigned i = 0; i < set.length(); ++i) set.setCharAt(i, ' ');
                }
                String link = network.pcLinked ? "USB / PC" : network.labLinked ? "Lab Assistant" :
                              network.wifiConnected || network.apHasClients ? "Conn: WiFi" : "Conn: USB";
                while (link.length() < 15) link += ' ';
                writeLine(0, link + (network.clock.length() ? network.clock : String("--:--")));
                writeLine(1, "Set:" + set + " T:" +
                             (heat.probe == ProbeState::Valid ? temperatureText(heat.celsius) : String("--")));
                String pwm = "PWM: " + String(heat.requestedPercent, 1) + "%";
                if (animate) {
                    constexpr char spinner[] = {'-', char(backslashSlot), '|', '/'};
                    pwm += ' ';
                    pwm += spinner[(now / spinnerMs) % sizeof(spinner)];
                }
                writeLine(2, pwm);
                writeLine(3, homeStatus(heat, network.programRunning, storageFault));
                break;
            }
            case Page::Edit:
                writeLine(0, label(editing_));
                writeLine(1, editValue());
                writeLine(2, notice_ ? notice_ : "Turn to adjust");
                writeLine(3, "Click OK / Hold Back");
                break;
            case Page::Text:
                renderText();
                break;
            case Page::Info:
                writeLine(0, "> Back / Turn STA/AP");
                writeLine(1, showApInfo_ ? "AP information" : "WiFi information");
                writeLine(2, String("IP: ") +
                             (showApInfo_ ? network.apStarted ? network.apIp : String("--")
                                          : network.wifiConnected ? network.staIp : String("--")));
                writeLine(3, showApInfo_ ? network.apMac : network.staMac);
                break;
            case Page::Diagnostics:
                writeLine(0, "> Back");
                writeLine(1, probeLine(heat));
                writeLine(2, storageFault ? "Control save failed" : heat.message);
                writeLine(3, isfinite(ambientC) ? "Load ? TMP " + temperatureText(ambientC) : "Load: not verified");
                break;
            default:
                renderMenu(heat, settings, networkNotice);
                break;
        }
    }

private:
    enum class Page { Home, Setpoint, Main, Control, Calibration, Network, Station, AccessPoint, Serial, Info, Diagnostics, Edit, Text };
    enum class Item {
        Setpoint, Kp, Ki, Kd, R25, MaxTemperature,
        Back, HeatToggle, Control, Calibration, Network, Diagnostics, HeatEnable,
        Station, AccessPoint, Info, Mqtt, Serial, Ssid, Password, ApEnabled, ApSsid, ApPassword,
        ApChannel, Baud, Frame, AutoTune, RestoreGains, Backlight
    };
    struct Field {
        float temperature::Settings::*value;
        float step, minimum, maximum, scale;
        unsigned int decimals;
        const char *unit;
    };
    struct Menu { const char *title; const Item *items; int count; };
    struct Frame { Page page = Page::Home; int selected = 0; int top = 0; };

    static constexpr Field fields_[] = {
        {&temperature::Settings::setpoint, 0.5f, temperature::minimumSetpoint,
         temperature::maximumTemperatureLimit - temperature::setpointMargin, 1, 1, " C"},
        {&temperature::Settings::kp, 0.1f, 0, 20, 1, 1, ""},
        {&temperature::Settings::ki, 0.001f, 0, 2, 1, 3, ""},
        {&temperature::Settings::kd, 0.05f, 0, 10, 1, 2, ""},
        {&temperature::Settings::r25, 100, temperature::minimumR25,
         temperature::maximumR25, 1000, 1, " kOhm"},
        {&temperature::Settings::maxTemperature, 0.5f, temperature::minimumTemperatureLimit,
         temperature::maximumTemperatureLimit, 1, 1, " C"},
    };
    static_assert(sizeof(fields_) / sizeof(fields_[0]) == static_cast<int>(Item::Back),
                  "Each control field needs an editor");

    static constexpr int visibleRows = 3;
    static constexpr uint32_t debounceMs = 30, holdMs = 800;
    static constexpr uint32_t spinnerMs = 250;
    static constexpr uint8_t backslashSlot = 1;

    BenchLcd lcd_;
    String shownRows_[4];
    Frame frames_[5];
    int depth_ = 0;
    Item editing_ = Item::Setpoint;
    float draft_ = 0;
    int option_ = 0;
    int8_t pendingBacklight_ = -1;
    char draftText_[64]{};
    size_t cursor_ = 0, textLimit_ = 0;
    int character_ = 0;
    const char *notice_ = nullptr;
    bool controlChanged_ = false, networkChanged_ = false, showApInfo_ = false, restoreGains_ = false;
    bool dirty_ = true, adcWasReachable_ = false;
    bool rawPressed_ = true, pressed_ = true, usedPress_ = true;
    uint32_t buttonChangedAt_ = 0, pressedAt_ = 0, displayedAt_ = 0;
    const char *displayedMessage_ = nullptr;
    portMUX_TYPE encoderLock_ = portMUX_INITIALIZER_UNLOCKED;
    uint8_t previousEncoder_ = 0;
    int edges_ = 0;

    bool ensureLcd() {
        if (lcd_.address()) return true;
        for (auto &row : shownRows_) row.remove(0);
        constexpr uint8_t backslashGlyph[8] = {0, 0x10, 0x08, 0x04, 0x02, 0x01, 0, 0};
        return lcd_.begin() && lcd_.defineGlyph(backslashSlot, backslashGlyph);
    }

    void writeLine(uint8_t row, const String &value) {
        String text = value.substring(0, 20);
        while (text.length() < 20) text += ' ';
        if (shownRows_[row] == text) return;
        lcd_.line(row, text);
        if (lcd_.address()) shownRows_[row] = text;
    }

    Page page() const { return frames_[depth_].page; }
    static int index(Item item) { return static_cast<int>(item); }
    static String temperatureText(float value) { return String(value, 1) + char(0xdf) + "C"; }

    static const char *label(Item item) {
        static constexpr const char *labels[] = {
            "Set temperature", "Kp", "Ki", "Kd", "NTC R25", "Max temperature",
            "Back", "Start PID", "Control parameters", "PID calibration", "Network parameters",
            "Diagnostics", "Heating enable", "WiFi station", "Access point", "Information",
            "MQTT enable", "Serial parameters", "SSID", "Password", "AP enable", "AP SSID",
            "AP password", "AP channel", "Baud rate", "Framing", "Run heat trial", "Restore PID gains", "Backlight",
        };
        return labels[index(item)];
    }

    static const char *probeFault(ProbeState probe) {
        switch (probe) {
            case ProbeState::Open: return "NTC disconnected";
            case ProbeState::Shorted: return "NTC short circuit";
            case ProbeState::Invalid: return "NTC out of range";
            case ProbeState::Unavailable: return "B offline: check 24V";
            case ProbeState::Valid: break;
        }
        return nullptr;
    }

    static String probeLine(const HeatStatus &heat) {
        if (const char *fault = probeFault(heat.probe)) return fault;
        return "NTC " + temperatureText(heat.celsius);
    }

    static const char *homeStatus(const HeatStatus &heat, bool programRunning, bool storageFault) {
        if (const char *fault = probeFault(heat.probe)) return fault;
        if (storageFault) return "Control save failed";
        if (heat.trialActive) return heat.message;
        if (!heat.running) {
            return strcmp(heat.message, "Stopped") == 0 ? "PID stopped" : heat.message;
        }
        return programRunning ? "Program running..." : "";
    }

    Menu menu() const {
        static constexpr Item main[] = {
            Item::Back, Item::Backlight, Item::Control, Item::Network, Item::Calibration, Item::HeatToggle, Item::Diagnostics,
        };
        static constexpr Item control[] = {
            Item::Back, Item::HeatEnable, Item::Kp, Item::Ki, Item::Kd, Item::R25, Item::MaxTemperature,
        };
        static constexpr Item calibration[] = {Item::Back, Item::AutoTune, Item::RestoreGains};
        static constexpr Item network[] = {
            Item::Back, Item::Info,
#ifndef BENCH_ESPHOME
            Item::Station, Item::AccessPoint, Item::Mqtt, Item::Serial,
#endif
        };
        static constexpr Item station[] = {Item::Back, Item::Ssid, Item::Password};
        static constexpr Item ap[] = {
            Item::Back, Item::ApEnabled, Item::ApSsid, Item::ApPassword, Item::ApChannel,
        };
        static constexpr Item serial[] = {Item::Back, Item::Baud, Item::Frame};
        switch (page()) {
            case Page::Control: return {"Control parameters", control, sizeof(control) / sizeof(*control)};
            case Page::Calibration: return {"PID calibration", calibration, sizeof(calibration) / sizeof(*calibration)};
            case Page::Network: return {"Network parameters", network, sizeof(network) / sizeof(*network)};
            case Page::Station: return {"WiFi station", station, sizeof(station) / sizeof(*station)};
            case Page::AccessPoint: return {"Access point", ap, sizeof(ap) / sizeof(*ap)};
            case Page::Serial: return {"Serial parameters", serial, sizeof(serial) / sizeof(*serial)};
            default: return {"Menu", main, sizeof(main) / sizeof(*main)};
        }
    }

    void renderMenu(const HeatStatus &heat, const temperature::Settings &settings, const char *networkNotice) {
        const Menu list = menu();
        const Frame &frame = frames_[depth_];
        const char *title = list.title;
        if (page() == Page::Calibration && heat.trialMessage) title = heat.trialMessage;
        else if (page() == Page::Network && networkNotice) title = networkNotice;
        writeLine(0, notice_ ? notice_ : title);
        for (int row = 0; row < visibleRows; ++row) {
            const int item = frame.top + row;
            if (item >= list.count) {
                writeLine(row + 1, "");
                continue;
            }
            const Item entry = list.items[item];
            const char *name = label(entry);
            if (entry == Item::HeatToggle) {
                name = heat.trialActive ? "Cancel trial" : !settings.enabled ? "PID disabled" :
                       heat.running ? "Stop PID" : "Start PID";
            } else if (entry == Item::AutoTune && heat.trialActive) {
                name = "Cancel trial";
            }
            // One cursor column leaves all 18 characters of "Network parameters".
            writeLine(row + 1, String(item == frame.selected ? ">" : " ") + name);
        }
    }

    static uint8_t encoderState() {
        return (digitalRead(encoderA) << 1) | digitalRead(encoderB);
    }

    static void encoderEdge(void *argument) {
        auto &display = *static_cast<BenchDisplay *>(argument);
        static constexpr int8_t transitions[] = {0,-1,1,0,1,0,0,-1,-1,0,0,1,0,1,-1,0};
        portENTER_CRITICAL_ISR(&display.encoderLock_);
        const uint8_t state = encoderState();
        display.edges_ += transitions[(display.previousEncoder_ << 2) | state];
        display.previousEncoder_ = state;
        portEXIT_CRITICAL_ISR(&display.encoderLock_);
    }

    int readSteps() {
        portENTER_CRITICAL(&encoderLock_);
        const int steps = edges_ / 4;
        edges_ %= 4;
        portEXIT_CRITICAL(&encoderLock_);
        return steps;
    }

    void enter(Page next) {
        if (depth_ >= int(sizeof(frames_) / sizeof(*frames_)) - 1) return;
        frames_[++depth_] = Frame{};
        frames_[depth_].page = next;
        notice_ = nullptr;
        dirty_ = true;
    }

    void back() {
        if (page() == Page::Text) memset(draftText_, 0, sizeof(draftText_));
        if (depth_) --depth_;
        notice_ = nullptr;
        dirty_ = true;
    }

    static bool isPassword(Item item) {
        return item == Item::Password || item == Item::ApPassword;
    }

    static char *textField(Item item, NetworkSettings &settings) {
        switch (item) {
            case Item::Ssid: return settings.ssid;
            case Item::Password: return settings.password;
            case Item::ApSsid: return settings.apSsid;
            case Item::ApPassword: return settings.apPassword;
            default: return nullptr;
        }
    }

    void selectCharacter() {
        const unsigned char value = draftText_[cursor_];
        character_ = value >= 32 && value <= 126 ? value - 31 : 0;
    }

    void renderText() {
        const size_t first = cursor_ > 14 ? cursor_ - 14 : 0;
        String preview;
        for (size_t i = first; i < cursor_; ++i) {
            preview += isPassword(editing_) ? '*' : draftText_[i];
        }
        preview += '[';
        preview += character_ ? char(character_ + 31) : '_';
        preview += ']';
        writeLine(0, label(editing_));
        writeLine(1, preview);
        writeLine(2, notice_ ? notice_ : character_ ? "Click: next char" : "Click: save here");
        writeLine(3, "Hold: cancel");
    }

    void edit(Item item, const temperature::Settings &settings, NetworkSettings &network) {
        editing_ = item;
        if (const char *text = textField(item, network)) {
            strncpy(draftText_, text, sizeof(draftText_) - 1);
            draftText_[sizeof(draftText_) - 1] = 0;
            textLimit_ = isPassword(item) ? 63 : 32;
            cursor_ = 0;
            selectCharacter();
            enter(Page::Text);
            return;
        }
        if (index(item) < index(Item::Back)) {
            draft_ = settings.*(fields_[index(item)].value);
        } else {
            switch (item) {
                case Item::HeatEnable: option_ = settings.enabled; break;
                case Item::Mqtt: option_ = network.mqttEnabled; break;
                case Item::ApEnabled: option_ = network.apEnabled; break;
                case Item::ApChannel: option_ = network.apChannel; break;
                case Item::Frame: option_ = network.framing; break;
                case Item::Baud:
                    for (int i = 0; i < serialRateCount; ++i) {
                        if (serialRates[i] == network.baud) option_ = i;
                    }
                    break;
                default: return;
            }
        }
        enter(item == Item::Setpoint ? Page::Setpoint : Page::Edit);
    }

    String editValue() const {
        if (index(editing_) < index(Item::Back)) {
            const Field &field = fields_[index(editing_)];
            return String(draft_ / field.scale, field.decimals) + field.unit;
        }
        switch (editing_) {
            case Item::ApChannel: return String(option_);
            case Item::Frame: return serialFrames[option_];
            case Item::Baud: return String(serialRates[option_]);
            default: return option_ ? "ON" : "OFF";
        }
    }

    void saveValue(temperature::Settings &settings, NetworkSettings &network) {
        if (index(editing_) < index(Item::Back)) {
            float &value = settings.*(fields_[index(editing_)].value);
            controlChanged_ = value != draft_;
            value = draft_;
            if (editing_ == Item::MaxTemperature) {
                settings.setpoint = min(settings.setpoint, settings.maxTemperature - temperature::setpointMargin);
            }
        } else {
            switch (editing_) {
                case Item::HeatEnable:
                    controlChanged_ = settings.enabled != option_;
                    settings.enabled = option_;
                    break;
                case Item::ApEnabled:
                    networkChanged_ = network.apEnabled != option_;
                    network.apEnabled = option_;
                    break;
                case Item::Mqtt:
                    networkChanged_ = network.mqttEnabled != option_;
                    network.mqttEnabled = option_;
                    break;
                case Item::ApChannel:
                    networkChanged_ = network.apChannel != option_;
                    network.apChannel = option_;
                    break;
                case Item::Baud:
                    networkChanged_ = network.baud != serialRates[option_];
                    network.baud = serialRates[option_];
                    break;
                case Item::Frame:
                    networkChanged_ = network.framing != option_;
                    network.framing = option_;
                    break;
                default: break;
            }
        }
        back();
    }

    void saveCharacter(NetworkSettings &network) {
        if (character_ && cursor_ < textLimit_) {
            draftText_[cursor_++] = char(character_ + 31);
            selectCharacter();
            return;
        }
        draftText_[cursor_] = 0;
        if (editing_ == Item::ApPassword && cursor_ && cursor_ < 8) {
            notice_ = "Use 8+ characters";
            return;
        }
        char *destination = textField(editing_, network);
        networkChanged_ = strcmp(destination, draftText_) != 0;
        strcpy(destination, draftText_);
        memset(draftText_, 0, sizeof(draftText_));
        back();
    }

    HeatCommand click(temperature::Settings &settings, NetworkSettings &network, const HeatStatus &heat, bool backlight) {
        dirty_ = true;
        const bool running = heat.running;
        switch (page()) {
            case Page::Home: edit(Item::Setpoint, settings, network); return HeatCommand::None;
            case Page::Setpoint: saveValue(settings, network); return HeatCommand::None;
            case Page::Edit:
                if (editing_ == Item::Backlight) {
                    pendingBacklight_ = option_;
                    back();
                } else if (running && index(editing_) < index(Item::Back)) notice_ = "Stop PID to edit";
                else saveValue(settings, network);
                return HeatCommand::None;
            case Page::Text: saveCharacter(network); return HeatCommand::None;
            case Page::Info:
            case Page::Diagnostics: back(); return HeatCommand::None;
            default: break;
        }

        const Item item = menu().items[frames_[depth_].selected];
        switch (item) {
            case Item::Back: back(); break;
            case Item::Backlight:
                editing_ = item;
                option_ = backlight;
                enter(Page::Edit);
                break;
            case Item::HeatToggle:
                if (!settings.enabled) break;
                back();
                return running ? HeatCommand::Stop : HeatCommand::Start;
            case Item::Control: enter(Page::Control); break;
            case Item::Calibration: enter(Page::Calibration); break;
            case Item::Network: enter(Page::Network); break;
            case Item::Diagnostics: enter(Page::Diagnostics); break;
            case Item::Station: enter(Page::Station); break;
            case Item::AccessPoint: enter(Page::AccessPoint); break;
            case Item::Serial: enter(Page::Serial); break;
            case Item::Info: showApInfo_ = false; enter(Page::Info); break;
            case Item::AutoTune:
                notice_ = nullptr;
                if (heat.trialActive) return HeatCommand::Stop;
                if (running) {
                    notice_ = "Stop PID for trial";
                    break;
                }
                if (settings.enabled) return HeatCommand::Trial;
                notice_ = "Heating disabled";
                break;
            case Item::RestoreGains:
                if (running) notice_ = "Stop PID to restore";
                else restoreGains_ = true;
                break;
            default:
                if (running && index(item) < index(Item::Back)) notice_ = "Stop PID to edit";
                else edit(item, settings, network);
                break;
        }
        return HeatCommand::None;
    }

    void rotate(int steps, const temperature::Settings &settings) {
        switch (page()) {
            case Page::Home:
            case Page::Diagnostics: return;
            case Page::Info: showApInfo_ = steps > 0; return;
            case Page::Text:
                if (cursor_ < textLimit_) character_ = ((character_ + steps) % 96 + 96) % 96;
                else character_ = 0;
                return;
            case Page::Setpoint:
            case Page::Edit:
                if (index(editing_) < index(Item::Back)) {
                    const Field &field = fields_[index(editing_)];
                    const float upper = editing_ == Item::Setpoint
                                      ? settings.maxTemperature - temperature::setpointMargin : field.maximum;
                    draft_ = constrain((roundf(draft_ / field.step) + steps) * field.step, field.minimum, upper);
                } else {
                    switch (editing_) {
                        case Item::ApChannel: option_ = constrain(option_ + steps, 1, 11); break;
                        case Item::Baud: option_ = constrain(option_ + steps, 0, serialRateCount - 1); break;
                        case Item::Frame: option_ = constrain(option_ + steps, 0, serialFrameCount - 1); break;
                        default: option_ = steps > 0; break;
                    }
                }
                return;
            default:
                Frame &frame = frames_[depth_];
                frame.selected = constrain(frame.selected + steps, 0, menu().count - 1);
                frame.top = constrain(frame.top, max(0, frame.selected - visibleRows + 1), frame.selected);
                return;
        }
    }
};
}
