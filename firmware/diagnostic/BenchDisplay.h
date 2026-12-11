#pragma once
#include "BenchHeat.h"
#include "BenchLcd.h"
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

    HeatCommand update(uint32_t now, bool running, temperature::Settings &settings) {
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
                    command = click(settings, running);
                }
                usedPress_ = false;
            }
        }

        if (pressed_ && raw && !usedPress_ && uint32_t(now - pressedAt_) >= holdMs) {
            usedPress_ = true;
            if (page_ == Page::Home) command = HeatCommand::Stop;
            else back();
        }

        if (steps && !raw && !pressed_) {
            rotate(steps, settings, running);
            editBlocked_ = false;
            dirty_ = true;
        }
        return command;
    }

    bool takeSettingsChanged() {
        const bool changed = settingsChanged_;
        settingsChanged_ = false;
        return changed;
    }

    void render(uint32_t now, const HeatStatus &heat, const temperature::Settings &settings,
                float ambientC, bool storageFault) {
        const bool adcReachable = heat.probe != ProbeState::Unavailable;
        if (adcWasReachable_ && !adcReachable) lcd_.invalidate();
        adcWasReachable_ = adcReachable;
        if (!dirty_ && heat.message == displayedMessage_ &&
            uint32_t(now - displayedAt_) < 1000) return;
        displayedAt_ = now;
        displayedMessage_ = heat.message;
        dirty_ = false;
        if (!lcd_.address() && !lcd_.begin()) return;

        if (page_ == Page::Home) {
            lcd_.line(0, probeLine(heat));
            lcd_.line(1, String(quickSetpoint_ && !heat.running ? ">C: " : " C: ") + String(settings.setpoint, 1) +
                             " PWM: " + String(heat.requestedPercent, 1) + "%");
            lcd_.line(2, isfinite(ambientC) ? "TMP117 " + String(ambientC, 1) + " C" : "TMP117 --");
            if (storageFault) {
                lcd_.line(3, "Erreur memoire");
            } else if (heat.probe == ProbeState::Valid && heat.celsius >= settings.maxTemperature) {
                lcd_.line(3, "ARRET: Tmax " + String(settings.maxTemperature, 1) + " C");
            } else if (heat.probe != ProbeState::Valid || strcmp(heat.message, "ARRET") == 0) {
                lcd_.line(3, quickSetpoint_ ? "ARRET Clic: consigne" : "ARRET Clic: menu");
            } else if (heat.running) {
                lcd_.line(3, "MARCHE Clic: menu");
            } else {
                lcd_.line(3, heat.message);
            }
        } else if (page_ == Page::Edit) {
            lcd_.line(0, label(editing_));
            if (editing_ == Item::HeatEnable) {
                lcd_.line(1, draftEnabled_ ? "ON" : "OFF");
            } else {
                const Field &field = fields_[index(editing_)];
                lcd_.line(1, String(draft_ / field.scale, field.decimals) + field.unit);
            }
            lcd_.line(2, parent_ == Page::Calibration && isfinite(heat.millivolts)
                             ? "ADC0 " + String(heat.millivolts, 1) + " mV" : "Tourner: modifier");
            lcd_.line(3, "Clic OK / Long ann.");
        } else if (page_ == Page::Diagnostics) {
            lcd_.line(0, "DIAGNOSTIC");
            lcd_.line(1, probeLine(heat));
            lcd_.line(2, "Charge: non verifiee");
            lcd_.line(3, "> Retour");
        } else {
            const Menu list = menu();
            lcd_.line(0, editBlocked_ ? "Arreter pour regler" : list.title);
            for (int row = 0; row < visibleRows; ++row) {
                const int item = top_ + row;
                if (item >= list.count) {
                    lcd_.line(row + 1, "");
                    continue;
                }
                const Item entry = list.items[item];
                const char *name = entry == Item::HeatToggle && !settings.enabled
                                       ? "PID: Enable OFF" : label(entry, heat.running);
                lcd_.line(row + 1, String(item == selected_ ? "> " : "  ") + name);
            }
        }
    }

private:
    enum class Page { Home, Menu, Parameters, Calibration, Diagnostics, Edit };
    enum class Item { Setpoint, Kp, Ki, Kd, R25, MaxTemperature, Beta, Parameters, Calibration, Diagnostics, Back, HeatToggle, HeatEnable };
    struct Field {
        float temperature::Settings::*value;
        float step, minimum, maximum, scale;
        unsigned int decimals;
        const char *unit;
    };
    struct Menu {
        const char *title;
        const Item *items;
        int count;
    };

    static constexpr Field fields_[] = {
        {&temperature::Settings::setpoint, 0.5f, temperature::minimumSetpoint,
         temperature::maximumTemperatureLimit - temperature::setpointMargin, 1, 1, " C"},
        {&temperature::Settings::kp, 0.1f, 0, 20, 1, 1, ""},
        {&temperature::Settings::ki, 0.01f, 0, 2, 1, 2, ""},
        {&temperature::Settings::kd, 0.05f, 0, 10, 1, 2, ""},
        {&temperature::Settings::r25, 100, temperature::minimumR25,
         temperature::maximumR25, 1000, 1, " kOhm"},
        {&temperature::Settings::maxTemperature, 0.5f, temperature::minimumTemperatureLimit,
         temperature::maximumTemperatureLimit, 1, 1, " C"},
        {&temperature::Settings::beta, 10, 2500, 5000, 1, 0, " K"},
    };
    static_assert(sizeof(fields_) / sizeof(fields_[0]) == static_cast<int>(Item::Parameters),
                  "Each editable menu item needs a field");

    static constexpr int visibleRows = 3;
    static constexpr uint32_t debounceMs = 30, holdMs = 800;

    BenchLcd lcd_;
    Page page_ = Page::Home;
    Page parent_ = Page::Home;
    Item editing_ = Item::Setpoint;
    float draft_ = 0;
    bool draftEnabled_ = false, settingsChanged_ = false;
    int selected_ = 0, top_ = 0;
    int menuSelection_ = 0;
    bool quickSetpoint_ = false, editBlocked_ = false;
    bool dirty_ = true, adcWasReachable_ = false;
    bool rawPressed_ = true, pressed_ = true, usedPress_ = true;
    uint32_t buttonChangedAt_ = 0, pressedAt_ = 0, displayedAt_ = 0;
    const char *displayedMessage_ = nullptr;
    portMUX_TYPE encoderLock_ = portMUX_INITIALIZER_UNLOCKED;
    uint8_t previousEncoder_ = 0;
    int edges_ = 0;

    static int index(Item item) { return static_cast<int>(item); }

    static const char *label(Item item, bool running = false) {
        if (item == Item::HeatToggle) return running ? "Arreter PID" : "Demarrer PID";
        if (item == Item::HeatEnable) return "Enable chauffe";
        static constexpr const char *labels[] = {
            "Consigne", "Kp", "Ki", "Kd", "NTC R25", "Temperature max", "NTC Beta",
            "Parametres", "Calibration NTC", "Diagnostic", "Retour",
        };
        return labels[index(item)];
    }

    static String probeLine(const HeatStatus &heat) {
        switch (heat.probe) {
            case ProbeState::Open: return "NTC debranchee";
            case ProbeState::Shorted: return "NTC court-circuit";
            case ProbeState::Invalid: return "NTC hors plage";
            case ProbeState::Valid: return "NTC " + String(heat.celsius, 2) + " C";
            case ProbeState::Unavailable: return "ADC B indisponible";
        }
        return "";
    }

    Menu menu() const {
        static constexpr Item main[] = {
            Item::HeatToggle, Item::Setpoint, Item::Parameters, Item::Calibration, Item::Diagnostics, Item::Back,
        };
        static constexpr Item parameters[] = {
            Item::HeatEnable, Item::Kp, Item::Ki, Item::Kd, Item::R25, Item::MaxTemperature, Item::Back,
        };
        static constexpr Item calibration[] = {Item::R25, Item::Beta, Item::Back};
        if (page_ == Page::Parameters) {
            return {"PARAMETRES", parameters, sizeof(parameters) / sizeof(*parameters)};
        }
        if (page_ == Page::Calibration) {
            return {"CALIBRATION NTC", calibration, sizeof(calibration) / sizeof(*calibration)};
        }
        return {"MENU", main, sizeof(main) / sizeof(*main)};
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

    void enter(Page page, int selection = 0) {
        page_ = page;
        editBlocked_ = false;
        selected_ = selection;
        top_ = max(0, selected_ - visibleRows + 1);
    }

    void edit(Item item, const temperature::Settings &settings) {
        editing_ = item;
        parent_ = page_;
        if (item == Item::HeatEnable) draftEnabled_ = settings.enabled == 1;
        else draft_ = settings.*(fields_[index(item)].value);
        page_ = Page::Edit;
    }

    void back() {
        if (page_ == Page::Edit) {
            page_ = parent_;
        } else if (page_ == Page::Menu) {
            quickSetpoint_ = false;
            enter(Page::Home);
        } else {
            enter(Page::Menu, menuSelection_);
        }
        dirty_ = true;
    }

    HeatCommand click(temperature::Settings &settings, bool running) {
        dirty_ = true;
        if (page_ == Page::Home) {
            if (quickSetpoint_ && !running) edit(Item::Setpoint, settings);
            else enter(Page::Menu);
            return HeatCommand::None;
        }
        if (page_ == Page::Edit) {
            if (editing_ == Item::HeatEnable) {
                settingsChanged_ = settings.enabled != draftEnabled_;
                settings.enabled = draftEnabled_;
            } else if (!running) {
                float &value = settings.*(fields_[index(editing_)].value);
                settingsChanged_ = value != draft_;
                value = draft_;
                if (editing_ == Item::MaxTemperature) {
                    settings.setpoint = min(settings.setpoint, settings.maxTemperature - temperature::setpointMargin);
                }
            }
            back();
            return HeatCommand::None;
        }
        if (page_ == Page::Diagnostics) {
            back();
            return HeatCommand::None;
        }

        const Item item = menu().items[selected_];
        switch (item) {
            case Item::HeatToggle:
                if (!settings.enabled) return HeatCommand::None;
                quickSetpoint_ = false;
                enter(Page::Home);
                return running ? HeatCommand::Stop : HeatCommand::Start;
            case Item::Back: back(); break;
            case Item::Parameters:
            case Item::Calibration:
            case Item::Diagnostics:
                menuSelection_ = selected_;
                enter(item == Item::Parameters ? Page::Parameters :
                      item == Item::Calibration ? Page::Calibration : Page::Diagnostics);
                break;
            default:
                if (running && item != Item::HeatEnable) editBlocked_ = true;
                else edit(item, settings);
                break;
        }
        return HeatCommand::None;
    }

    void rotate(int steps, const temperature::Settings &settings, bool running) {
        if (page_ == Page::Home) {
            quickSetpoint_ = !running && steps > 0;
        } else if (page_ == Page::Edit) {
            if (editing_ == Item::HeatEnable) {
                draftEnabled_ = steps > 0;
                return;
            }
            if (running) return;
            const Field &field = fields_[index(editing_)];
            const float maximum = editing_ == Item::Setpoint
                                      ? settings.maxTemperature - temperature::setpointMargin : field.maximum;
            const float units = roundf(draft_ / field.step) + steps;
            draft_ = constrain(units * field.step, field.minimum, maximum);
        } else if (page_ != Page::Diagnostics) {
            selected_ = constrain(selected_ + steps, 0, menu().count - 1);
            top_ = constrain(top_, max(0, selected_ - visibleRows + 1), selected_);
        }
    }
};
}
