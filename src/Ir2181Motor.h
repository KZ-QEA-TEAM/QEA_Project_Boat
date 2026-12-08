// IR2181 输出
#pragma once

#include <Arduino.h>

#include "BoatHardwareConfig.h"
#include "driver/mcpwm.h"

namespace boat {

class HalfBridge {
public:
    bool begin(mcpwm_unit_t unit, mcpwm_timer_t timer, mcpwm_io_signals_t hinSignal,
               mcpwm_io_signals_t linSignal, const HalfBridgePins& pins) {
        unit_ = unit;
        timer_ = timer;

        if (mcpwm_gpio_init(unit_, hinSignal, pins.hin) != ESP_OK) return false;
        if (mcpwm_gpio_init(unit_, linSignal, pins.lin) != ESP_OK) return false;

        mcpwm_config_t config = {};
        config.frequency = kPwmFrequencyHz;
        config.cmpr_a = 50.0f;
        config.cmpr_b = 50.0f;
        config.duty_mode = MCPWM_DUTY_MODE_0;
        config.counter_mode = MCPWM_UP_COUNTER;

        if (mcpwm_init(unit_, timer_, &config) != ESP_OK) return false;
        return mcpwm_deadtime_enable(unit_, timer_, MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
                                     kDeadTime100ns, kDeadTime100ns) == ESP_OK;
    }

    bool setDutyPermille(int duty) {
        duty = constrain(duty, kMinDutyPermille, kMaxDutyPermille);
        return mcpwm_set_duty(unit_, timer_, MCPWM_GEN_A, duty / 10.0f) == ESP_OK;
    }

private:
    mcpwm_unit_t unit_ = MCPWM_UNIT_0;
    mcpwm_timer_t timer_ = MCPWM_TIMER_0;
};

class Ir2181Motor {
public:
    bool begin(mcpwm_unit_t unitA, mcpwm_timer_t timerA, mcpwm_io_signals_t hinA,
               mcpwm_io_signals_t linA, mcpwm_unit_t unitB, mcpwm_timer_t timerB,
               mcpwm_io_signals_t hinB, mcpwm_io_signals_t linB, const MotorPins& pins) {
        if (!halfA_.begin(unitA, timerA, hinA, linA, pins.a)) return false;
        if (!halfB_.begin(unitB, timerB, hinB, linB, pins.b)) return false;
        return setOutput(0);
    }

    bool setOutput(int x) {
        x = constrain(x, -kMaxCommand, kMaxCommand);
        const int dutyA = (kMaxCommand + x) / 2;
        const int dutyB = kMaxCommand - dutyA;
        if (!halfA_.setDutyPermille(dutyA)) return false;
        return halfB_.setDutyPermille(dutyB);
    }

private:
    HalfBridge halfA_;
    HalfBridge halfB_;
};

}  // namespace boat