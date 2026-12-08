//一级本体
#pragma once

#include <Arduino.h>

#include "BoatHardwareConfig.h"
#include "Ir2181Motor.h"
#include "QuadratureEncoder.h"
#include "SpeedController.h"

namespace boat {

class MotorDrive {
public:
    bool begin() {
        encoders_[0].begin(kM1EncoderPins.a, kM1EncoderPins.b);
        encoders_[1].begin(kM2EncoderPins.a, kM2EncoderPins.b);

        const bool m1 = motors_[0].begin(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B,
                                         MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM1A, MCPWM1B, kM1Pins);
        const bool m2 = motors_[1].begin(MCPWM_UNIT_1, MCPWM_TIMER_0, MCPWM0A, MCPWM0B,
                                         MCPWM_UNIT_1, MCPWM_TIMER_1, MCPWM1A, MCPWM1B, kM2Pins);

        lastMicros_ = micros();
        ready_ = m1 && m2;
        return ready_;
    }

    bool setTargetRpm(float m1Rpm, float m2Rpm) {
        if (!ready_) return false;
        targets_[0] = constrain(m1Rpm, -kMaxWheelRpm, kMaxWheelRpm);
        targets_[1] = constrain(m2Rpm, -kMaxWheelRpm, kMaxWheelRpm);
        return true;
    }

    void stop() {
        targets_[0] = 0.0f;
        targets_[1] = 0.0f;
        outputs_[0] = 0;
        outputs_[1] = 0;
        motors_[0].setOutput(0);
        motors_[1].setOutput(0);
        pids_[0].reset();
        pids_[1].reset();
    }

    void update() {
        if (!ready_) return;

        const uint32_t nowMicros = micros();
        const float dtSeconds = (nowMicros - lastMicros_) / 1000000.0f;
        if (dtSeconds <= 0.0f) return;
        lastMicros_ = nowMicros;

        for (int i = 0; i < 2; ++i) {
            const int32_t delta = encoders_[i].takeDelta();
            const float turns = static_cast<float>(delta) /
                                (kEncoderPulsesPerRev * 4.0f * kGearRatio);
            measured_[i] = turns * 60.0f / dtSeconds;

            const float command = pids_[i].update(targets_[i], measured_[i], dtSeconds);
            outputs_[i] = static_cast<int>(command);
            motors_[i].setOutput(outputs_[i]);
        }
    }

    float measuredRpm(int index) const { return measured_[index]; }
    int outputPermille(int index) const { return outputs_[index]; }
    bool ready() const { return ready_; }

private:
    Ir2181Motor motors_[2];
    QuadratureEncoder encoders_[2];
    SpeedController pids_[2] = {
        SpeedController(PidGains{2.5f, 1.2f, 0.0f}, static_cast<float>(kMaxCommand)),
        SpeedController(PidGains{2.5f, 1.2f, 0.0f}, static_cast<float>(kMaxCommand)),
    };

    float targets_[2] = {0.0f, 0.0f};
    float measured_[2] = {0.0f, 0.0f};
    int outputs_[2] = {0, 0};
    uint32_t lastMicros_ = 0;
    bool ready_ = false;
};

}  // namespace boat