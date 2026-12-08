//PID
#pragma once

#include <Arduino.h>

namespace boat {

struct PidGains {
    float kp;
    float ki;
    float kd;
};

class SpeedController {
public:
    SpeedController(PidGains gains, float outputLimit)
        : gains_(gains), outputLimit_(outputLimit) {}

    float update(float target, float measured, float dtSeconds) {
        if (dtSeconds <= 0.0f) {
            return lastOutput_;
        }

        const float error = target - measured;
        integral_ += error * dtSeconds;

        if (gains_.ki > 0.0f) {
            const float limit = outputLimit_ / gains_.ki;
            integral_ = constrain(integral_, -limit, limit);
        } else {
            integral_ = 0.0f;
        }

        const float derivative = (error - lastError_) / dtSeconds;
        lastError_ = error;

        float output = gains_.kp * error + gains_.ki * integral_ + gains_.kd * derivative;
        output = constrain(output, -outputLimit_, outputLimit_);
        lastOutput_ = output;
        return output;
    }

    void reset() {
        integral_ = 0.0f;
        lastError_ = 0.0f;
        lastOutput_ = 0.0f;
    }

private:
    PidGains gains_;
    float outputLimit_;
    float integral_ = 0.0f;
    float lastError_ = 0.0f;
    float lastOutput_ = 0.0f;
};

}  // namespace boat