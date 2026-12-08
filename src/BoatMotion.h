//调用一级
#pragma once

#include <Arduino.h>

#include "BoatHardwareConfig.h"
#include "MotorDrive.h"

namespace boat {

enum class MotorPosition {
    M1OnLeft,
    M1OnRight,
};

struct MotorLayout {
    MotorPosition position;
    bool invertM1;
    bool invertM2;
};

class BoatMotion {
public:
    BoatMotion(MotorDrive& drive, MotorLayout layout) : drive_(drive), layout_(layout) {}

    bool drive(int forward, int turn) const {
        if (forward < -kMaxCommand || forward > kMaxCommand ||
            turn < -kMaxCommand || turn > kMaxCommand) {
            return false;
        }

        int left = forward + turn;
        int right = forward - turn;
        const int peak = max(abs(left), abs(right));
        if (peak > kMaxCommand) {
            left = left * kMaxCommand / peak;
            right = right * kMaxCommand / peak;
        }

        const bool m1OnLeft = layout_.position == MotorPosition::M1OnLeft;
        const float m1 = toRpm(m1OnLeft ? left : right);
        const float m2 = toRpm(m1OnLeft ? right : left);

        return drive_.setTargetRpm(
            layout_.invertM1 ? -m1 : m1,
            layout_.invertM2 ? -m2 : m2);
    }

    bool stop() const { return drive_.setTargetRpm(0.0f, 0.0f); }

private:
    static float toRpm(int command) {
        return static_cast<float>(command) * kMaxWheelRpm / kMaxCommand;
    }

    MotorDrive& drive_;
    MotorLayout layout_;
};

}  // namespace boat