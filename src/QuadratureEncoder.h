//编码器
#pragma once

#include <Arduino.h>

namespace boat {

constexpr int8_t kQuadratureTable[16] = {
    0, +1, -1, 0,
    -1, 0, 0, +1,
    +1, 0, 0, -1,
    0, -1, +1, 0,
};

class QuadratureEncoder {
public:
    void begin(uint8_t pinA, uint8_t pinB) {
        pinA_ = pinA;
        pinB_ = pinB;
        pinMode(pinA_, INPUT_PULLUP);
        pinMode(pinB_, INPUT_PULLUP);
        state_ = static_cast<uint8_t>((digitalRead(pinA_) << 1) | digitalRead(pinB_));
        attachInterruptArg(pinA_, &QuadratureEncoder::onEdge, this, CHANGE);
        attachInterruptArg(pinB_, &QuadratureEncoder::onEdge, this, CHANGE);
    }

    int32_t takeDelta() {
        noInterrupts();
        const int32_t delta = count_ - lastRead_;
        lastRead_ = count_;
        interrupts();
        return delta;
    }

    void reset() {
        noInterrupts();
        count_ = 0;
        lastRead_ = 0;
        interrupts();
    }

private:
    static void onEdge(void* arg) {
        auto* self = static_cast<QuadratureEncoder*>(arg);
        const uint8_t current =
            static_cast<uint8_t>((digitalRead(self->pinA_) << 1) | digitalRead(self->pinB_));
        self->count_ += kQuadratureTable[(self->state_ << 2) | current];
        self->state_ = current;
    }

    uint8_t pinA_ = 0;
    uint8_t pinB_ = 0;
    volatile int32_t count_ = 0;
    int32_t lastRead_ = 0;
    volatile uint8_t state_ = 0;
};

}  // namespace boat