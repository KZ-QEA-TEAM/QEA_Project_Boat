//硬件参数
#pragma once

#include <stdint.h>

namespace boat {

struct HalfBridgePins {
    uint8_t hin;
    uint8_t lin;
};

struct MotorPins {
    HalfBridgePins a;
    HalfBridgePins b;
};

constexpr MotorPins kM1Pins{{4, 5}, {6, 7}};
constexpr MotorPins kM2Pins{{1, 2}, {42, 41}};

constexpr uint32_t kPwmFrequencyHz = 20000;
constexpr uint32_t kDeadTime100ns = 10;   // 1.0 us，待硬件组确认
constexpr int kMinDutyPermille = 50;      // 5%
constexpr int kMaxDutyPermille = 950;     // 95%，留低侧导通时间给自举充电
constexpr int kMaxCommand = 1000;

struct EncoderPins {
    uint8_t a;
    uint8_t b;
};

constexpr EncoderPins kM1EncoderPins{9, 10};    // 占位，待接线确定
constexpr EncoderPins kM2EncoderPins{11, 12};   // 占位，待接线确定

constexpr float kEncoderPulsesPerRev = 11.0f;   // 电机轴每圈脉冲，占位
constexpr float kGearRatio = 30.0f;             // 减速比，占位
constexpr float kWheelDiameterMm = 65.0f;       // 轮径，占位

constexpr uint32_t kSpeedLoopPeriodMs = 20;
constexpr float kMaxWheelRpm = 200.0f;

}  // namespace boat