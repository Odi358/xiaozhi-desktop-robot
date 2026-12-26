#ifndef _DESKTOP_ROBOT_SERVO_EASING_H_
#define _DESKTOP_ROBOT_SERVO_EASING_H_

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

#include <atomic>
#include <cstdint>

struct ServoAxisConfig {
    gpio_num_t gpio = GPIO_NUM_NC;
    uint8_t min_deg = 0;
    uint8_t max_deg = 180;
    uint8_t home_deg = 90;
    int8_t trim_deg = 0;
    bool inverted = false;
    uint16_t min_pulse_us = 500;
    uint16_t max_pulse_us = 2500;
};

struct DualServoEasingConfig {
    ledc_timer_t timer = LEDC_TIMER_2;
    ledc_channel_t tilt_channel = LEDC_CHANNEL_2;
    ledc_channel_t pan_channel = LEDC_CHANNEL_3;
    ledc_timer_bit_t duty_resolution = LEDC_TIMER_13_BIT;
    uint32_t frequency_hz = 50;
    uint32_t update_period_ms = 20;
    ServoAxisConfig tilt;
    ServoAxisConfig pan;
};

// Non-blocking two-axis servo controller with smoothstep easing.
//
// One 50 Hz LEDC timer is shared by both channels. A single 20 ms esp_timer
// advances the eased positions and updates the LEDC duties; no servo task or
// heap allocation is used after initialization. MoveTo() may interrupt an
// in-progress motion and starts from the last emitted position.
class DualServoEasing {
public:
    DualServoEasing() = default;
    ~DualServoEasing();

    DualServoEasing(const DualServoEasing&) = delete;
    DualServoEasing& operator=(const DualServoEasing&) = delete;

    // Configures the LEDC timer/channels and immediately emits the home pulse
    // for both axes. The horn should be fitted at the mechanical home position
    // before first power-up; see the board README.
    esp_err_t Init(const DualServoEasingConfig& config);

    // Logical angles are clamped to each axis's [min_deg, max_deg] limits.
    // duration_ms == 0 applies the target immediately; otherwise the motion
    // uses smoothstep easing and is interruptible by a later MoveTo().
    void MoveTo(float tilt_deg, float pan_deg, uint32_t duration_ms);
    void MoveHome(uint32_t duration_ms);

    bool IsReady() const { return ready_.load(std::memory_order_acquire); }

private:
    struct AxisState {
        float start_deg = 90.0F;
        float target_deg = 90.0F;
        float current_deg = 90.0F;
        int64_t start_ms = 0;
        uint32_t duration_ms = 0;
    };

    static void TimerCallback(void* arg);
    void OnTimer();
    static float CurrentPosition(AxisState& state, int64_t now_ms);
    static float SmoothStep(float progress);
    uint32_t AngleToDuty(const ServoAxisConfig& axis, float logical_deg) const;
    void WritePulse(ledc_channel_t channel, const ServoAxisConfig& axis, float logical_deg) const;

    DualServoEasingConfig config_ = {};
    AxisState tilt_state_ = {};
    AxisState pan_state_ = {};
    esp_timer_handle_t timer_ = nullptr;
    portMUX_TYPE state_lock_ = portMUX_INITIALIZER_UNLOCKED;
    std::atomic<bool> ready_{false};
};

#endif  // _DESKTOP_ROBOT_SERVO_EASING_H_
