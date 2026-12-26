#include "servo_easing.h"

#include <esp_log.h>

#include <algorithm>
#include <cmath>

#define TAG "DualServoEasing"

namespace {

constexpr float kMinLogicalAngle = 0.0F;
constexpr float kMaxLogicalAngle = 180.0F;
constexpr float kPhysicalAngleSpan = 180.0F;

bool AxisConfigIsValid(const ServoAxisConfig& axis) {
    return axis.gpio != GPIO_NUM_NC && axis.min_deg < axis.max_deg &&
           axis.max_deg <= 180 && axis.home_deg >= axis.min_deg &&
           axis.home_deg <= axis.max_deg && axis.min_pulse_us >= 500 &&
           axis.max_pulse_us <= 2500 && axis.min_pulse_us < axis.max_pulse_us;
}

}  // namespace

DualServoEasing::~DualServoEasing() {
    const bool was_ready = ready_.exchange(false, std::memory_order_acq_rel);
    if (timer_ != nullptr) {
        esp_timer_stop(timer_);
        esp_timer_delete(timer_);
        timer_ = nullptr;
    }
    if (was_ready) {
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.tilt_channel, 0);
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.pan_channel, 0);
    }
}

esp_err_t DualServoEasing::Init(const DualServoEasingConfig& config) {
    if (IsReady()) {
        return ESP_OK;
    }
    if (config.timer == LEDC_TIMER_0 || config.tilt_channel == LEDC_CHANNEL_0 ||
        config.pan_channel == LEDC_CHANNEL_0 || config.tilt_channel == config.pan_channel ||
        config.frequency_hz == 0 || config.update_period_ms == 0 ||
        !AxisConfigIsValid(config.tilt) || !AxisConfigIsValid(config.pan) ||
        config.tilt.gpio == config.pan.gpio) {
        ESP_LOGE(TAG, "Invalid servo configuration");
        return ESP_ERR_INVALID_ARG;
    }

    config_ = config;

    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_config.duty_resolution = config_.duty_resolution;
    timer_config.timer_num = config_.timer;
    timer_config.freq_hz = config_.frequency_hz;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    timer_config.deconfigure = false;
    esp_err_t err = ledc_timer_config(&timer_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer config failed: %s", esp_err_to_name(err));
        return err;
    }

    // Emit a valid home pulse immediately so neither servo floats without a
    // control pulse while the rest of the system boots.
    const uint32_t tilt_home_duty = AngleToDuty(config_.tilt, config_.tilt.home_deg);
    const uint32_t pan_home_duty = AngleToDuty(config_.pan, config_.pan.home_deg);

    ledc_channel_config_t tilt_channel = {};
    tilt_channel.gpio_num = config_.tilt.gpio;
    tilt_channel.speed_mode = LEDC_LOW_SPEED_MODE;
    tilt_channel.channel = config_.tilt_channel;
    tilt_channel.intr_type = LEDC_INTR_DISABLE;
    tilt_channel.timer_sel = config_.timer;
    tilt_channel.duty = tilt_home_duty;
    tilt_channel.hpoint = 0;
    err = ledc_channel_config(&tilt_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Tilt LEDC channel config failed: %s", esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t pan_channel = {};
    pan_channel.gpio_num = config_.pan.gpio;
    pan_channel.speed_mode = LEDC_LOW_SPEED_MODE;
    pan_channel.channel = config_.pan_channel;
    pan_channel.intr_type = LEDC_INTR_DISABLE;
    pan_channel.timer_sel = config_.timer;
    pan_channel.duty = pan_home_duty;
    pan_channel.hpoint = 0;
    err = ledc_channel_config(&pan_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Pan LEDC channel config failed: %s", esp_err_to_name(err));
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.tilt_channel, 0);
        return err;
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
    tilt_state_.start_deg = config_.tilt.home_deg;
    tilt_state_.target_deg = config_.tilt.home_deg;
    tilt_state_.current_deg = config_.tilt.home_deg;
    tilt_state_.start_ms = now_ms;
    tilt_state_.duration_ms = 0;

    pan_state_.start_deg = config_.pan.home_deg;
    pan_state_.target_deg = config_.pan.home_deg;
    pan_state_.current_deg = config_.pan.home_deg;
    pan_state_.start_ms = now_ms;
    pan_state_.duration_ms = 0;

    esp_timer_create_args_t timer_args = {};
    timer_args.callback = &DualServoEasing::TimerCallback;
    timer_args.arg = this;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "servo_ease";
    timer_args.skip_unhandled_events = true;
    err = esp_timer_create(&timer_args, &timer_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Servo timer create failed: %s", esp_err_to_name(err));
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.tilt_channel, 0);
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.pan_channel, 0);
        return err;
    }

    ready_.store(true, std::memory_order_release);
    err = esp_timer_start_periodic(timer_, static_cast<uint64_t>(config_.update_period_ms) * 1000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Servo timer start failed: %s", esp_err_to_name(err));
        ready_.store(false, std::memory_order_release);
        esp_timer_delete(timer_);
        timer_ = nullptr;
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.tilt_channel, 0);
        ledc_stop(LEDC_LOW_SPEED_MODE, config_.pan_channel, 0);
        return err;
    }

    ESP_LOGI(TAG, "Initialized Tilt=GPIO%d Pan=GPIO%d timer=%d channels=%d/%d",
             static_cast<int>(config_.tilt.gpio), static_cast<int>(config_.pan.gpio),
             static_cast<int>(config_.timer), static_cast<int>(config_.tilt_channel),
             static_cast<int>(config_.pan_channel));
    return ESP_OK;
}

void DualServoEasing::MoveTo(float tilt_deg, float pan_deg, uint32_t duration_ms) {
    if (!IsReady()) {
        return;
    }

    const float clamped_tilt =
        std::clamp(tilt_deg, static_cast<float>(config_.tilt.min_deg),
                   static_cast<float>(config_.tilt.max_deg));
    const float clamped_pan = std::clamp(
        pan_deg, static_cast<float>(config_.pan.min_deg), static_cast<float>(config_.pan.max_deg));
    const int64_t now_ms = esp_timer_get_time() / 1000;

    // Hold the lock across the immediate PWM write so a timer tick that
    // computed its position before this call cannot overwrite it with a stale
    // duty after MoveTo() returns.
    std::lock_guard<std::mutex> lock(state_mutex_);
    const float tilt_now = CurrentPosition(tilt_state_, now_ms);
    const float pan_now = CurrentPosition(pan_state_, now_ms);

    tilt_state_.start_deg = tilt_now;
    tilt_state_.target_deg = clamped_tilt;
    tilt_state_.start_ms = now_ms;
    tilt_state_.duration_ms = duration_ms;

    pan_state_.start_deg = pan_now;
    pan_state_.target_deg = clamped_pan;
    pan_state_.start_ms = now_ms;
    pan_state_.duration_ms = duration_ms;

    if (duration_ms == 0) {
        tilt_state_.current_deg = clamped_tilt;
        pan_state_.current_deg = clamped_pan;
        WritePulse(config_.tilt_channel, config_.tilt, clamped_tilt);
        WritePulse(config_.pan_channel, config_.pan, clamped_pan);
    }
}

void DualServoEasing::MoveHome(uint32_t duration_ms) {
    MoveTo(config_.tilt.home_deg, config_.pan.home_deg, duration_ms);
}

void DualServoEasing::TimerCallback(void* arg) {
    static_cast<DualServoEasing*>(arg)->OnTimer();
}

void DualServoEasing::OnTimer() {
    if (!IsReady()) {
        return;
    }

    const int64_t now_ms = esp_timer_get_time() / 1000;
    std::lock_guard<std::mutex> lock(state_mutex_);
    const float tilt_deg = CurrentPosition(tilt_state_, now_ms);
    const float pan_deg = CurrentPosition(pan_state_, now_ms);
    WritePulse(config_.tilt_channel, config_.tilt, tilt_deg);
    WritePulse(config_.pan_channel, config_.pan, pan_deg);
}

float DualServoEasing::CurrentPosition(AxisState& state, int64_t now_ms) {
    if (state.duration_ms == 0) {
        state.current_deg = state.target_deg;
        return state.current_deg;
    }
    if (now_ms <= state.start_ms) {
        state.current_deg = state.start_deg;
        return state.current_deg;
    }

    const int64_t elapsed_ms = now_ms - state.start_ms;
    if (elapsed_ms >= static_cast<int64_t>(state.duration_ms)) {
        state.current_deg = state.target_deg;
        return state.current_deg;
    }

    const float progress =
        static_cast<float>(elapsed_ms) / static_cast<float>(state.duration_ms);
    const float eased = SmoothStep(progress);
    state.current_deg = state.start_deg + (state.target_deg - state.start_deg) * eased;
    return state.current_deg;
}

float DualServoEasing::SmoothStep(float progress) {
    const float clamped = std::clamp(progress, 0.0F, 1.0F);
    return clamped * clamped * (3.0F - 2.0F * clamped);
}

uint32_t DualServoEasing::AngleToDuty(const ServoAxisConfig& axis, float logical_deg) const {
    const float logical = std::clamp(logical_deg, kMinLogicalAngle, kMaxLogicalAngle);
    float physical = axis.inverted ? (kPhysicalAngleSpan - logical) : logical;
    physical = std::clamp(physical + static_cast<float>(axis.trim_deg), kMinLogicalAngle,
                          kMaxLogicalAngle);

    const float pulse_us =
        static_cast<float>(axis.min_pulse_us) +
        (static_cast<float>(axis.max_pulse_us) - static_cast<float>(axis.min_pulse_us)) *
            (physical / kPhysicalAngleSpan);
    const float period_us = 1000000.0F / static_cast<float>(config_.frequency_hz);
    const uint32_t max_duty = (1UL << static_cast<int>(config_.duty_resolution)) - 1UL;
    const float duty = pulse_us * static_cast<float>(max_duty) / period_us;
    return static_cast<uint32_t>(std::lround(duty));
}

void DualServoEasing::WritePulse(ledc_channel_t channel, const ServoAxisConfig& axis,
                                 float logical_deg) const {
    const uint32_t duty = AngleToDuty(axis, logical_deg);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, channel);
}
