#include "wifi_board.h"

#include "application.h"
#include "assets/lang_config.h"
#include "button.h"
#include "codecs/no_audio_codec.h"
#include "config.h"
#include "display/lcd_display.h"
#include "led/single_led.h"
#include "servo_easing.h"

#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/spi_common.h>
#include <esp_err.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_log.h>
#include <esp_timer.h>

#include <atomic>
#include <cstddef>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#if defined(LCD_TYPE_ILI9341_SERIAL)
#include "esp_lcd_ili9341.h"
#endif

#define TAG "DesktopRobotS3"

using namespace desktop_robot;

namespace {

static_assert(kServoTimerId == static_cast<int>(LEDC_TIMER_2),
              "config.h servo timer id must match LEDC_TIMER_2");
static_assert(kServoDutyResolutionBits == static_cast<int>(LEDC_TIMER_13_BIT),
              "config.h servo duty resolution must match LEDC_TIMER_13_BIT");
static_assert(kTiltServoChannelId == static_cast<int>(LEDC_CHANNEL_2) &&
                  kPanServoChannelId == static_cast<int>(LEDC_CHANNEL_3),
              "config.h servo channel ids must match LEDC_CHANNEL_2/3");

DualServoEasingConfig MakeServoConfig() {
    DualServoEasingConfig config = {};
    config.timer = static_cast<ledc_timer_t>(kServoTimerId);
    config.tilt_channel = static_cast<ledc_channel_t>(kTiltServoChannelId);
    config.pan_channel = static_cast<ledc_channel_t>(kPanServoChannelId);
    config.duty_resolution = static_cast<ledc_timer_bit_t>(kServoDutyResolutionBits);
    config.frequency_hz = kServoTimerFrequencyHz;
    config.update_period_ms = kServoUpdatePeriodMs;

    config.tilt.gpio = kTiltServoPin;
    config.tilt.min_deg = kTiltServoMinDeg;
    config.tilt.max_deg = kTiltServoMaxDeg;
    config.tilt.home_deg = kTiltServoHomeDeg;
    config.tilt.trim_deg = kTiltServoTrimDeg;
    config.tilt.inverted = kTiltServoInverted;
    config.tilt.min_pulse_us = kServoMinPulseUs;
    config.tilt.max_pulse_us = kServoMaxPulseUs;

    config.pan.gpio = kPanServoPin;
    config.pan.min_deg = kPanServoMinDeg;
    config.pan.max_deg = kPanServoMaxDeg;
    config.pan.home_deg = kPanServoHomeDeg;
    config.pan.trim_deg = kPanServoTrimDeg;
    config.pan.inverted = kPanServoInverted;
    config.pan.min_pulse_us = kServoMinPulseUs;
    config.pan.max_pulse_us = kServoMaxPulseUs;
    return config;
}

// Software mute is deliberately implemented in the PCM path instead of calling
// AudioCodec::SetOutputVolume(0): SetOutputVolume persists the value to NVS and
// AudioCodec::Start() replaces a persisted 0 with 10 on the next boot. Feeding
// silence keeps the I2S clock and TX drain accounting intact. The optional
// amplifier EN/SD pin is kept off until AudioService enables the output and the
// codec is unmuted, so the amplifier does not stay powered while idle.
class RobotAudioCodec : public NoAudioCodecSimplex {
public:
    RobotAudioCodec(int input_sample_rate, int output_sample_rate, gpio_num_t spk_bclk,
                    gpio_num_t spk_ws, gpio_num_t spk_dout, gpio_num_t mic_sck,
                    gpio_num_t mic_ws, gpio_num_t mic_din)
        : NoAudioCodecSimplex(input_sample_rate, output_sample_rate, spk_bclk, spk_ws, spk_dout,
                              mic_sck, mic_ws, mic_din) {
        ConfigureAmplifier();
    }

    void SetMuted(bool muted) {
        std::lock_guard<std::mutex> lock(amp_mutex_);
        muted_.store(muted, std::memory_order_relaxed);
        UpdateAmplifierLocked();
    }
    bool IsMuted() const { return muted_.load(std::memory_order_relaxed); }

protected:
    void EnableOutput(bool enable) override {
        // Serialize with SetMuted(): both can run from different tasks and
        // must not interleave state updates with an older GPIO write.
        std::lock_guard<std::mutex> lock(amp_mutex_);
        NoAudioCodecSimplex::EnableOutput(enable);
        output_on_.store(output_enabled_, std::memory_order_relaxed);
        UpdateAmplifierLocked();
    }

    int Write(const int16_t* data, int samples) override {
        if (samples <= 0) {
            return 0;
        }
        if (!IsMuted()) {
            return NoAudioCodecSimplex::Write(data, samples);
        }
        if (silence_.size() < static_cast<size_t>(samples)) {
            silence_.assign(static_cast<size_t>(samples), 0);
        }
        return NoAudioCodecSimplex::Write(silence_.data(), samples);
    }

private:
    void ConfigureAmplifier() {
        std::lock_guard<std::mutex> lock(amp_mutex_);
        if (pa_pin_ == GPIO_NUM_NC) {
            return;
        }
        gpio_config_t io_config = {};
        io_config.pin_bit_mask = 1ULL << static_cast<unsigned>(pa_pin_);
        io_config.mode = GPIO_MODE_OUTPUT;
        io_config.pull_up_en = GPIO_PULLUP_DISABLE;
        io_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        io_config.intr_type = GPIO_INTR_DISABLE;
        // Latch the inactive level before enabling the output driver so an
        // active-low amplifier enable cannot glitch on during gpio_config().
        const bool inactive_level = !pa_active_high_;
        gpio_set_level(pa_pin_, inactive_level ? 1 : 0);
        esp_err_t err = gpio_config(&io_config);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Amplifier enable GPIO config failed: %s", esp_err_to_name(err));
            pa_pin_ = GPIO_NUM_NC;
            return;
        }
        UpdateAmplifierLocked();
    }

    void UpdateAmplifierLocked() {
        if (pa_pin_ == GPIO_NUM_NC) {
            return;
        }
        const bool enabled = output_on_.load(std::memory_order_relaxed) && !IsMuted();
        const bool level = enabled == pa_active_high_;
        gpio_set_level(pa_pin_, level ? 1 : 0);
    }

    std::atomic<bool> muted_{false};
    std::atomic<bool> output_on_{false};
    gpio_num_t pa_pin_ = kAudioPaEnablePin;
    bool pa_active_high_ = kAudioPaEnabledLevel;
    std::vector<int16_t> silence_;
    std::mutex amp_mutex_;
};

struct ExpressionPose {
    const char* emotion;
    float tilt_deg;
    float pan_deg;
};

constexpr ExpressionPose kExpressions[] = {
    {"neutral", kTiltServoHomeDeg, kPanServoHomeDeg},
    {"happy", 105.0F, 75.0F},
    {"sad", 80.0F, 110.0F},
    {"surprised", 115.0F, 90.0F},
    {"thinking", 95.0F, 120.0F},
    {"sleepy", 75.0F, 90.0F},
};
constexpr size_t kExpressionCount = sizeof(kExpressions) / sizeof(kExpressions[0]);

class RobotDisplay : public SpiLcdDisplay {
public:
    using SpiLcdDisplay::SpiLcdDisplay;
    using EmotionListener = void (*)(void* context, const char* emotion);

    void SetEmotionListener(EmotionListener listener, void* context) {
        emotion_listener_ = listener;
        emotion_context_ = context;
    }

    bool SetEmotion(const char* emotion) override {
        const bool shown = SpiLcdDisplay::SetEmotion(emotion);
        if (shown && emotion_listener_ != nullptr && emotion != nullptr) {
            emotion_listener_(emotion_context_, emotion);
        }
        return shown;
    }

private:
    EmotionListener emotion_listener_ = nullptr;
    void* emotion_context_ = nullptr;
};

}  // namespace

class DesktopRobotS3Board : public WifiBoard {
private:
    Button boot_button_;
    Button touch_button_;
    RobotAudioCodec audio_codec_;
    RobotDisplay* display_ = nullptr;
    DualServoEasing servos_;
    bool servos_ready_ = false;
    bool muted_ = false;
    std::atomic<size_t> expression_index_{0};

    void InitializeDisplay() {
        spi_bus_config_t bus_config = {};
        bus_config.mosi_io_num = kDisplayMosiPin;
        bus_config.miso_io_num = GPIO_NUM_NC;
        bus_config.sclk_io_num = kDisplayClockPin;
        bus_config.quadwp_io_num = GPIO_NUM_NC;
        bus_config.quadhd_io_num = GPIO_NUM_NC;
        bus_config.max_transfer_sz = DISPLAY_WIDTH * DISPLAY_HEIGHT * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &bus_config, SPI_DMA_CH_AUTO));

        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = kDisplayCsPin;
        io_config.dc_gpio_num = kDisplayDcPin;
        io_config.spi_mode = DISPLAY_SPI_MODE;
        io_config.pclk_hz = kDisplaySpiClockHz;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_config, &panel_io));

        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = kDisplayResetPin;
        panel_config.rgb_ele_order = DISPLAY_RGB_ORDER;
        panel_config.bits_per_pixel = 16;
#if defined(LCD_TYPE_ILI9341_SERIAL)
        ESP_ERROR_CHECK(esp_lcd_new_panel_ili9341(panel_io, &panel_config, &panel));
#else
        ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(panel_io, &panel_config, &panel));
#endif
        ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
        ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new RobotDisplay(panel_io, panel, DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X,
                                    DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y,
                                    DISPLAY_SWAP_XY);
        display_->SetEmotionListener(&DesktopRobotS3Board::EmotionShownCallback, this);
    }

    static void EmotionShownCallback(void* context, const char* emotion) {
        static_cast<DesktopRobotS3Board*>(context)->OnEmotionShown(emotion);
    }

    // Called from RobotDisplay::SetEmotion() after the UI accepted the emotion.
    // This covers both local touch cycling and server/app-driven emotions so
    // the head pose follows the displayed expression through one path.
    void OnEmotionShown(const char* emotion) {
        if (emotion == nullptr) {
            return;
        }
        for (size_t i = 0; i < kExpressionCount; ++i) {
            const ExpressionPose& pose = kExpressions[i];
            if (std::strcmp(pose.emotion, emotion) == 0) {
                expression_index_.store(i, std::memory_order_relaxed);
                if (servos_ready_) {
                    servos_.MoveTo(pose.tilt_deg, pose.pan_deg, kExpressionMoveDurationMs);
                }
                return;
            }
        }
    }

    void InitializeServos() {
        esp_err_t err = servos_.Init(MakeServoConfig());
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Servo init failed (%s); continuing without motion", esp_err_to_name(err));
            return;
        }
        servos_ready_ = true;
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });

        // iot_button runs these callbacks from its button task. Always hop to
        // the main task, then re-read DeviceState there before acting.
        touch_button_.OnClick([this]() {
            Application::GetInstance().Schedule([this]() { HandleTouchShort(); });
        });
        touch_button_.OnLongPress([this]() {
            Application::GetInstance().Schedule([this]() { HandleTouchLong(); });
        });
    }

    void ApplyExpression(size_t index) {
        if (display_ == nullptr) {
            return;
        }
        const size_t next = index % kExpressionCount;
        const ExpressionPose& pose = kExpressions[next];
        if (!display_->SetEmotion(pose.emotion)) {
            ESP_LOGW(TAG, "Emotion '%s' was not accepted by the display", pose.emotion);
            return;
        }
        expression_index_.store(next, std::memory_order_relaxed);
    }

    void CycleExpression() {
        ApplyExpression(expression_index_.load(std::memory_order_relaxed) + 1);
    }

    void SetMuted(bool muted) {
        if (muted_ == muted) {
            return;
        }
        muted_ = muted;
        audio_codec_.SetMuted(muted);
        if (display_ != nullptr) {
            if (muted) {
                display_->ShowNotification(Lang::Strings::MUTED);
            } else {
                display_->ShowNotification(Lang::Strings::VOLUME +
                                           std::to_string(audio_codec_.output_volume()));
            }
        }
        ESP_LOGI(TAG, "Audio %s", muted ? "muted" : "unmuted");
    }

    // Runs on the main task through Application::Schedule().
    void HandleTouchShort() {
        auto& app = Application::GetInstance();
        switch (app.GetDeviceState()) {
            case kDeviceStateSpeaking:
                ESP_LOGI(TAG, "Touch short: interrupt speaking");
                app.AbortSpeaking(kAbortReasonNone);
                break;
            case kDeviceStateListening:
                ESP_LOGI(TAG, "Touch short: finish listening turn");
                app.StopListening();
                break;
            case kDeviceStateIdle:
                CycleExpression();
                break;
            default:
                break;
        }
    }

    // Runs on the main task through Application::Schedule().
    void HandleTouchLong() {
        auto& app = Application::GetInstance();
        switch (app.GetDeviceState()) {
            case kDeviceStateIdle:
                if (muted_) {
                    SetMuted(false);
                }
                ESP_LOGI(TAG, "Touch long: wake/start listening");
                app.StartListening();
                break;
            case kDeviceStateSpeaking:
            case kDeviceStateListening:
            case kDeviceStateConnecting:
            case kDeviceStateNotifying:
                SetMuted(!muted_);
                break;
            default:
                break;
        }
    }

public:
    DesktopRobotS3Board()
        : boot_button_(kBootButtonPin),
          touch_button_(kTouchPin, true, kTouchLongPressMs, 0),
          audio_codec_(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE, kAudioSpeakerBclkPin,
                       kAudioSpeakerLrckPin, kAudioSpeakerDoutPin, kAudioMicSckPin, kAudioMicWsPin,
                       kAudioMicDinPin) {
        InitializeDisplay();
        InitializeServos();
        InitializeButtons();
        GetBacklight()->RestoreBrightness();
    }

    virtual Led* GetLed() override {
        static SingleLed led(kStatusLedPin);
        return &led;
    }

    virtual AudioCodec* GetAudioCodec() override { return &audio_codec_; }

    virtual Display* GetDisplay() override { return display_; }

    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(kDisplayBacklightPin, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }
};

DECLARE_BOARD(DesktopRobotS3Board);
