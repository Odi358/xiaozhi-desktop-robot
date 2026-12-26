#ifndef _DESKTOP_ROBOT_S3_2_8_CONFIG_H_
#define _DESKTOP_ROBOT_S3_2_8_CONFIG_H_

#include <driver/gpio.h>
#include <stdint.h>

// Single source of truth for the desktop robot's GPIO and PWM allocation.
//
// Physical wiring MUST be checked against the panel/adapter silkscreen before
// powering the robot:
//   * A 2.8-inch LCD is often supplied with a 40/42-pin FPC or adapter board.
//     Pin numbers alone are not a wiring definition: verify MOSI/SCK/DC/RST/CS/
//     BL/VCC/GND labels on the actual adapter. If the silkscreen differs from
//     this map, do not silently reuse these numbers; add a reviewed hardware
//     revision/profile and update the compile-time checks below.
//   * GPIO45 is an ESP32-S3 strap pin (VDD_SPI voltage). The requested LCD RST
//     mapping uses it, so it is allowed ONLY as LCD reset and must not drive any
//     other peripheral. Measure its level at reset and verify the panel/adapter
//     does not pull it into a boot-breaking state before relying on it.
//   * GPIO0 is kept exclusively for the onboard BOOT button. It is never a
//     general-purpose expansion pin.
//
// ESP32-S3 pins deliberately not used:
//   GPIO3, GPIO46       : strapping pins (avoided; GPIO45 is the documented LCD RST exception)
//   GPIO19, GPIO20      : native USB D-/D+
//   GPIO26..GPIO32      : SPI flash/PSRAM
//   GPIO33..GPIO37      : octal PSRAM/flash on N8R8/N16R8 modules
//   GPIO43, GPIO44      : UART0 console

namespace desktop_robot {

// ---------- Display: 2.8-inch SPI LCD (verify adapter silkscreen) ----------
inline constexpr gpio_num_t kDisplayMosiPin = GPIO_NUM_47;
inline constexpr gpio_num_t kDisplayClockPin = GPIO_NUM_21;
inline constexpr gpio_num_t kDisplayDcPin = GPIO_NUM_40;
inline constexpr gpio_num_t kDisplayResetPin = GPIO_NUM_45;  // strap exception, LCD reset only
inline constexpr gpio_num_t kDisplayCsPin = GPIO_NUM_41;
inline constexpr gpio_num_t kDisplayBacklightPin = GPIO_NUM_42;
inline constexpr uint32_t kDisplaySpiClockHz = 40 * 1000 * 1000;

// The stock build selects ST7789 240x320 (common 2.8-inch panel). ILI9341 is
// kept as an explicit alternative for panels with a different controller.
#if defined(CONFIG_LCD_ST7789_240X320)
#define LCD_TYPE_ST7789_SERIAL
#define DISPLAY_WIDTH 240
#define DISPLAY_HEIGHT 320
#define DISPLAY_MIRROR_X false
#define DISPLAY_MIRROR_Y false
#define DISPLAY_SWAP_XY false
#define DISPLAY_INVERT_COLOR true
#define DISPLAY_RGB_ORDER LCD_RGB_ELEMENT_ORDER_RGB
#define DISPLAY_OFFSET_X 0
#define DISPLAY_OFFSET_Y 0
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false
#define DISPLAY_SPI_MODE 0
#elif defined(CONFIG_LCD_ILI9341_240X320)
#define LCD_TYPE_ILI9341_SERIAL
#define DISPLAY_WIDTH 240
#define DISPLAY_HEIGHT 320
#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y false
#define DISPLAY_SWAP_XY false
#define DISPLAY_INVERT_COLOR true
#define DISPLAY_RGB_ORDER LCD_RGB_ELEMENT_ORDER_BGR
#define DISPLAY_OFFSET_X 0
#define DISPLAY_OFFSET_Y 0
#define DISPLAY_BACKLIGHT_OUTPUT_INVERT false
#define DISPLAY_SPI_MODE 0
#else
#error "desktop-robot-s3-2.8 requires LCD_ST7789_240X320 or LCD_ILI9341_240X320"
#endif

// ---------- Audio: external I2S microphone + I2S amplifier module ----------
#define AUDIO_INPUT_SAMPLE_RATE 16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000
#define AUDIO_I2S_METHOD_SIMPLEX

inline constexpr gpio_num_t kAudioMicWsPin = GPIO_NUM_4;
inline constexpr gpio_num_t kAudioMicSckPin = GPIO_NUM_5;
inline constexpr gpio_num_t kAudioMicDinPin = GPIO_NUM_6;
inline constexpr gpio_num_t kAudioSpeakerDoutPin = GPIO_NUM_7;
inline constexpr gpio_num_t kAudioSpeakerBclkPin = GPIO_NUM_15;
inline constexpr gpio_num_t kAudioSpeakerLrckPin = GPIO_NUM_16;

// Optional amplifier EN/SD pin. GPIO8 is reserved for this function if the
// module exposes an enable/shutdown input; verify its active level. If the
// module has no EN/SD pin, set this to GPIO_NUM_NC: mute still works in
// software without writing volume 0 to NVS. Do not tie the module enable to
// a servo or touch pin.
inline constexpr gpio_num_t kAudioPaEnablePin = GPIO_NUM_8;
inline constexpr bool kAudioPaEnabledLevel = true;

// ---------- Dual SG90 servos ----------
// Independent 5 V supply + common ground are mandatory. Never power SG90
// servos from the ESP32-S3 3.3 V regulator.
inline constexpr gpio_num_t kTiltServoPin = GPIO_NUM_1;
inline constexpr gpio_num_t kPanServoPin = GPIO_NUM_2;

// LEDC_TIMER_0 / LEDC_CHANNEL_0 are used by PwmBacklight. GpioLed also uses
// LEDC_TIMER_1 / LEDC_CHANNEL_0 in boards that enable it. Keep the servo timer
// and channels off those resources and configure the timer only once.
inline constexpr int kServoTimerId = 2;              // must equal LEDC_TIMER_2
inline constexpr int kServoDutyResolutionBits = 13;  // must equal LEDC_TIMER_13_BIT
inline constexpr uint32_t kServoTimerFrequencyHz = 50;
inline constexpr int kTiltServoChannelId = 2;  // must equal LEDC_CHANNEL_2
inline constexpr int kPanServoChannelId = 3;   // must equal LEDC_CHANNEL_3
inline constexpr uint32_t kServoUpdatePeriodMs = 20;
inline constexpr uint32_t kExpressionMoveDurationMs = 450;

inline constexpr uint16_t kServoMinPulseUs = 500;
inline constexpr uint16_t kServoMaxPulseUs = 2500;

// Mechanical limits are intentionally conservative until the assembled arm is
// checked for clearance and wire slack. Adjust only after a dry-run sweep.
inline constexpr uint8_t kTiltServoMinDeg = 45;
inline constexpr uint8_t kTiltServoMaxDeg = 135;
inline constexpr uint8_t kTiltServoHomeDeg = 90;
inline constexpr int8_t kTiltServoTrimDeg = 0;
inline constexpr bool kTiltServoInverted = false;

inline constexpr uint8_t kPanServoMinDeg = 20;
inline constexpr uint8_t kPanServoMaxDeg = 160;
inline constexpr uint8_t kPanServoHomeDeg = 90;
inline constexpr int8_t kPanServoTrimDeg = 0;
inline constexpr bool kPanServoInverted = false;

// ---------- Top touch: TTP223 ----------
// TTP223 OUT is active-high in its default momentary mode. Verify the module's
// A/B jumper/pad is set to momentary (not latching) and that OUT is 3.3 V safe.
inline constexpr gpio_num_t kTouchPin = GPIO_NUM_17;
inline constexpr uint16_t kTouchLongPressMs = 700;

// ---------- Fixed board functions ----------
inline constexpr gpio_num_t kBootButtonPin = GPIO_NUM_0;
inline constexpr gpio_num_t kStatusLedPin = GPIO_NUM_48;

// ---------- Compile-time conflict checks ----------
inline constexpr gpio_num_t kAssignedPins[] = {
    kDisplayMosiPin,      kDisplayClockPin,     kDisplayDcPin,
    kDisplayResetPin,     kDisplayCsPin,        kDisplayBacklightPin,
    kAudioMicWsPin,       kAudioMicSckPin,      kAudioMicDinPin,
    kAudioSpeakerDoutPin, kAudioSpeakerBclkPin, kAudioSpeakerLrckPin,
    kAudioPaEnablePin,    kTiltServoPin,        kPanServoPin,
    kTouchPin,            kBootButtonPin,       kStatusLedPin,
};

constexpr bool AllAssignedPinsAreUnique() {
    constexpr unsigned count = sizeof(kAssignedPins) / sizeof(kAssignedPins[0]);
    for (unsigned i = 0; i < count; ++i) {
        if (kAssignedPins[i] == GPIO_NUM_NC) {
            continue;
        }
        for (unsigned j = i + 1; j < count; ++j) {
            if (kAssignedPins[i] == kAssignedPins[j]) {
                return false;
            }
        }
    }
    return true;
}

constexpr bool IsSystemReservedPin(gpio_num_t pin) {
    const int gpio = static_cast<int>(pin);
    return gpio == 0 || gpio == 3 || gpio == 19 || gpio == 20 ||
           (gpio >= 26 && gpio <= 37) || gpio == 43 || gpio == 44 || gpio == 45 ||
           gpio == 46;
}

inline constexpr gpio_num_t kPeripheralPins[] = {
    kDisplayMosiPin,      kDisplayClockPin,     kDisplayDcPin,
    kDisplayCsPin,        kDisplayBacklightPin, kAudioMicWsPin,
    kAudioMicSckPin,      kAudioMicDinPin,      kAudioSpeakerDoutPin,
    kAudioSpeakerBclkPin, kAudioSpeakerLrckPin, kAudioPaEnablePin,
    kTiltServoPin,        kPanServoPin,         kTouchPin,
    kStatusLedPin,
};

constexpr bool NoPeripheralUsesSystemReservedPin() {
    constexpr unsigned count = sizeof(kPeripheralPins) / sizeof(kPeripheralPins[0]);
    for (unsigned i = 0; i < count; ++i) {
        if (kPeripheralPins[i] != GPIO_NUM_NC && IsSystemReservedPin(kPeripheralPins[i])) {
            return false;
        }
    }
    return true;
}

static_assert(AllAssignedPinsAreUnique(),
              "desktop-robot-s3-2.8 has two functions assigned to the same GPIO");

// Only the reviewed boot button and LCD reset exceptions may touch strap pins.
static_assert(kBootButtonPin == GPIO_NUM_0,
              "BOOT must stay on GPIO0; do not reuse the strap pin for peripherals");
static_assert(kDisplayResetPin == GPIO_NUM_45,
              "GPIO45 is allowed only as the reviewed LCD RST exception; verify strap level");
static_assert(NoPeripheralUsesSystemReservedPin(),
              "A peripheral GPIO collides with flash/PSRAM, USB, UART0, or a strap pin");

// Lock the reviewed wiring profile so a single silent edit cannot drift from
// the documented hardware. A new physical revision must update config.h,
// README.md and these checks together.
static_assert(kDisplayMosiPin == GPIO_NUM_47 && kDisplayClockPin == GPIO_NUM_21 &&
                  kDisplayDcPin == GPIO_NUM_40 && kDisplayResetPin == GPIO_NUM_45 &&
                  kDisplayCsPin == GPIO_NUM_41 && kDisplayBacklightPin == GPIO_NUM_42,
              "LCD pin map changed; review the 2.8-inch adapter silkscreen and update docs");
static_assert(kAudioMicWsPin == GPIO_NUM_4 && kAudioMicSckPin == GPIO_NUM_5 &&
                  kAudioMicDinPin == GPIO_NUM_6 && kAudioSpeakerDoutPin == GPIO_NUM_7 &&
                  kAudioSpeakerBclkPin == GPIO_NUM_15 && kAudioSpeakerLrckPin == GPIO_NUM_16,
              "Audio pin map changed; review the external microphone/amplifier wiring");
static_assert(kTiltServoPin == GPIO_NUM_1 && kPanServoPin == GPIO_NUM_2 &&
                  kTouchPin == GPIO_NUM_17,
              "Servo/touch pin map changed; update the mechanical and wiring checklist");

static_assert(kServoTimerId != 0,
              "LEDC_TIMER_0 belongs to PwmBacklight; the servo timer must not reuse it");
static_assert(kTiltServoChannelId != 0 && kPanServoChannelId != 0,
              "LEDC_CHANNEL_0 is reserved by PwmBacklight/GpioLed");
static_assert(kTiltServoChannelId != kPanServoChannelId,
              "Tilt and Pan must use different LEDC channels");
static_assert(kServoTimerFrequencyHz == 50, "SG90 servos require a 50 Hz PWM frame");
static_assert(kServoUpdatePeriodMs == 20, "Servo easing is updated once per 50 Hz frame");

static_assert(kTiltServoMinDeg < kTiltServoHomeDeg &&
                  kTiltServoHomeDeg < kTiltServoMaxDeg &&
                  kPanServoMinDeg < kPanServoHomeDeg &&
                  kPanServoHomeDeg < kPanServoMaxDeg,
              "Servo home positions must lie strictly inside the mechanical limits");
static_assert(kServoMinPulseUs >= 500 && kServoMaxPulseUs <= 2500 &&
                  kServoMinPulseUs < kServoMaxPulseUs,
              "SG90 pulse width must stay within a safe 500-2500 us range");

}  // namespace desktop_robot

#endif  // _DESKTOP_ROBOT_S3_2_8_CONFIG_H_
