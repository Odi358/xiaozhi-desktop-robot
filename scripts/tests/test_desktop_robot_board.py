"""Offline validation for main/boards/desktop-robot-s3-2.8.

The C++ tests compile the real servo_easing.cc against small ESP-IDF mock
headers so angle clamping, pulse conversion, easing and interrupt behaviour
are executed on the host.  The touch/amplifier tests are deterministic
state-machine simulations derived from the board source and config.h because
the ESP-IDF runtime and physical peripherals are not available on the host.
"""

import importlib.util
import json
import pathlib
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[2]
BOARD = "desktop-robot-s3-2.8"
BOARD_DIR = ROOT / "main/boards" / BOARD

SPEC = importlib.util.spec_from_file_location("build", ROOT / "scripts/build.py")
build = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(build)


def read_board_file(name: str) -> str:
    return (BOARD_DIR / name).read_text(encoding="utf-8")


def parse_int(header: str, name: str) -> int:
    match = re.search(rf"\b{name}\s*=\s*(-?\d+)\s*;", header)
    assert match is not None, f"missing {name}"
    return int(match.group(1))


def parse_pins(header: str) -> dict[str, int | None]:
    pins: dict[str, int | None] = {}
    for name, value in re.findall(
        r"inline constexpr gpio_num_t (k\w+Pin)\s*=\s*GPIO_NUM_(NC|\d+);", header
    ):
        pins[name] = None if value == "NC" else int(value)
    return pins


def parse_limits(header: str, prefix: str) -> dict[str, object]:
    return {
        "min": parse_int(header, f"{prefix}MinDeg"),
        "max": parse_int(header, f"{prefix}MaxDeg"),
        "home": parse_int(header, f"{prefix}HomeDeg"),
        "trim": parse_int(header, f"{prefix}TrimDeg"),
        "inverted": "true" in re.search(
            rf"\b{prefix}Inverted\s*=\s*(\w+)\s*;", header
        ).group(1),
    }


STUB_GPIO = (
    "#pragma once\n"
    "typedef enum {\n"
    "    GPIO_NUM_NC = -1,\n"
    + ",\n".join(f"    GPIO_NUM_{i} = {i}" for i in range(49))
    + "\n} gpio_num_t;\n"
)

STUB_ESP_ERR = """\
#pragma once
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_NO_MEM 0x101
#define ESP_ERR_INVALID_ARG 0x102
const char* esp_err_to_name(esp_err_t err);
"""

STUB_ESP_LOG = """\
#pragma once
#define ESP_LOGE(tag, fmt, ...) ((void)0)
#define ESP_LOGW(tag, fmt, ...) ((void)0)
#define ESP_LOGI(tag, fmt, ...) ((void)0)
#define ESP_LOGD(tag, fmt, ...) ((void)0)
"""

STUB_LEDC = """\
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"

typedef enum { LEDC_LOW_SPEED_MODE = 0, LEDC_HIGH_SPEED_MODE = 1 } ledc_mode_t;
typedef enum {
    LEDC_TIMER_0 = 0,
    LEDC_TIMER_1,
    LEDC_TIMER_2,
    LEDC_TIMER_3
} ledc_timer_t;
typedef enum {
    LEDC_CHANNEL_0 = 0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
    LEDC_CHANNEL_3,
    LEDC_CHANNEL_4,
    LEDC_CHANNEL_5,
    LEDC_CHANNEL_6,
    LEDC_CHANNEL_7
} ledc_channel_t;
typedef enum {
    LEDC_TIMER_1_BIT = 1,
    LEDC_TIMER_2_BIT = 2,
    LEDC_TIMER_3_BIT = 3,
    LEDC_TIMER_4_BIT = 4,
    LEDC_TIMER_5_BIT = 5,
    LEDC_TIMER_6_BIT = 6,
    LEDC_TIMER_7_BIT = 7,
    LEDC_TIMER_8_BIT = 8,
    LEDC_TIMER_9_BIT = 9,
    LEDC_TIMER_10_BIT = 10,
    LEDC_TIMER_11_BIT = 11,
    LEDC_TIMER_12_BIT = 12,
    LEDC_TIMER_13_BIT = 13,
    LEDC_TIMER_14_BIT = 14
} ledc_timer_bit_t;
typedef enum { LEDC_INTR_DISABLE = 0 } ledc_intr_type_t;
typedef enum { LEDC_AUTO_CLK = 0 } ledc_clk_cfg_t;

typedef struct {
    ledc_mode_t speed_mode;
    ledc_timer_bit_t duty_resolution;
    ledc_timer_t timer_num;
    uint32_t freq_hz;
    ledc_clk_cfg_t clk_cfg;
    bool deconfigure;
} ledc_timer_config_t;

typedef struct {
    gpio_num_t gpio_num;
    ledc_mode_t speed_mode;
    ledc_channel_t channel;
    ledc_intr_type_t intr_type;
    ledc_timer_t timer_sel;
    uint32_t duty;
    int hpoint;
} ledc_channel_config_t;

esp_err_t ledc_timer_config(const ledc_timer_config_t* config);
esp_err_t ledc_channel_config(const ledc_channel_config_t* config);
esp_err_t ledc_set_duty(ledc_mode_t mode, ledc_channel_t channel, uint32_t duty);
esp_err_t ledc_update_duty(ledc_mode_t mode, ledc_channel_t channel);
esp_err_t ledc_stop(ledc_mode_t mode, ledc_channel_t channel, uint32_t idle_level);
"""

STUB_ESP_TIMER = """\
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef void* esp_timer_handle_t;
typedef enum { ESP_TIMER_TASK = 0, ESP_TIMER_ISR = 1 } esp_timer_dispatch_t;
typedef struct {
    void (*callback)(void* arg);
    void* arg;
    esp_timer_dispatch_t dispatch_method;
    const char* name;
    bool skip_unhandled_events;
} esp_timer_create_args_t;

esp_err_t esp_timer_create(const esp_timer_create_args_t* create_args,
                           esp_timer_handle_t* out_handle);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us);
esp_err_t esp_timer_stop(esp_timer_handle_t timer);
esp_err_t esp_timer_delete(esp_timer_handle_t timer);
int64_t esp_timer_get_time(void);
"""

STUB_MOCK_H = """\
#pragma once
#include <cstdint>
namespace mock_esp {
extern int64_t now_us;
extern uint32_t duty[8];
extern int gpio_for_channel[8];
extern int timer_sel_for_channel[8];
extern int timer_num;
extern int timer_resolution;
extern uint32_t timer_frequency;
extern uint64_t timer_period_us;
extern bool timer_started;
extern bool timer_deleted;
extern int timer_config_count;
extern int channel_config_count;
extern int stop_count;
void reset();
void fire_timer();
}
"""

STUB_MOCK_CC = """\
#include "mock_esp.h"
#include "driver/ledc.h"
#include "esp_err.h"
#include "esp_timer.h"
#include <cstring>

namespace mock_esp {
int64_t now_us = 0;
uint32_t duty[8] = {};
int gpio_for_channel[8] = {};
int timer_sel_for_channel[8] = {};
int timer_num = -1;
int timer_resolution = 0;
uint32_t timer_frequency = 0;
uint64_t timer_period_us = 0;
bool timer_started = false;
bool timer_deleted = false;
int timer_config_count = 0;
int channel_config_count = 0;
int stop_count = 0;

void reset() {
    now_us = 0;
    std::memset(duty, 0, sizeof(duty));
    for (int i = 0; i < 8; ++i) {
        gpio_for_channel[i] = -1;
        timer_sel_for_channel[i] = -1;
    }
    timer_num = -1;
    timer_resolution = 0;
    timer_frequency = 0;
    timer_period_us = 0;
    timer_started = false;
    timer_deleted = false;
    timer_config_count = 0;
    channel_config_count = 0;
    stop_count = 0;
}
}

static void (*g_timer_callback)(void*) = nullptr;
static void* g_timer_arg = nullptr;

namespace mock_esp {
void fire_timer() {
    if (g_timer_callback != nullptr) {
        g_timer_callback(g_timer_arg);
    }
}
}

const char* esp_err_to_name(esp_err_t err) {
    return err == ESP_OK ? "ESP_OK" : "ESP_ERROR";
}

esp_err_t ledc_timer_config(const ledc_timer_config_t* config) {
    ++mock_esp::timer_config_count;
    mock_esp::timer_num = static_cast<int>(config->timer_num);
    mock_esp::timer_resolution = static_cast<int>(config->duty_resolution);
    mock_esp::timer_frequency = config->freq_hz;
    return ESP_OK;
}

esp_err_t ledc_channel_config(const ledc_channel_config_t* config) {
    ++mock_esp::channel_config_count;
    const int channel = static_cast<int>(config->channel);
    mock_esp::gpio_for_channel[channel] = static_cast<int>(config->gpio_num);
    mock_esp::timer_sel_for_channel[channel] = static_cast<int>(config->timer_sel);
    mock_esp::duty[channel] = config->duty;
    return ESP_OK;
}

esp_err_t ledc_set_duty(ledc_mode_t mode, ledc_channel_t channel, uint32_t value) {
    (void)mode;
    mock_esp::duty[static_cast<int>(channel)] = value;
    return ESP_OK;
}

esp_err_t ledc_update_duty(ledc_mode_t mode, ledc_channel_t channel) {
    (void)mode;
    (void)channel;
    return ESP_OK;
}

esp_err_t ledc_stop(ledc_mode_t mode, ledc_channel_t channel, uint32_t idle_level) {
    (void)mode;
    (void)channel;
    (void)idle_level;
    ++mock_esp::stop_count;
    return ESP_OK;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t* create_args,
                           esp_timer_handle_t* out_handle) {
    g_timer_callback = create_args->callback;
    g_timer_arg = create_args->arg;
    *out_handle = reinterpret_cast<esp_timer_handle_t>(0x1234);
    return ESP_OK;
}

esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t period_us) {
    (void)timer;
    mock_esp::timer_started = true;
    mock_esp::timer_period_us = period_us;
    return ESP_OK;
}

esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
    (void)timer;
    mock_esp::timer_started = false;
    return ESP_OK;
}

esp_err_t esp_timer_delete(esp_timer_handle_t timer) {
    (void)timer;
    mock_esp::timer_deleted = true;
    g_timer_callback = nullptr;
    g_timer_arg = nullptr;
    return ESP_OK;
}

int64_t esp_timer_get_time(void) {
    return mock_esp::now_us;
}
"""

STUB_CONFIG_PREFIX = """\
#pragma once
typedef enum {
    LCD_RGB_ELEMENT_ORDER_RGB = 0,
    LCD_RGB_ELEMENT_ORDER_BGR = 1
} lcd_rgb_element_order_t;
"""

CONFIG_CHECK_CC = """\
#include "config.h"
#include <cstdio>

int main() {
    using namespace desktop_robot;
    if (!AllAssignedPinsAreUnique()) {
        std::puts("duplicate pin");
        return 1;
    }
    if (!NoPeripheralUsesSystemReservedPin()) {
        std::puts("reserved pin used");
        return 2;
    }
    if (kDisplayMosiPin != GPIO_NUM_47 || kDisplayClockPin != GPIO_NUM_21 ||
        kDisplayDcPin != GPIO_NUM_40 || kDisplayResetPin != GPIO_NUM_45 ||
        kDisplayCsPin != GPIO_NUM_41 || kDisplayBacklightPin != GPIO_NUM_42 ||
        kTiltServoPin != GPIO_NUM_1 || kPanServoPin != GPIO_NUM_2 ||
        kTouchPin != GPIO_NUM_17 || kBootButtonPin != GPIO_NUM_0 ||
        kStatusLedPin != GPIO_NUM_48) {
        std::puts("pin map drifted");
        return 3;
    }
    if (kTiltServoMinDeg >= kTiltServoHomeDeg || kTiltServoHomeDeg >= kTiltServoMaxDeg ||
        kPanServoMinDeg >= kPanServoHomeDeg || kPanServoHomeDeg >= kPanServoMaxDeg) {
        std::puts("invalid limits");
        return 4;
    }
    std::puts("CONFIG_H_OK");
    return 0;
}
"""

SERVO_HARNESS_CC = """\
#include "mock_esp.h"
#include "servo_easing.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace {

int failures = 0;

void check(bool condition, const char* what, int line) {
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\\n", line, what);
        ++failures;
    }
}

#define CHECK(cond) check((cond), #cond, __LINE__)

uint32_t duty_from_physical(double logical, bool inverted = false, int trim = 0,
                            uint16_t pmin = 500, uint16_t pmax = 2500,
                            uint32_t freq = 50) {
    double value = std::clamp(logical, 0.0, 180.0);
    double physical = inverted ? (180.0 - value) : value;
    physical = std::clamp(physical + trim, 0.0, 180.0);
    const double pulse = pmin + (pmax - pmin) * (physical / 180.0);
    const double period = 1000000.0 / freq;
    const double max_duty = (1UL << 13) - 1UL;
    return static_cast<uint32_t>(std::lround(pulse * max_duty / period));
}

DualServoEasingConfig make_config() {
    DualServoEasingConfig cfg = {};
    cfg.timer = LEDC_TIMER_2;
    cfg.tilt_channel = LEDC_CHANNEL_2;
    cfg.pan_channel = LEDC_CHANNEL_3;
    cfg.duty_resolution = LEDC_TIMER_13_BIT;
    cfg.frequency_hz = 50;
    cfg.update_period_ms = 20;

    cfg.tilt.gpio = GPIO_NUM_1;
    cfg.tilt.min_deg = 45;
    cfg.tilt.max_deg = 135;
    cfg.tilt.home_deg = 90;
    cfg.tilt.min_pulse_us = 500;
    cfg.tilt.max_pulse_us = 2500;

    cfg.pan.gpio = GPIO_NUM_2;
    cfg.pan.min_deg = 20;
    cfg.pan.max_deg = 160;
    cfg.pan.home_deg = 90;
    cfg.pan.min_pulse_us = 500;
    cfg.pan.max_pulse_us = 2500;
    return cfg;
}

void check_duty(int channel, double logical, int line) {
    const uint32_t expected = duty_from_physical(logical);
    const int diff = std::abs(static_cast<int>(mock_esp::duty[channel]) -
                             static_cast<int>(expected));
    if (diff > 1) {
        std::fprintf(stderr, "FAIL line %d: channel %d duty %u expected ~%u (%.4f deg)\\n",
                     line, channel, mock_esp::duty[channel], expected, logical);
        ++failures;
    }
}

#define CHECK_DUTY(channel, logical) check_duty((channel), (logical), __LINE__)

void test_init_and_home() {
    mock_esp::reset();
    DualServoEasing servo;
    CHECK(servo.Init(make_config()) == ESP_OK);
    CHECK(servo.IsReady());
    CHECK(mock_esp::timer_config_count == 1);
    CHECK(mock_esp::timer_num == static_cast<int>(LEDC_TIMER_2));
    CHECK(mock_esp::timer_resolution == static_cast<int>(LEDC_TIMER_13_BIT));
    CHECK(mock_esp::timer_frequency == 50);
    CHECK(mock_esp::channel_config_count == 2);
    CHECK(mock_esp::gpio_for_channel[2] == 1);
    CHECK(mock_esp::gpio_for_channel[3] == 2);
    CHECK(mock_esp::timer_sel_for_channel[2] == static_cast<int>(LEDC_TIMER_2));
    CHECK(mock_esp::timer_sel_for_channel[3] == static_cast<int>(LEDC_TIMER_2));
    CHECK(mock_esp::timer_started);
    CHECK(mock_esp::timer_period_us == 20000);
    CHECK_DUTY(2, 90.0);
    CHECK_DUTY(3, 90.0);

    // Repeated Init is idempotent and must not reconfigure the timer.
    CHECK(servo.Init(make_config()) == ESP_OK);
    CHECK(mock_esp::timer_config_count == 1);
}

void test_clamp_and_immediate() {
    mock_esp::reset();
    DualServoEasing servo;
    CHECK(servo.Init(make_config()) == ESP_OK);

    servo.MoveTo(-100.0F, 999.0F, 0);
    CHECK_DUTY(2, 45.0);
    CHECK_DUTY(3, 160.0);

    servo.MoveTo(90.0F, 90.0F, 0);
    CHECK_DUTY(2, 90.0);
    CHECK_DUTY(3, 90.0);
}

void test_smoothstep_curve() {
    mock_esp::reset();
    DualServoEasing servo;
    CHECK(servo.Init(make_config()) == ESP_OK);

    servo.MoveTo(135.0F, 160.0F, 450);
    // t=0: still at the start position.
    mock_esp::fire_timer();
    CHECK_DUTY(2, 90.0);
    CHECK_DUTY(3, 90.0);

    struct Point {
        int64_t ms;
        double eased;
    };
    const Point points[] = {
        {112, 0.15625},   // smoothstep(0.25)
        {225, 0.5},       // smoothstep(0.5)
        {337, 0.84375},   // smoothstep(0.75)
    };
    for (const auto& point : points) {
        mock_esp::now_us = point.ms * 1000;
        mock_esp::fire_timer();
        const double tilt = 90.0 + (135.0 - 90.0) * point.eased;
        const double pan = 90.0 + (160.0 - 90.0) * point.eased;
        CHECK_DUTY(2, tilt);
        CHECK_DUTY(3, pan);
    }

    mock_esp::now_us = 450 * 1000;
    mock_esp::fire_timer();
    CHECK_DUTY(2, 135.0);
    CHECK_DUTY(3, 160.0);

    // Past the end the target remains stable.
    mock_esp::now_us = 1000 * 1000;
    mock_esp::fire_timer();
    CHECK_DUTY(2, 135.0);
    CHECK_DUTY(3, 160.0);
}

void test_interrupt_mid_motion() {
    mock_esp::reset();
    DualServoEasing servo;
    CHECK(servo.Init(make_config()) == ESP_OK);

    servo.MoveTo(135.0F, 160.0F, 450);
    mock_esp::now_us = 225 * 1000;
    mock_esp::fire_timer();
    CHECK_DUTY(2, 112.5);
    CHECK_DUTY(3, 125.0);

    // New target starts from the interpolated position (112.5 / 125.0).
    servo.MoveTo(45.0F, 20.0F, 450);
    mock_esp::now_us = 450 * 1000;
    mock_esp::fire_timer();
    CHECK_DUTY(2, 78.75);
    CHECK_DUTY(3, 72.5);

    mock_esp::now_us = 675 * 1000;
    mock_esp::fire_timer();
    CHECK_DUTY(2, 45.0);
    CHECK_DUTY(3, 20.0);
}

void test_inverted_and_trim() {
    mock_esp::reset();
    DualServoEasing servo;
    DualServoEasingConfig cfg = make_config();
    cfg.tilt.inverted = true;
    cfg.pan.trim_deg = 10;
    CHECK(servo.Init(cfg) == ESP_OK);
    CHECK_DUTY(2, 90.0);  // inverted 90 deg is still 90

    servo.MoveTo(45.0F, 90.0F, 0);
    const uint32_t expected_tilt = duty_from_physical(45.0, true, 0);
    const uint32_t expected_pan = duty_from_physical(90.0, false, 10);
    CHECK(std::abs(static_cast<int>(mock_esp::duty[2]) -
                   static_cast<int>(expected_tilt)) <= 1);
    CHECK(std::abs(static_cast<int>(mock_esp::duty[3]) -
                   static_cast<int>(expected_pan)) <= 1);
    CHECK(mock_esp::duty[2] != duty_from_physical(45.0));
    CHECK(mock_esp::duty[3] != duty_from_physical(90.0));
}

void test_invalid_configs() {
    mock_esp::reset();
    auto expect_invalid = [](const DualServoEasingConfig& cfg, const char* what, int line) {
        DualServoEasing servo;
        const esp_err_t err = servo.Init(cfg);
        if (err != ESP_ERR_INVALID_ARG) {
            std::fprintf(stderr, "FAIL line %d: %s returned %d\\n", line, what, err);
            ++failures;
        }
    };

#define EXPECT_INVALID(mutator)                       \\
    do {                                              \\
        mock_esp::reset();                            \\
        DualServoEasingConfig cfg = make_config();    \\
        mutator;                                      \\
        expect_invalid(cfg, #mutator, __LINE__);      \\
        CHECK(mock_esp::timer_config_count == 0);     \\
        CHECK(!mock_esp::timer_started);              \\
    } while (0)

    EXPECT_INVALID(cfg.timer = LEDC_TIMER_0);
    EXPECT_INVALID(cfg.tilt_channel = LEDC_CHANNEL_0);
    EXPECT_INVALID(cfg.pan_channel = LEDC_CHANNEL_0);
    EXPECT_INVALID(cfg.pan_channel = LEDC_CHANNEL_2);
    EXPECT_INVALID(cfg.frequency_hz = 0);
    EXPECT_INVALID(cfg.update_period_ms = 0);
    EXPECT_INVALID(cfg.tilt.gpio = GPIO_NUM_NC);
    EXPECT_INVALID(cfg.pan.gpio = cfg.tilt.gpio);
    EXPECT_INVALID(cfg.tilt.home_deg = 140);
    EXPECT_INVALID(cfg.tilt.max_deg = 190);
    EXPECT_INVALID(cfg.tilt.min_pulse_us = 400);
    EXPECT_INVALID(cfg.tilt.max_pulse_us = 3000);
    EXPECT_INVALID(cfg.tilt.min_pulse_us = cfg.tilt.max_pulse_us);
#undef EXPECT_INVALID
}

void test_destructor_stops_outputs() {
    mock_esp::reset();
    {
        DualServoEasing servo;
        CHECK(servo.Init(make_config()) == ESP_OK);
    }
    CHECK(mock_esp::timer_deleted);
    CHECK(mock_esp::stop_count == 2);
}

}  // namespace

int main() {
    test_init_and_home();
    test_clamp_and_immediate();
    test_smoothstep_curve();
    test_interrupt_mid_motion();
    test_inverted_and_trim();
    test_invalid_configs();
    test_destructor_stops_outputs();
    if (failures != 0) {
        std::fprintf(stderr, "%d servo host check(s) failed\\n", failures);
        return 1;
    }
    std::puts("SERVO_HOST_TESTS_OK");
    return 0;
}
"""


class DesktopRobotConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config_h = read_board_file("config.h")
        cls.board_cc = read_board_file("desktop_robot_s3_2_8.cc")
        cls.servo_h = read_board_file("servo_easing.h")
        cls.servo_cc = read_board_file("servo_easing.cc")
        cls.readme = read_board_file("README.md")
        cls.config_json = json.loads(read_board_file("config.json"))
        cls.kconfig = (ROOT / "main/Kconfig.projbuild").read_text(encoding="utf-8")
        cls.cmake = (ROOT / "main/CMakeLists.txt").read_text(encoding="utf-8")

    def test_config_json_and_registration_chain(self):
        cfg = self.config_json
        self.assertEqual(cfg["type"], BOARD)
        self.assertEqual(cfg["target"], "esp32s3")
        self.assertEqual(len(cfg["builds"]), 1)
        entry = cfg["builds"][0]
        self.assertEqual(entry["name"], BOARD)
        self.assertEqual(entry["sdkconfig_append"], ["CONFIG_LCD_ST7789_240X320=y"])
        self.assertEqual(build._get_reported_type(cfg), BOARD)
        self.assertEqual(build._get_reported_name(entry), BOARD)

        self.assertEqual(
            build._find_board_config_candidates(BOARD),
            ["CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8"],
        )
        self.assertTrue(
            build._board_config_symbol_exists("CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8")
        )
        self.assertTrue(
            build._symbol_supports_target("CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8", "esp32s3")
        )
        self.assertEqual(
            build._resolve_board_config(BOARD, "esp32s3", entry["sdkconfig_append"]),
            "CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8",
        )

        kconfig_block = re.search(
            r"^[ \t]*config BOARD_TYPE_DESKTOP_ROBOT_S3_2_8[ \t]*$(.*?)(?=^[ \t]*config[ \t]|^[ \t]*endchoice)",
            self.kconfig,
            re.MULTILINE | re.DOTALL,
        )
        self.assertIsNotNone(kconfig_block)
        self.assertIn("depends on IDF_TARGET_ESP32S3", kconfig_block.group(1))

        lcd_choice = re.search(
            r"^choice DISPLAY_LCD_TYPE\s*$(.*?)^endchoice",
            self.kconfig,
            re.MULTILINE | re.DOTALL,
        )
        self.assertIsNotNone(lcd_choice)
        self.assertIn("BOARD_TYPE_DESKTOP_ROBOT_S3_2_8", lcd_choice.group(1))

        cmake_block = re.search(
            r"elseif\(CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8\)(.*?)(?=\n\s*(?:elseif|else|endif))",
            self.cmake,
            re.DOTALL,
        )
        self.assertIsNotNone(cmake_block)
        self.assertIn('set(BOARD_DIR "desktop-robot-s3-2.8")', cmake_block.group(1))
        self.assertIn("font_noto_sans_basic_16_4", cmake_block.group(1))
        self.assertIn("font_material_symbols_16_4", cmake_block.group(1))
        self.assertIn("noto-color-emoji_32", cmake_block.group(1))

        self.assertIn(
            '${CMAKE_CURRENT_SOURCE_DIR}/boards/${BOARD_DIR}/*.cc',
            self.cmake,
        )
        declarations = re.findall(
            r"DECLARE_BOARD\(\s*(\w+)\s*\)",
            "\n".join(path.read_text(encoding="utf-8") for path in BOARD_DIR.glob("*")),
        )
        self.assertEqual(declarations, ["DesktopRobotS3Board"])

        option_defs = build._build_option_definitions(
            BOARD,
            "esp32s3",
            "CONFIG_BOARD_TYPE_DESKTOP_ROBOT_S3_2_8",
            entry,
        )
        display_option = next(defn for defn in option_defs if defn["key"] == "display_model")
        self.assertEqual(display_option["default"], "LCD_ST7789_240X320")
        self.assertEqual(
            {choice["value"] for choice in display_option["choices"]},
            {"LCD_ST7789_240X320", "LCD_ILI9341_240X320"},
        )

        # Selecting the alternative panel expands to a mutually exclusive choice.
        selected = build._normalize_build_options(
            option_defs, {"display_model": "LCD_ILI9341_240X320"}
        )
        fragment = build._build_options_sdkconfig(
            option_defs,
            selected,
            build._sdkconfig_assignments(entry["sdkconfig_append"]),
        )
        self.assertIn("CONFIG_LCD_ST7789_240X320=n", fragment)
        self.assertIn("CONFIG_LCD_ILI9341_240X320=y", fragment)

    def test_config_json_does_not_repeat_project_defaults(self):
        for option in self.config_json["builds"][0]["sdkconfig_append"]:
            key = option.split("=", 1)[0]
            self.assertNotIn(key, {"CONFIG_AUDIO_VAD_MODE", "CONFIG_AUDIO_VAD_MIN_NOISE_MS"})
            symbol = key.removeprefix("CONFIG_")
            self.assertRegex(self.kconfig, rf"(?m)^\s*config {re.escape(symbol)}\s*$")

    def test_pin_map_and_conflicts(self):
        pins = parse_pins(self.config_h)
        expected = {
            "kDisplayMosiPin": 47,
            "kDisplayClockPin": 21,
            "kDisplayDcPin": 40,
            "kDisplayResetPin": 45,
            "kDisplayCsPin": 41,
            "kDisplayBacklightPin": 42,
            "kAudioMicWsPin": 4,
            "kAudioMicSckPin": 5,
            "kAudioMicDinPin": 6,
            "kAudioSpeakerDoutPin": 7,
            "kAudioSpeakerBclkPin": 15,
            "kAudioSpeakerLrckPin": 16,
            "kAudioPaEnablePin": 8,
            "kTiltServoPin": 1,
            "kPanServoPin": 2,
            "kTouchPin": 17,
            "kBootButtonPin": 0,
            "kStatusLedPin": 48,
        }
        self.assertEqual(pins, expected)

        assigned = [pin for pin in pins.values() if pin is not None]
        self.assertEqual(len(assigned), len(set(assigned)), "GPIO conflict")

        reserved = {3, 19, 20, 43, 44, 46} | set(range(26, 38))
        for name, pin in pins.items():
            if pin is None:
                continue
            if name in {"kBootButtonPin", "kDisplayResetPin"}:
                continue
            self.assertNotIn(pin, reserved, name)
        self.assertEqual(pins["kBootButtonPin"], 0)
        self.assertEqual(pins["kDisplayResetPin"], 45)

        self.assertIn("AllAssignedPinsAreUnique", self.config_h)
        self.assertIn("NoPeripheralUsesSystemReservedPin", self.config_h)

        # README pin matrix stays in sync with config.h.
        readme_rows = {}
        for line in self.readme.splitlines():
            match = re.match(r"^\|\s*(\d+)\s*\|([^|]*)\|", line)
            if match:
                readme_rows[int(match.group(1))] = match.group(2)
        expected_keywords = {
            0: "BOOT",
            1: "Tilt",
            2: "Pan",
            4: "麦克风",
            5: "麦克风",
            6: "麦克风",
            7: "功放",
            8: "功放",
            15: "功放",
            16: "功放",
            17: "TTP223",
            21: "LCD",
            40: "LCD",
            41: "LCD",
            42: "背光",
            45: "LCD RST",
            47: "LCD",
            48: "LED",
        }
        for pin, keyword in expected_keywords.items():
            self.assertIn(pin, readme_rows, f"README pin table missing GPIO{pin}")
            self.assertIn(keyword, readme_rows[pin], f"README GPIO{pin} row")

    def test_ledc_and_servo_configuration(self):
        timer = parse_int(self.config_h, "kServoTimerId")
        tilt_channel = parse_int(self.config_h, "kTiltServoChannelId")
        pan_channel = parse_int(self.config_h, "kPanServoChannelId")
        resolution = parse_int(self.config_h, "kServoDutyResolutionBits")
        frequency = parse_int(self.config_h, "kServoTimerFrequencyHz")
        period = parse_int(self.config_h, "kServoUpdatePeriodMs")

        # PwmBacklight (main/boards/common/backlight.cc) owns timer 0 / channel 0.
        self.assertNotEqual(timer, 0)
        self.assertNotEqual(tilt_channel, 0)
        self.assertNotEqual(pan_channel, 0)
        self.assertNotEqual(tilt_channel, pan_channel)
        self.assertEqual((timer, tilt_channel, pan_channel), (2, 2, 3))
        self.assertEqual(resolution, 13)
        self.assertEqual(frequency, 50)
        self.assertEqual(period, 20)

        tilt = parse_limits(self.config_h, "kTiltServo")
        pan = parse_limits(self.config_h, "kPanServo")
        for axis in (tilt, pan):
            self.assertLess(axis["min"], axis["home"])
            self.assertLess(axis["home"], axis["max"])
            self.assertLessEqual(axis["max"], 180)
            self.assertGreaterEqual(axis["min"], 0)
        self.assertEqual(tilt, {"min": 45, "max": 135, "home": 90, "trim": 0, "inverted": False})
        self.assertEqual(pan, {"min": 20, "max": 160, "home": 90, "trim": 0, "inverted": False})

        min_pulse = parse_int(self.config_h, "kServoMinPulseUs")
        max_pulse = parse_int(self.config_h, "kServoMaxPulseUs")
        self.assertGreaterEqual(min_pulse, 500)
        self.assertLessEqual(max_pulse, 2500)
        self.assertLess(min_pulse, max_pulse)

        pose_pattern = re.compile(
            r'\{\s*"(\w+)"\s*,\s*([A-Za-z0-9_.]+|\d+\.\d+F)\s*,\s*([A-Za-z0-9_.]+|\d+\.\d+F)\s*\}'
        )
        poses = {}
        for emotion, tilt_expr, pan_expr in pose_pattern.findall(self.board_cc):
            tilt_value = tilt["home"] if tilt_expr == "kTiltServoHomeDeg" else float(tilt_expr.rstrip("F"))
            pan_value = pan["home"] if pan_expr == "kPanServoHomeDeg" else float(pan_expr.rstrip("F"))
            poses[emotion] = (tilt_value, pan_value)
            self.assertGreaterEqual(tilt_value, tilt["min"], emotion)
            self.assertLessEqual(tilt_value, tilt["max"], emotion)
            self.assertGreaterEqual(pan_value, pan["min"], emotion)
            self.assertLessEqual(pan_value, pan["max"], emotion)
        self.assertEqual(
            set(poses),
            {"neutral", "happy", "sad", "surprised", "thinking", "sleepy"},
        )

    def test_vad_kconfig_and_audio_engine(self):
        def kconfig_block(symbol: str) -> str:
            match = re.search(
                rf"^config {re.escape(symbol)}\s*$(.*?)(?=^\s*config\s|\Z)",
                self.kconfig,
                re.MULTILINE | re.DOTALL,
            )
            self.assertIsNotNone(match, symbol)
            return match.group(1)

        vad_mode = kconfig_block("AUDIO_VAD_MODE")
        self.assertRegex(vad_mode, r"(?m)^\s*int\s")
        self.assertRegex(vad_mode, r"(?m)^\s*range 0 4\s*$")
        self.assertRegex(vad_mode, r"(?m)^\s*default 0\s*$")
        self.assertRegex(vad_mode, r"(?m)^\s*depends on USE_AUDIO_PROCESSOR\s*$")

        vad_noise = kconfig_block("AUDIO_VAD_MIN_NOISE_MS")
        self.assertRegex(vad_noise, r"(?m)^\s*int\s")
        self.assertRegex(vad_noise, r"(?m)^\s*range 64 1000\s*$")
        self.assertRegex(vad_noise, r"(?m)^\s*default 100\s*$")
        self.assertRegex(vad_noise, r"(?m)^\s*depends on USE_AUDIO_PROCESSOR\s*$")

        engine = (ROOT / "main/audio/engines/afe_audio_engine.cc").read_text(encoding="utf-8")
        self.assertIn("CONFIG_AUDIO_VAD_MODE", engine)
        self.assertIn("CONFIG_AUDIO_VAD_MIN_NOISE_MS", engine)
        self.assertIn("VAD_MODE_0", engine)
        self.assertIn("vad_min_noise_ms = 100", engine)

    def test_audio_aec_and_amplifier_policy(self):
        self.assertNotIn("input_reference_ = true", self.board_cc)
        self.assertNotIn("USE_DEVICE_AEC", self.board_cc)
        self.assertIn("void EnableOutput(bool enable) override", self.board_cc)
        self.assertIn("ConfigureAmplifier();", self.board_cc)
        self.assertIn("output_on_", self.board_cc)
        self.assertIn("std::mutex amp_mutex_", self.board_cc)
        self.assertIn("UpdateAmplifierLocked", self.board_cc)
        self.assertIn("inactive_level", self.board_cc)
        self.assertNotIn("InitializePaControl", self.board_cc)
        # Touch button is active-high TTP223 with the configured long-press time.
        self.assertIn(
            "touch_button_(kTouchPin, true, kTouchLongPressMs, 0)",
            self.board_cc,
        )

    def test_shared_state_synchronization(self):
        servo_h = read_board_file("servo_easing.h")
        servo_cc = read_board_file("servo_easing.cc")
        self.assertIn("std::mutex state_mutex_", servo_h)
        self.assertNotIn("portMUX", servo_h)
        self.assertNotIn("portENTER_CRITICAL", servo_cc)
        self.assertIn("std::lock_guard<std::mutex> lock(state_mutex_)", servo_cc)
        # Server alert messages can call SetEmotion off the main task.
        self.assertIn("std::atomic<size_t> expression_index_", self.board_cc)
        self.assertIn("expression_index_.load(", self.board_cc)
        self.assertIn("expression_index_.store(", self.board_cc)


class TouchAndAmplifierSimulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config_h = read_board_file("config.h")
        cls.board_cc = read_board_file("desktop_robot_s3_2_8.cc")
        cls.long_press_ms = parse_int(cls.config_h, "kTouchLongPressMs")

    def test_short_and_long_press_order(self):
        # Model of the board's dispatch in HandleTouchShort/HandleTouchLong:
        # both callbacks are scheduled onto the main task, which re-reads state.
        def handle_short(state):
            if state == "Speaking":
                return "AbortSpeaking"
            if state == "Listening":
                return "StopListening"
            if state == "Idle":
                return "CycleExpression"
            return None

        def handle_long(state, muted):
            if state == "Idle":
                return (["SetMuted(false)"] if muted else []) + ["StartListening"], False
            if state in {"Speaking", "Listening", "Connecting", "Notifying"}:
                return ["ToggleMute"], not muted
            return [], muted

        self.assertEqual(handle_short("Speaking"), "AbortSpeaking")
        self.assertEqual(handle_short("Listening"), "StopListening")
        self.assertEqual(handle_short("Idle"), "CycleExpression")
        for state in ("Starting", "WifiConfiguring", "Upgrading", "Connecting", "Notifying"):
            self.assertIsNone(handle_short(state))

        actions, muted = handle_long("Idle", True)
        self.assertEqual(actions, ["SetMuted(false)", "StartListening"])
        self.assertFalse(muted)
        actions, muted = handle_long("Idle", False)
        self.assertEqual(actions, ["StartListening"])
        self.assertFalse(muted)

        for state in ("Speaking", "Listening", "Connecting", "Notifying"):
            actions, muted = handle_long(state, False)
            self.assertEqual(actions, ["ToggleMute"])
            self.assertTrue(muted)
            actions, muted = handle_long(state, True)
            self.assertEqual(actions, ["ToggleMute"])
            self.assertFalse(muted)
        for state in ("Starting", "WifiConfiguring", "Upgrading"):
            self.assertEqual(handle_long(state, False), ([], False))

        # A scheduled touch action must re-read state before acting. If the
        # device entered Speaking before the main task ran, short press aborts
        # instead of cycling the Idle expression.
        scheduled_state_at_press = "Idle"
        state_at_execution = "Speaking"
        self.assertEqual(scheduled_state_at_press, "Idle")
        self.assertEqual(handle_short(state_at_execution), "AbortSpeaking")
        self.assertEqual(handle_short(scheduled_state_at_press), "CycleExpression")

        # Source wiring: callbacks only schedule, and the switch bodies match.
        short_body = re.search(
            r"void HandleTouchShort\(\)\s*\{(.*?)\n    \}",
            self.board_cc,
            re.DOTALL,
        ).group(1)
        long_body = re.search(
            r"void HandleTouchLong\(\)\s*\{(.*?)\n    \}",
            self.board_cc,
            re.DOTALL,
        ).group(1)
        self.assertIn("AbortSpeaking", short_body)
        self.assertIn("StopListening", short_body)
        self.assertIn("CycleExpression", short_body)
        self.assertIn("StartListening", long_body)
        self.assertIn("SetMuted(!muted_)", long_body)
        self.assertIn(
            'touch_button_.OnClick([this]() {\n            Application::GetInstance().Schedule(',
            self.board_cc,
        )
        self.assertIn(
            'touch_button_.OnLongPress([this]() {\n            Application::GetInstance().Schedule(',
            self.board_cc,
        )
        self.assertIn("kTouchLongPressMs = 700", self.config_h)

    def test_debounce_and_long_press_boundaries(self):
        # Simplified model of a debounced, momentary-open TTP223 feeding
        # iot_button: raw edges must stay stable for debounce_ms; a long press
        # fires once at long_press_ms and suppresses the click on release.
        debounce_ms = 20

        def run(raw_edges):
            events = []
            stable = False
            raw_value = raw_edges[0][1]
            candidate_since = None
            pressed_at = None
            long_fired = False
            for time_ms, raw in raw_edges:
                if raw != raw_value:
                    raw_value = raw
                    candidate_since = time_ms
                if (
                    candidate_since is not None
                    and time_ms - candidate_since >= debounce_ms
                    and raw_value != stable
                ):
                    stable = raw_value
                    candidate_since = None
                    if stable:
                        pressed_at = time_ms
                        long_fired = False
                        events.append((time_ms, "press_down"))
                    elif pressed_at is not None:
                        if not long_fired:
                            events.append((time_ms, "click"))
                        events.append((time_ms, "press_up"))
                        pressed_at = None
                if (
                    pressed_at is not None
                    and not long_fired
                    and time_ms - pressed_at >= self.long_press_ms
                ):
                    long_fired = True
                    events.append((time_ms, "long_press"))
            return events, long_fired

        threshold = self.long_press_ms

        # 10 ms glitch is rejected.
        events, long_fired = run([(0, False), (100, True), (110, False), (300, False)])
        self.assertEqual([name for _, name in events], [])
        self.assertFalse(long_fired)

        # Chatter during press is debounced into one press/click.
        events, _ = run([
            (0, False),
            (100, True), (103, False), (106, True), (112, False), (120, True),
            (140, True),
            (340, False), (350, False), (355, True), (360, False), (380, False),
        ])
        clicks = [event for event in events if event[1] == "click"]
        downs = [event for event in events if event[1] == "press_down"]
        self.assertEqual(len(downs), 1)
        self.assertEqual(len(clicks), 1)

        # Hold threshold - 1 ms -> click, not long press.
        release_raw = 100 + threshold - 1
        events, long_fired = run([
            (0, False),
            (100, True), (120, True),
            (release_raw, False), (release_raw + debounce_ms, False),
            (release_raw + 100, False),
        ])
        self.assertIn("click", [name for _, name in events])
        self.assertFalse(long_fired)

        # Hold threshold -> exactly one long press, no click on release.
        events, long_fired = run([
            (0, False),
            (100, True), (120, True),
            (120 + threshold, True),
            (120 + threshold + 80, False),
            (120 + threshold + 100, False),
        ])
        self.assertEqual(sum(1 for _, name in events if name == "long_press"), 1)
        self.assertTrue(long_fired)
        self.assertNotIn("click", [name for _, name in events])

        # Longer hold still fires only one long press and no click.
        events, long_fired = run([
            (0, False),
            (100, True), (120, True),
            (120 + threshold, True),
            (120 + threshold + 300, True),
            (120 + threshold + 800, False),
            (120 + threshold + 820, False),
        ])
        self.assertEqual(sum(1 for _, name in events if name == "long_press"), 1)
        self.assertNotIn("click", [name for _, name in events])

    def test_amplifier_enable_gating(self):
        class AmpModel:
            def __init__(self, active_high: bool):
                self.active_high = active_high
                self.output_on = False
                self.muted = False
                self.level = None
                self.update()

            def update(self):
                enabled = self.output_on and not self.muted
                self.level = 1 if enabled == self.active_high else 0

            def enable_output(self, enabled: bool):
                self.output_on = enabled
                self.update()

            def set_muted(self, muted: bool):
                self.muted = muted
                self.update()

        for active_high in (True, False):
            amp = AmpModel(active_high)
            inactive = 0 if active_high else 1
            active = 1 if active_high else 0
            # Boot/idle: output disabled -> amplifier off (no startup pop/hiss).
            self.assertEqual(amp.level, inactive)
            amp.enable_output(True)
            self.assertEqual(amp.level, active)
            amp.set_muted(True)
            self.assertEqual(amp.level, inactive)
            amp.set_muted(False)
            self.assertEqual(amp.level, active)
            # AudioService power timeout disables output -> amplifier off.
            amp.enable_output(False)
            self.assertEqual(amp.level, inactive)
            # Output enabled while muted stays muted; unmute enables amp.
            amp.set_muted(True)
            amp.enable_output(True)
            self.assertEqual(amp.level, inactive)
            amp.set_muted(False)
            self.assertEqual(amp.level, active)
            amp.enable_output(False)
            self.assertEqual(amp.level, inactive)

        # Source checks for the mute PCM path and PA gating.
        self.assertIn("if (samples <= 0)", read_board_file("desktop_robot_s3_2_8.cc"))
        self.assertIn("silence_.assign", read_board_file("desktop_robot_s3_2_8.cc"))
        self.assertIn("output_on_.load", read_board_file("desktop_robot_s3_2_8.cc"))


@unittest.skipUnless(shutil.which("c++"), "requires a host C++ compiler")
class DesktopRobotHostCompileTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.directory.cleanup)
        cls.root = pathlib.Path(cls.directory.name)
        stubs = cls.root / "stubs"
        (stubs / "driver").mkdir(parents=True)
        (stubs / "freertos").mkdir(parents=True)
        (stubs / "driver/gpio.h").write_text(STUB_GPIO, encoding="utf-8")
        (stubs / "driver/ledc.h").write_text(STUB_LEDC, encoding="utf-8")
        (stubs / "esp_err.h").write_text(STUB_ESP_ERR, encoding="utf-8")
        (stubs / "esp_log.h").write_text(STUB_ESP_LOG, encoding="utf-8")
        (stubs / "esp_timer.h").write_text(STUB_ESP_TIMER, encoding="utf-8")
        (stubs / "freertos/FreeRTOS.h").write_text("#pragma once\n", encoding="utf-8")
        (stubs / "mock_esp.h").write_text(STUB_MOCK_H, encoding="utf-8")
        (stubs / "mock_esp.cc").write_text(STUB_MOCK_CC, encoding="utf-8")
        (stubs / "config_prefix.h").write_text(STUB_CONFIG_PREFIX, encoding="utf-8")
        cls.stubs = stubs

    def run_cc(self, args: list[str]) -> subprocess.CompletedProcess:
        result = subprocess.run(
            ["c++", *args],
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(
            result.returncode,
            0,
            msg=f"command failed: {args}\nstdout:\n{result.stdout}\nstderr:\n{result.stderr}",
        )
        return result

    def test_servo_easing_real_source(self):
        harness = self.root / "servo_harness.cc"
        harness.write_text(SERVO_HARNESS_CC, encoding="utf-8")
        executable = self.root / "servo_harness"
        self.run_cc([
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-I", str(self.stubs),
            "-I", str(BOARD_DIR),
            str(BOARD_DIR / "servo_easing.cc"),
            str(self.stubs / "mock_esp.cc"),
            str(harness),
            "-o", str(executable),
            "-pthread",
        ])
        run = subprocess.run(
            [str(executable)], capture_output=True, text=True, check=False
        )
        self.assertEqual(
            run.returncode,
            0,
            msg=f"host servo tests failed\nstdout:\n{run.stdout}\nstderr:\n{run.stderr}",
        )
        self.assertIn("SERVO_HOST_TESTS_OK", run.stdout)

    def test_config_h_static_asserts_compile(self):
        source = self.root / "config_check.cc"
        source.write_text(CONFIG_CHECK_CC, encoding="utf-8")
        for symbol in ("CONFIG_LCD_ST7789_240X320", "CONFIG_LCD_ILI9341_240X320"):
            executable = self.root / f"config_check_{symbol}"
            self.run_cc([
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-I", str(self.stubs),
                "-I", str(BOARD_DIR),
                "-include", str(self.stubs / "config_prefix.h"),
                f"-D{symbol}",
                str(source),
                "-o", str(executable),
            ])
            run = subprocess.run(
                [str(executable)], capture_output=True, text=True, check=False
            )
            self.assertEqual(run.returncode, 0, msg=run.stdout + run.stderr)
            self.assertIn("CONFIG_H_OK", run.stdout)


if __name__ == "__main__":
    unittest.main()
