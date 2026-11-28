#include "lateral_bench.h"
#include "board_config.h"
#include "sensor_bench.h"
#include "driver/rmt_tx.h"
#include "esp_random.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "soc/gpio_sig_map.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum {
    PWM_RESOLUTION_HZ = 1000000,
    PWM_FREQUENCY_HZ = 10000,
    PWM_PERIOD_TICKS = PWM_RESOLUTION_HZ / PWM_FREQUENCY_HZ,
    SCOPE_BLOCK_CYCLES = 40,
    SCOPE_DURATION_MS = 4000,
    DRIVE_BLOCK_CYCLES = 10,
    DRIVE_MAX_MS = 500,
    DRIVE_MIN_MS = 100,
    DRIVE_ARM_MS = 1500,
    SCOPE_ARM_MS = 10000,
    RMT_MEMORY_SYMBOLS = 48,
    RADIO_TOKEN_MASK = 0xffffff,
};

static const struct {
    const char *name;
    gpio_num_t gpio;
} outputs[] = {
    {"1 R", REII_LATERAL_M1_RPWM_GPIO},
    {"1 L", REII_LATERAL_M1_LPWM_GPIO},
    {"2 R", REII_LATERAL_M2_RPWM_GPIO},
    {"2 L", REII_LATERAL_M2_LPWM_GPIO},
};

typedef enum { IDLE, SCOPE_ARMED, DRIVE_ARMED, SCOPE_RUNNING, DRIVE_RUNNING } lateral_state;
static lateral_state state;
static rmt_encoder_handle_t pwm_encoder;
static rmt_channel_handle_t pwm_channel;
static rmt_symbol_word_t pwm_symbols[SCOPE_BLOCK_CYCLES];
static gpio_num_t active_gpio;
static lateral_enable_output enable_output;
static void *enable_context;
static int enable_level = -1;
static int64_t deadline_us;
static int64_t pulse_start_us;
static bool drive_count_valid;
static int drive_start_count;

static struct {
    uint32_t run;
    uint32_t token;
    uint16_t arm_sequence;
    uint16_t duration_ms;
    uint16_t elapsed_ms;
    uint8_t settings;
    uint8_t duty;
    reii_lat_status phase;
    int64_t delta;
    bool delta_valid;
} radio_pulse;
static uint32_t radio_token;

static bool write_enable(bool high)
{
    if (!enable_output) {
        return true;
    }
    const bool ok = enable_output(enable_context, high);
    enable_level = ok ? (int)high : -1;
    return ok;
}

static const char *enable_label(void)
{
    if (!enable_output) {
        return "unmapped";
    }
    if (enable_level < 0) {
        return "unknown";
    }
    return enable_level ? "1" : "0";
}

static void idle_pin(gpio_num_t gpio)
{
    /* Preload the low level before routing the pin back from RMT. */
    gpio_set_level(gpio, 0);
    esp_rom_gpio_connect_out_signal(gpio, SIG_GPIO_OUT_IDX, false, false);
    gpio_set_direction(gpio, GPIO_MODE_INPUT_OUTPUT);
}

void lateral_bench_init(void)
{
    gpio_config_t pins = {.mode = GPIO_MODE_INPUT_OUTPUT, .pull_down_en = GPIO_PULLDOWN_ENABLE};
    for (size_t i = 0; i < sizeof outputs / sizeof outputs[0]; ++i) {
        const gpio_num_t gpio = outputs[i].gpio;
        gpio_set_level(gpio, 0);
        pins.pin_bit_mask |= 1ULL << gpio;
    }
    const rmt_copy_encoder_config_t copy = {};
    esp_err_t status = gpio_config(&pins);
    if (status == ESP_OK) {
        for (size_t i = 0; i < sizeof outputs / sizeof outputs[0]; ++i) {
            idle_pin(outputs[i].gpio);
        }
        status = rmt_new_copy_encoder(&copy, &pwm_encoder);
    }
    if (status != ESP_OK) {
        printf("LAT_ERROR,setup,%s\n", esp_err_to_name(status));
    }
    puts("LAT_READY,HELP for USB bench commands");
}

bool lateral_bench_configure_enable(lateral_enable_output output, void *context)
{
    enable_output = output;
    enable_context = context;
    return write_enable(false);
}

static bool pwm_pins_low(void)
{
    for (size_t i = 0; i < sizeof outputs / sizeof outputs[0]; ++i) {
        if (gpio_get_level(outputs[i].gpio) != 0) {
            return false;
        }
    }
    return true;
}

uint8_t lateral_bench_flags(void)
{
    const uint8_t pwm = pwm_pins_low() ? REII_LAT_PWM_LOW : 0;
    const uint8_t enable = enable_output ? REII_LAT_ENABLE_MAPPED : 0;
    return pwm | enable | (enable && enable_level == 0 ? REII_LAT_ENABLE_LOW : 0);
}

bool lateral_bench_radio_active(void)
{
    return radio_pulse.phase == REII_LAT_ARMED || radio_pulse.phase == REII_LAT_RUNNING;
}

bool lateral_bench_radio_running(void)
{
    return radio_pulse.phase == REII_LAT_RUNNING;
}

static void report_levels(const char *event, const char *detail)
{
    printf("%s,levels=%d/%d/%d/%d,enable=%s%s\n", event,
           gpio_get_level(outputs[0].gpio), gpio_get_level(outputs[1].gpio),
           gpio_get_level(outputs[2].gpio), gpio_get_level(outputs[3].gpio), enable_label(), detail);
}

static void stop_burst(const char *event, bool completed)
{
    const bool wireless = lateral_bench_radio_active();
    const bool drove_motor = state == DRIVE_RUNNING;
    const int64_t ended_us = esp_timer_get_time();
    if (pwm_channel) {
        idle_pin(active_gpio);
    }
    int end_count;
    const bool count_valid = completed && drove_motor && drive_count_valid && sensor_bench_lateral_count(&end_count);
    const int64_t delta = count_valid ? (int64_t)end_count - drive_start_count : 0;
    const bool enable_off = write_enable(false);
    if (!enable_off && !wireless) {
        puts("LAT_ERROR,enable_disable");
    }
    esp_err_t status = ESP_OK;
    if (pwm_channel) {
        status = rmt_disable(pwm_channel);
        if (status == ESP_OK) {
            status = rmt_del_channel(pwm_channel);
        }
        idle_pin(active_gpio);
        pwm_channel = NULL;
        if (status != ESP_OK) {
            pwm_encoder = NULL;
            if (!wireless) {
                printf("LAT_ERROR,stop,%s\n", esp_err_to_name(status));
            }
        }
    }
    state = IDLE;
    if (wireless) {
        if (!enable_off || status != ESP_OK || !pwm_pins_low()) {
            radio_pulse.phase = REII_LAT_LOW_UNCONFIRMED;
        } else {
            radio_pulse.phase = completed ? REII_LAT_COMPLETE : REII_LAT_STOPPED;
        }
        const int64_t elapsed_ms = completed ? (ended_us - pulse_start_us + 500) / 1000 : 0;
        radio_pulse.elapsed_ms = elapsed_ms > 0 && elapsed_ms <= UINT16_MAX ? (uint16_t)elapsed_ms : 0;
        radio_pulse.delta = delta;
        radio_pulse.delta_valid = count_valid;
        return;
    }
    char detail[32] = "";
    if (drove_motor && completed) {
        if (count_valid) {
            snprintf(detail, sizeof detail, ",delta=%" PRId64, delta);
        } else {
            strcpy(detail, ",delta=-");
        }
    }
    report_levels(event, detail);
}

static reii_lat_status arm_outputs(bool powered, bool enable_on_arm)
{
    if (state != IDLE) {
        return REII_LAT_BUSY;
    }
    if (!pwm_encoder || !pwm_pins_low()) {
        return REII_LAT_NOT_READY;
    }
    if (powered && !enable_output) {
        return REII_LAT_UNMAPPED;
    }
    if (!write_enable(enable_on_arm)) {
        return REII_LAT_LOW_UNCONFIRMED;
    }
    state = powered ? DRIVE_ARMED : SCOPE_ARMED;
    deadline_us = esp_timer_get_time() + 1000LL * (enable_on_arm ? SCOPE_ARM_MS : DRIVE_ARM_MS);
    return REII_LAT_ARMED;
}

static void arm_usb(bool powered)
{
    switch (arm_outputs(powered, !powered)) {
    case REII_LAT_ARMED: report_levels(powered ? "LAT_DRIVE_ARMED" : "LAT_ENABLED", ""); break;
    case REII_LAT_BUSY: puts("LAT_BUSY"); break;
    case REII_LAT_UNMAPPED: puts("LAT_BLOCKED,enable_unmapped"); break;
    case REII_LAT_NOT_READY: puts("LAT_ERROR,outputs_not_ready"); break;
    default: puts("LAT_ERROR,enable_write"); break;
    }
}

static bool start_burst(size_t index, unsigned duty, unsigned duration_ms, bool powered)
{
    const bool wireless = lateral_bench_radio_active();
    if (state != (powered ? DRIVE_ARMED : SCOPE_ARMED)) {
        if (!wireless) {
            puts(pwm_channel ? "LAT_BUSY" : "LAT_BLOCKED,disabled");
        }
        return false;
    }

    const size_t cycles = powered || wireless ? DRIVE_BLOCK_CYCLES : SCOPE_BLOCK_CYCLES;
    const unsigned high = PWM_PERIOD_TICKS * duty / 100;
    for (size_t i = 0; i < cycles; ++i) {
        pwm_symbols[i] = (rmt_symbol_word_t){
            .level0 = 1, .duration0 = high,
            .level1 = 0, .duration1 = PWM_PERIOD_TICKS - high,
        };
    }

    const gpio_num_t gpio = outputs[index].gpio;
    const rmt_tx_channel_config_t config = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_RESOLUTION_HZ,
        .mem_block_symbols = RMT_MEMORY_SYMBOLS,
        .trans_queue_depth = 1,
    };
    const rmt_transmit_config_t transmit = {
        .loop_count = duration_ms * (PWM_FREQUENCY_HZ / 1000) / cycles,
        .flags.eot_level = 0,
    };
    rmt_channel_handle_t channel = NULL;
    esp_err_t status = rmt_new_tx_channel(&config, &channel);
    if (status == ESP_OK) {
        status = rmt_enable(channel);
        if (status == ESP_OK) {
            active_gpio = gpio;
            pwm_channel = channel;
            if (powered) {
                drive_count_valid = sensor_bench_lateral_count(&drive_start_count);
            }
            pulse_start_us = esp_timer_get_time();
            deadline_us = pulse_start_us + 1000LL * duration_ms;
            status = rmt_transmit(channel, pwm_encoder, pwm_symbols, cycles * sizeof pwm_symbols[0], &transmit);
        } else if (rmt_del_channel(channel) != ESP_OK) {
            pwm_encoder = NULL;
        }
    }
    if (status != ESP_OK) {
        idle_pin(gpio);
        if (!wireless) {
            printf("LAT_ERROR,start,%s\n", esp_err_to_name(status));
        }
        stop_burst("LAT_DISABLED", false);
        return false;
    }
    if ((powered || wireless) && !write_enable(true)) {
        if (!wireless) {
            puts("LAT_ERROR,enable_write");
        }
        stop_burst("LAT_DISABLED", false);
        return false;
    }
    state = powered ? DRIVE_RUNNING : SCOPE_RUNNING;
    if (!wireless) {
        printf("%s,%s,gpio=%d,hz=%d,duty=%u,ms=%u\n", powered ? "LAT_JOG" : "LAT_PWM",
               outputs[index].name, gpio, PWM_FREQUENCY_HZ, duty, duration_ms);
    }
    return true;
}

bool lateral_bench_active(void)
{
    return state != IDLE;
}

void lateral_bench_poll(void)
{
    if (lateral_bench_active() && esp_timer_get_time() >= deadline_us) {
        const bool wireless = lateral_bench_radio_active();
        stop_burst(state == DRIVE_RUNNING ? "LAT_JOG_DONE" : (pwm_channel ? "LAT_DONE" : "LAT_DISARMED"),
                   pwm_channel != NULL);
        if (!wireless) {
            fflush(stdout);
        }
    }
}

void lateral_bench_abort_radio(void)
{
    if (lateral_bench_radio_active()) {
        stop_burst("LAT_STOPPED", false);
    }
}

static reii_lat_status arm_radio(const reii_rf_frame *request, uint8_t reply[3])
{
    const uint8_t settings = request->data[1];
    const uint8_t duty = request->data[2];
    const bool powered = !(settings & REII_LAT_SCOPE);
    const unsigned duration_ms = request->data[3] + ((settings & REII_LAT_DURATION_HIGH) ? 256U : 0U);
    if ((settings & ~REII_LAT_SETTINGS_MASK) || duty < 10 || duty > (powered ? 50 : 90)
        || duration_ms < DRIVE_MIN_MS || duration_ms > DRIVE_MAX_MS) {
        return REII_LAT_BAD_REQUEST;
    }
    const reii_lat_status result = arm_outputs(powered, false);
    if (result != REII_LAT_ARMED) {
        return result;
    }
    if (radio_token == 0) {
        radio_token = esp_random() & RADIO_TOKEN_MASK;
    }
    radio_token = (radio_token % RADIO_TOKEN_MASK) + 1;
    radio_pulse.run = request->run;
    radio_pulse.token = radio_token;
    radio_pulse.arm_sequence = (uint16_t)request->seq;
    radio_pulse.phase = REII_LAT_ARMED;
    radio_pulse.settings = settings;
    radio_pulse.duty = duty;
    radio_pulse.duration_ms = (uint16_t)duration_ms;
    radio_pulse.elapsed_ms = 0;
    radio_pulse.delta_valid = false;
    reply[0] = (uint8_t)radio_token;
    reply[1] = (uint8_t)(radio_token >> 8);
    reply[2] = (uint8_t)(radio_token >> 16);
    return REII_LAT_ARMED;
}

reii_lat_status lateral_bench_radio_command(const reii_rf_frame *request, uint8_t reply[3])
{
    const uint8_t operation = request->data[0];
    const uint32_t argument = (uint32_t)request->data[1] | ((uint32_t)request->data[2] << 8)
        | ((uint32_t)request->data[3] << 16);
    const bool owns_pulse = argument != 0 && radio_pulse.run == request->run && radio_pulse.token == argument;
    switch (operation) {
    case REII_LAT_INFO:
        if (argument != 0) {
            return REII_LAT_BAD_REQUEST;
        }
        if (state != IDLE) {
            return REII_LAT_BUSY;
        }
        reply[0] = REII_LATERAL_BENCH_VERSION;
        reply[1] = lateral_bench_flags();
        return pwm_encoder ? REII_LAT_OK : REII_LAT_NOT_READY;
    case REII_LAT_STOP:
        if (argument != 0) {
            return REII_LAT_BAD_REQUEST;
        }
        if (state != IDLE && !lateral_bench_radio_active()) {
            return REII_LAT_BUSY;
        }
        lateral_bench_abort_radio();
        if (!write_enable(false) || !pwm_pins_low()) {
            return REII_LAT_LOW_UNCONFIRMED;
        }
        reply[0] = lateral_bench_flags();
        return REII_LAT_OK;
    case REII_LAT_ARM:
        return arm_radio(request, reply);
    case REII_LAT_START: {
        const uint16_t next = radio_pulse.arm_sequence == UINT16_MAX ? 1 : radio_pulse.arm_sequence + 1;
        if (!owns_pulse || radio_pulse.phase != REII_LAT_ARMED || request->seq != next) {
            return REII_LAT_DISARMED;
        }
        const bool powered = !(radio_pulse.settings & REII_LAT_SCOPE);
        if (!start_burst(radio_pulse.settings & REII_LAT_OUTPUT_MASK, radio_pulse.duty,
                         radio_pulse.duration_ms, powered)) {
            lateral_bench_abort_radio();
            return REII_LAT_START_FAILED;
        }
        radio_pulse.phase = REII_LAT_RUNNING;
        reply[0] = radio_pulse.settings;
        reply[1] = radio_pulse.duty;
        reply[2] = (uint8_t)radio_pulse.duration_ms;
        return REII_LAT_RUNNING;
    }
    case REII_LAT_RESULT:
        if (!owns_pulse) {
            return REII_LAT_DISARMED;
        }
        reply[0] = lateral_bench_flags();
        reply[1] = (uint8_t)radio_pulse.elapsed_ms;
        reply[2] = (uint8_t)(radio_pulse.elapsed_ms >> 8);
        return radio_pulse.phase;
    case REII_LAT_COUNT: {
        if (!owns_pulse || radio_pulse.phase != REII_LAT_COMPLETE) {
            return REII_LAT_DISARMED;
        }
        if (!radio_pulse.delta_valid || radio_pulse.delta < -8388608 || radio_pulse.delta > 8388607) {
            return REII_LAT_NO_COUNT;
        }
        const uint32_t bits = (uint32_t)radio_pulse.delta;
        reply[0] = (uint8_t)bits;
        reply[1] = (uint8_t)(bits >> 8);
        reply[2] = (uint8_t)(bits >> 16);
        return REII_LAT_OK;
    }
    default:
        return REII_LAT_BAD_REQUEST;
    }
}

static void handle_start(const char *command)
{
    const bool powered = strncmp(command, "JOG ", 4) == 0;
    const char *selection = command + (powered ? 4 : 0);
    if (strlen(selection) >= 3) {
        for (size_t i = 0; i < sizeof outputs / sizeof outputs[0]; ++i) {
            if (strncmp(selection, outputs[i].name, 3) != 0) {
                continue;
            }
            unsigned duty = 50;
            unsigned duration = SCOPE_DURATION_MS;
            int used = 0;
            const char *settings = selection + 3;
            if (powered) {
                if (*settings != ' ' || sscanf(settings, " %2u %3u%n", &duty, &duration, &used) != 2 || settings[used] != '\0'
                    || duty < 10 || duty > 50 || duration < DRIVE_MIN_MS || duration > DRIVE_MAX_MS) {
                    break;
                }
            } else if (*settings != '\0'
                       && (*settings != ' ' || sscanf(settings, " %2u%n", &duty, &used) != 1 || settings[used] != '\0'
                           || duty < 10 || duty > 90)) {
                break;
            }
            start_burst(i, duty, duration, powered);
            return;
        }
    }
    puts("LAT_ERROR,invalid_request");
    if (state == DRIVE_ARMED || state == SCOPE_ARMED) {
        stop_burst("LAT_DISABLED", false);
    }
}

bool lateral_bench_command(const char *line)
{
    if (lateral_bench_radio_active() && strncmp(line, "LAT ", 4) == 0
        && strcmp(line, "LAT STATUS") != 0 && strcmp(line, "LAT STOP") != 0 && strcmp(line, "LAT DISABLE") != 0) {
        puts("LAT_BUSY");
    } else if (strcmp(line, "LAT ENABLE") == 0) {
        arm_usb(false);
    } else if (strcmp(line, "LAT ARM DRIVE") == 0) {
        arm_usb(true);
    } else if (strcmp(line, "LAT DISABLE") == 0 || strcmp(line, "LAT STOP") == 0) {
        const char *event = strcmp(line, "LAT STOP") == 0 ? "LAT_STOPPED" : "LAT_DISABLED";
        const bool wireless = lateral_bench_radio_active();
        stop_burst(event, false);
        if (wireless) {
            report_levels(event, "");
        }
    } else if (strcmp(line, "LAT STATUS") == 0) {
        if (pwm_channel) {
            printf("LAT_ACTIVE,gpio=%d,enable=%s\n", active_gpio, enable_label());
        } else {
            report_levels(state == IDLE ? "LAT_IDLE" : "LAT_ARMED", "");
        }
    } else if (strcmp(line, "HELP") == 0) {
        puts("ENC | ENC ZERO | SENS INFO | LAT MAP 3 | LAT ENABLE | LAT <1/2> <R/L> [duty] | LAT STOP | LAT STATUS");
        puts("LAT ARM DRIVE | LAT JOG <1/2> <R/L> <duty> <ms>");
    } else if (strncmp(line, "LAT ", 4) == 0) {
        handle_start(line + 4);
    } else {
        return false;
    }
    return true;
}
