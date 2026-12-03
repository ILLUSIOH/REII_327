#include "lateral_bench.h"
#include "board_config.h"
#include "sensor_bench.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_rom_gpio.h"
#include "esp_timer.h"
#include "soc/gpio_sig_map.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    PWM_RESOLUTION_HZ = 1000000,
    PWM_FREQUENCY_HZ = 10000,
    PWM_PERIOD_TICKS = PWM_RESOLUTION_HZ / PWM_FREQUENCY_HZ,
    RAMP_RESOLUTION_HZ = 10000000,
    RAMP_PERIOD_TICKS = RAMP_RESOLUTION_HZ / PWM_FREQUENCY_HZ,
    RAMP_RISE_MS = 3000,
    RAMP_RISE_CYCLES = RAMP_RISE_MS * (PWM_FREQUENCY_HZ / 1000),
    RAMP_HOLD_SECONDS = 5,
    MOTOR_RAMP_HOLD_SECONDS = 8,
    SCOPE_BLOCK_CYCLES = 40,
    SCOPE_DURATION_MS = 4000,
    DRIVE_BLOCK_CYCLES = 10,
    DRIVE_MAX_MS = 500,
    MOTOR_RAMP_LINK_MS = DRIVE_MAX_MS,
    DRIVE_MIN_MS = 100,
    DRIVE_ARM_MS = 1500,
    SCOPE_ARM_MS = 10000,
    RMT_MEMORY_SYMBOLS = 48,
    RADIO_TOKEN_MASK = 0xffffff,
    MOTION_VERSION = 3,
    MOTION_LEASE_MS = 100,
    MOTION_UPDATE_US = 20000,
    MOTION_STALL_US = 1500000,
    MOTION_MAX_US = 90000000,
    MOTION_MAX_DUTY = 512,
    MOTION_RATE_STEP = 4,
    MOTION_ACCEL_CPS2 = 400,
    MOTION_POSITION_TOLERANCE = 2,
    MOTION_DIRECTION_TOLERANCE = 4,
    MOTION_COUNT_MIN = -8388608,
    MOTION_COUNT_MAX = 8388607,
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

typedef enum { IDLE, SCOPE_ARMED, DRIVE_ARMED, SCOPE_RUNNING, DRIVE_RUNNING, RADIO_ENABLE_TEST, MOTION_RUNNING } lateral_state;
typedef struct {
    unsigned peak_ticks;
    size_t hold_cycles;
} scope_ramp_profile;

static lateral_state state;
static rmt_encoder_handle_t pwm_encoder;
static rmt_encoder_handle_t ramp_encoder;
static rmt_channel_handle_t pwm_channel;
static rmt_symbol_word_t pwm_symbols[SCOPE_BLOCK_CYCLES];
static scope_ramp_profile ramp_profile;
static gpio_num_t active_gpio;
static lateral_enable_output enable_output;
static void *enable_context;
static int enable_level = -1;
static int64_t deadline_us;
static uint32_t enable_hold_run;
static int64_t pulse_start_us;
static bool drive_count_valid;
static int drive_start_count;

static struct {
    uint32_t run;
    uint32_t token;
    uint16_t arm_sequence;
    uint16_t keep_sequence;
    uint16_t duration_ms;
    uint16_t elapsed_ms;
    uint8_t settings;
    uint8_t duty;
    reii_lat_status phase;
    int64_t keep_deadline_us;
    int64_t delta;
    bool delta_valid;
} radio_pulse;
static uint32_t radio_token;
static struct {
    uint32_t run;
    uint16_t sequence;
    uint16_t limit;
    uint16_t distance;
    int start_count;
    int encoder_sign;
    int direction;
    int raw_count;
    int position;
    int furthest;
    float rate;
    float requested_rate;
    float measured_rate;
    float duty;
    int64_t sample_us;
    int64_t progress_us;
    int64_t lease_us;
    bool armed;
    reii_lat_status result;
} motion;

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

static size_t IRAM_ATTR encode_scope_ramp(const void *data, size_t data_size,
                                        size_t written, size_t available,
                                        rmt_symbol_word_t *symbols, bool *done, void *arg)
{
    (void)data_size;
    (void)arg;
    const scope_ramp_profile *profile = data;
    const size_t fall_start = RAMP_RISE_CYCLES + profile->hold_cycles;
    const size_t total_cycles = fall_start + RAMP_RISE_CYCLES;
    const size_t remaining = total_cycles - written;
    const size_t count = available < remaining ? available : remaining;
    for (size_t i = 0; i < count; ++i) {
        const size_t cycle = written + i;
        size_t progress = RAMP_RISE_CYCLES - 1;
        if (cycle < RAMP_RISE_CYCLES) {
            progress = cycle;
        } else if (cycle >= fall_start) {
            progress = total_cycles - 1 - cycle;
        }
        unsigned high = (profile->peak_ticks * progress + (RAMP_RISE_CYCLES - 1) / 2) / (RAMP_RISE_CYCLES - 1);
        if (high == RAMP_PERIOD_TICKS && (cycle < RAMP_RISE_CYCLES || cycle >= fall_start)) {
            --high;
        }
        const bool full_duty = high == RAMP_PERIOD_TICKS;
        /* A zero duration ends an RMT stream. Use two intervals at the same level for 0% and 100%. */
        const unsigned first = high && !full_duty ? high : 1;
        symbols[i] = (rmt_symbol_word_t){
            .level0 = high != 0, .duration0 = first,
            .level1 = full_duty, .duration1 = RAMP_PERIOD_TICKS - first,
        };
    }
    *done = count == remaining;
    return count;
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
    } else {
        const rmt_simple_encoder_config_t ramp = {.callback = encode_scope_ramp, .min_chunk_size = 1};
        status = rmt_new_simple_encoder(&ramp, &ramp_encoder);
        if (status != ESP_OK) {
            printf("LAT_ERROR,ramp_setup,%s\n", esp_err_to_name(status));
        }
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
    return state == MOTION_RUNNING || state == RADIO_ENABLE_TEST
        || radio_pulse.phase == REII_LAT_ARMED || radio_pulse.phase == REII_LAT_RUNNING;
}

bool lateral_bench_radio_running(void)
{
    return state == MOTION_RUNNING || radio_pulse.phase == REII_LAT_RUNNING;
}

static bool motion_count(int *raw)
{
    return sensor_bench_lateral_count(raw) && *raw >= MOTION_COUNT_MIN && *raw <= MOTION_COUNT_MAX;
}

static void motion_reply(uint8_t reply[3])
{
    const uint32_t raw = (uint32_t)motion.raw_count;
    reply[0] = (uint8_t)raw;
    reply[1] = (uint8_t)(raw >> 8);
    reply[2] = (uint8_t)(raw >> 16);
}

static bool motion_new_sequence(const reii_rf_frame *request)
{
    const uint16_t distance = (uint16_t)(request->seq - motion.sequence);
    return request->seq && request->seq <= UINT16_MAX && distance && distance < 0x8000;
}

static void stop_motion(reii_lat_status reason)
{
    idle_pin(active_gpio);
    const bool enable_off = write_enable(false);
    const esp_err_t stopped = ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, 0);
    idle_pin(active_gpio);
    motion.result = enable_off && stopped == ESP_OK && pwm_pins_low() ? reason : REII_LAT_LOW_UNCONFIRMED;
    if (motion.result != REII_LAT_COMPLETE && motion.result != REII_LAT_STOPPED) {
        motion.armed = false;
    }
    state = IDLE;
}

static reii_lat_status start_motion(int direction, uint16_t distance, unsigned rate)
{
    if (!enable_output) {
        return REII_LAT_UNMAPPED;
    }
    if (!write_enable(false) || !pwm_pins_low()) {
        return REII_LAT_LOW_UNCONFIRMED;
    }
    if (!motion_count(&motion.raw_count)) {
        return REII_LAT_NO_COUNT;
    }
    const int end_count = motion.raw_count + direction * motion.encoder_sign * distance;
    if (distance > motion.limit || end_count < MOTION_COUNT_MIN || end_count > MOTION_COUNT_MAX) {
        return REII_LAT_POSITION_LIMIT;
    }
    if (distance <= MOTION_POSITION_TOLERANCE) {
        return REII_LAT_COMPLETE;
    }
    motion.direction = direction;
    active_gpio = motion.direction > 0 ? REII_LATERAL_M1_RPWM_GPIO : REII_LATERAL_M1_LPWM_GPIO;
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_1, .freq_hz = PWM_FREQUENCY_HZ, .clk_cfg = LEDC_AUTO_CLK,
    };
    const ledc_channel_config_t channel = {
        .gpio_num = active_gpio, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = LEDC_CHANNEL_3,
        .timer_sel = LEDC_TIMER_1, .duty = 0,
    };
    if (ledc_timer_config(&timer) != ESP_OK || ledc_channel_config(&channel) != ESP_OK) {
        idle_pin(active_gpio);
        return REII_LAT_START_FAILED;
    }
    state = MOTION_RUNNING;
    if (gpio_input_enable(active_gpio) != ESP_OK) {
        stop_motion(REII_LAT_START_FAILED);
        return motion.result;
    }
    if (!write_enable(true)) {
        stop_motion(REII_LAT_ENABLE_HIGH_UNCONFIRMED);
        return motion.result;
    }

    motion.start_count = motion.raw_count;
    motion.position = 0;
    motion.furthest = 0;
    motion.distance = distance;
    motion.rate = (float)rate;
    motion.requested_rate = 0;
    motion.measured_rate = 0;
    motion.duty = 0;
    motion.sample_us = motion.progress_us = esp_timer_get_time();
    motion.lease_us = motion.sample_us + MOTION_LEASE_MS * 1000LL;
    deadline_us = motion.sample_us + MOTION_MAX_US;
    return REII_LAT_RUNNING;
}

static void poll_motion(int64_t now)
{
    if (now >= motion.lease_us) {
        stop_motion(REII_LAT_LINK_EXPIRED);
        return;
    }
    if (now >= deadline_us) {
        stop_motion(REII_LAT_STOPPED);
        return;
    }
    const int64_t elapsed = now - motion.sample_us;
    if (elapsed < MOTION_UPDATE_US) {
        return;
    }
    if (!motion_count(&motion.raw_count)) {
        stop_motion(REII_LAT_NO_COUNT);
        return;
    }
    const int position = (motion.raw_count - motion.start_count) * motion.encoder_sign;
    if (abs(position) > motion.limit) {
        stop_motion(REII_LAT_POSITION_LIMIT);
        return;
    }
    const int progress = position * motion.direction;
    if (progress + MOTION_DIRECTION_TOLERANCE < motion.furthest) {
        stop_motion(REII_LAT_WRONG_DIRECTION);
        return;
    }
    const int remaining = motion.distance - progress;
    if (remaining <= MOTION_POSITION_TOLERANCE) {
        stop_motion(REII_LAT_COMPLETE);
        return;
    }
    if (progress > motion.furthest) {
        motion.furthest = progress;
        motion.progress_us = now;
    } else if (now - motion.progress_us >= MOTION_STALL_US) {
        stop_motion(REII_LAT_NO_PROGRESS);
        return;
    }
    const float seconds = (float)elapsed / 1000000.0f;
    const float rate = (float)((position - motion.position) * motion.direction) / seconds;
    motion.measured_rate = (3.0f * motion.measured_rate + rate) / 4.0f;
    const float stopping_rate = sqrtf(2.0f * MOTION_ACCEL_CPS2 * remaining);
    motion.requested_rate = fminf(fminf(motion.rate, stopping_rate), motion.requested_rate + MOTION_ACCEL_CPS2 * seconds);
    motion.duty = fmaxf(0, fminf(MOTION_MAX_DUTY,
        motion.duty + 8.0f * (motion.requested_rate - motion.measured_rate) * seconds));
    motion.position = position;
    motion.sample_us = now;
    // The control task owns this channel. Update it directly without the LEDC fade service.
    if (ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3, (unsigned)motion.duty) != ESP_OK
        || ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_3) != ESP_OK) {
        stop_motion(REII_LAT_START_FAILED);
    }
}

static void report_levels(const char *event, const char *detail)
{
    printf("%s,levels=%d/%d/%d/%d,enable=%s%s\n", event,
           gpio_get_level(outputs[0].gpio), gpio_get_level(outputs[1].gpio),
           gpio_get_level(outputs[2].gpio), gpio_get_level(outputs[3].gpio), enable_label(), detail);
}

static void stop_burst(const char *event, bool completed)
{
    if (state == MOTION_RUNNING) {
        stop_motion(REII_LAT_STOPPED);
        return;
    }
    if (state == RADIO_ENABLE_TEST) {
        write_enable(false);
        enable_hold_run = 0;
        state = IDLE;
        return;
    }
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

static bool start_burst(size_t index, unsigned duty, unsigned duration_ms, bool powered,
                        bool ramp, bool ramp_enable)
{
    const bool wireless = lateral_bench_radio_active();
    if (state != (powered ? DRIVE_ARMED : SCOPE_ARMED)) {
        if (!wireless) {
            puts(pwm_channel ? "LAT_BUSY" : "LAT_BLOCKED,disabled");
        }
        return false;
    }

    const size_t cycles = powered || wireless ? DRIVE_BLOCK_CYCLES : SCOPE_BLOCK_CYCLES;
    if (ramp) {
        ramp_profile.peak_ticks = RAMP_PERIOD_TICKS * duty / 100;
        ramp_profile.hold_cycles = (duration_ms - 2 * RAMP_RISE_MS) * (PWM_FREQUENCY_HZ / 1000);
    } else {
        const unsigned high = PWM_PERIOD_TICKS * duty / 100;
        for (size_t i = 0; i < cycles; ++i) {
            pwm_symbols[i] = (rmt_symbol_word_t){
                .level0 = 1, .duration0 = high,
                .level1 = 0, .duration1 = PWM_PERIOD_TICKS - high,
            };
        }
    }

    const gpio_num_t gpio = outputs[index].gpio;
    const rmt_tx_channel_config_t config = {
        .gpio_num = gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = ramp ? RAMP_RESOLUTION_HZ : PWM_RESOLUTION_HZ,
        .mem_block_symbols = RMT_MEMORY_SYMBOLS,
        .trans_queue_depth = 1,
    };
    const rmt_transmit_config_t transmit = {
        .loop_count = ramp ? 0 : duration_ms * (PWM_FREQUENCY_HZ / 1000) / cycles,
        .flags.eot_level = 0,
    };
    rmt_channel_handle_t channel = NULL;
    esp_err_t status = rmt_new_tx_channel(&config, &channel);
    if (status == ESP_OK) {
        status = rmt_enable(channel);
        if (status == ESP_OK) {
            active_gpio = gpio;
            pwm_channel = channel;
            status = gpio_input_enable(gpio);
            if (status == ESP_OK && ramp_enable && !write_enable(true)) {
                status = ESP_FAIL;
            }
            if (status == ESP_OK) {
                if (powered) {
                    drive_count_valid = sensor_bench_lateral_count(&drive_start_count);
                }
                pulse_start_us = esp_timer_get_time();
                deadline_us = pulse_start_us + 1000LL * duration_ms;
                if (ramp) {
                    status = rmt_transmit(channel, ramp_encoder, &ramp_profile, sizeof ramp_profile, &transmit);
                } else {
                    status = rmt_transmit(channel, pwm_encoder, pwm_symbols, cycles * sizeof pwm_symbols[0], &transmit);
                }
            }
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
    if (!ramp && (powered || wireless) && !write_enable(true)) {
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
    if (!lateral_bench_active()) {
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (state == MOTION_RUNNING) {
        poll_motion(now);
    } else if (now >= deadline_us) {
        const bool wireless = lateral_bench_radio_active();
        stop_burst(state == DRIVE_RUNNING ? "LAT_JOG_DONE" : (pwm_channel ? "LAT_DONE" : "LAT_DISARMED"),
                   pwm_channel != NULL);
        if (!wireless) {
            fflush(stdout);
        }
    } else if (radio_pulse.phase == REII_LAT_RUNNING && radio_pulse.keep_deadline_us
               && now >= radio_pulse.keep_deadline_us) {
        stop_burst("LAT_LINK_STOP", false);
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
    const bool ramp = settings & REII_LAT_RAMP;
    const bool ramp_enable = settings & REII_LAT_RAMP_ENABLE;
    const unsigned duration_field = request->data[3] + ((settings & REII_LAT_DURATION_HIGH) ? 256U : 0U);
    const unsigned hold_seconds = powered ? MOTOR_RAMP_HOLD_SECONDS : RAMP_HOLD_SECONDS;
    const unsigned max_duty = powered ? (ramp ? 100 : 50) : 90;
    const bool legacy_no_hold = !powered && !ramp_enable && duration_field == 0;
    if ((settings & ~REII_LAT_SETTINGS_MASK) || duty < 10 || duty > max_duty
        || (ramp && !legacy_no_hold && duration_field != hold_seconds)
        || (ramp && powered && !ramp_enable) || (ramp_enable && !ramp)
        || (!ramp && (duration_field < DRIVE_MIN_MS || duration_field > DRIVE_MAX_MS))) {
        return REII_LAT_BAD_REQUEST;
    }
    if (ramp_enable && !enable_output) {
        return REII_LAT_UNMAPPED;
    }
    if (ramp && !ramp_encoder) {
        return REII_LAT_NOT_READY;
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
    radio_pulse.keep_deadline_us = 0;
    radio_pulse.phase = REII_LAT_ARMED;
    radio_pulse.settings = settings;
    radio_pulse.duty = duty;
    radio_pulse.duration_ms = ramp ? 2 * RAMP_RISE_MS + 1000 * duration_field : duration_field;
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
    case REII_LAT_MOTION_INFO: {
        int raw;
        if (argument != 0) {
            return REII_LAT_BAD_REQUEST;
        }
        if (state != IDLE) {
            return REII_LAT_BUSY;
        }
        reply[0] = MOTION_VERSION;
        reply[1] = lateral_bench_flags();
        reply[2] = MOTION_LEASE_MS;
        return motion_count(&raw) ? REII_LAT_OK : REII_LAT_NO_COUNT;
    }
    case REII_LAT_MOTION_ARM:
        if (state != IDLE) {
            return REII_LAT_BUSY;
        }
        if (!request->run || !request->seq || request->seq > UINT16_MAX || !(argument & 0xffff) || request->data[3] > 1) {
            return REII_LAT_BAD_REQUEST;
        }
        if (motion.run == request->run && !motion_new_sequence(request)) {
            return REII_LAT_DISARMED;
        }
        if (!enable_output) {
            return REII_LAT_UNMAPPED;
        }
        if (!write_enable(false) || !pwm_pins_low()) {
            return REII_LAT_LOW_UNCONFIRMED;
        }
        if (!motion_count(&motion.raw_count)) {
            return REII_LAT_NO_COUNT;
        }
        motion.run = request->run;
        motion.sequence = (uint16_t)request->seq;
        motion.limit = (uint16_t)argument;
        motion.encoder_sign = request->data[3] ? -1 : 1;
        motion.armed = true;
        motion.result = REII_LAT_DISARMED;
        return REII_LAT_OK;
    case REII_LAT_MOTION_REVERSE:
    case REII_LAT_MOTION_FORWARD:
    case REII_LAT_MOTION_TICK:
        if (!motion.run || motion.run != request->run || !motion_new_sequence(request)) {
            return REII_LAT_DISARMED;
        }
        motion.sequence = (uint16_t)request->seq;
        if (operation == REII_LAT_MOTION_TICK) {
            if (argument) {
                return REII_LAT_BAD_REQUEST;
            }
            if (state == MOTION_RUNNING) {
                const int64_t received_us = esp_timer_get_time();
                poll_motion(received_us);
                if (state == MOTION_RUNNING) {
                    motion.lease_us = received_us + MOTION_LEASE_MS * 1000LL;
                }
            }
            motion_reply(reply);
            return motion.result;
        }
        if (state != IDLE) {
            return REII_LAT_BUSY;
        }
        if (!motion.armed) {
            return REII_LAT_DISARMED;
        }
        if (!request->data[3]) {
            return REII_LAT_BAD_REQUEST;
        }
        motion.result = start_motion(operation == REII_LAT_MOTION_FORWARD ? 1 : -1,
                                     (uint16_t)argument, request->data[3] * MOTION_RATE_STEP);
        motion_reply(reply);
        return motion.result;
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
        if (motion.run == request->run && motion_new_sequence(request)) {
            motion.sequence = (uint16_t)request->seq;
        }
        lateral_bench_abort_radio();
        if (!write_enable(false) || !pwm_pins_low()) {
            return REII_LAT_LOW_UNCONFIRMED;
        }
        reply[0] = lateral_bench_flags();
        return REII_LAT_OK;
    case REII_LAT_ENABLE_TEST: {
        if (argument == REII_LAT_ENABLE_KEEP) {
            lateral_bench_poll();
            if (state != RADIO_ENABLE_TEST || !enable_hold_run || request->run != enable_hold_run) {
                return REII_LAT_DISARMED;
            }
            if (!pwm_pins_low() || !write_enable(true)) {
                stop_burst("LAT_DISABLED", false);
                return REII_LAT_LOW_UNCONFIRMED;
            }
            deadline_us = esp_timer_get_time() + 1000LL * SCOPE_ARM_MS;
        } else {
            const bool hold = argument == REII_LAT_ENABLE_HOLD;
            if (argument != REII_LAT_ENABLE_TIMED && (!hold || !request->run)) {
                return REII_LAT_BAD_REQUEST;
            }
            if (!enable_output) {
                return REII_LAT_UNMAPPED;
            }
            const reii_lat_status result = arm_outputs(false, true);
            if (result != REII_LAT_ARMED) {
                return result;
            }
            state = RADIO_ENABLE_TEST;
            enable_hold_run = hold ? request->run : 0;
        }
        reply[0] = lateral_bench_flags();
        reply[1] = SCOPE_ARM_MS / 1000;
        return REII_LAT_ARMED;
    }
    case REII_LAT_ARM:
        return arm_radio(request, reply);
    case REII_LAT_START: {
        const uint16_t next = radio_pulse.arm_sequence == UINT16_MAX ? 1 : radio_pulse.arm_sequence + 1;
        if (!owns_pulse || radio_pulse.phase != REII_LAT_ARMED || request->seq != next) {
            return REII_LAT_DISARMED;
        }
        const bool powered = !(radio_pulse.settings & REII_LAT_SCOPE);
        const bool ramp = radio_pulse.settings & REII_LAT_RAMP;
        const bool ramp_enable = radio_pulse.settings & REII_LAT_RAMP_ENABLE;
        if (!start_burst(radio_pulse.settings & REII_LAT_OUTPUT_MASK, radio_pulse.duty,
                         radio_pulse.duration_ms, powered, ramp, ramp_enable)) {
            lateral_bench_abort_radio();
            return REII_LAT_START_FAILED;
        }
        radio_pulse.phase = REII_LAT_RUNNING;
        if (powered && ramp) {
            radio_pulse.keep_sequence = (uint16_t)request->seq;
            radio_pulse.keep_deadline_us = pulse_start_us + 1000LL * MOTOR_RAMP_LINK_MS;
        }
        reply[0] = radio_pulse.settings;
        reply[1] = radio_pulse.duty;
        reply[2] = ramp ? (radio_pulse.duration_ms - 2 * RAMP_RISE_MS) / 1000 : (uint8_t)radio_pulse.duration_ms;
        return REII_LAT_RUNNING;
    }
    case REII_LAT_KEEP:
    case REII_LAT_RESULT:
        if (!owns_pulse) {
            return REII_LAT_DISARMED;
        }
        if (operation == REII_LAT_KEEP) {
            if (!radio_pulse.keep_deadline_us) {
                return REII_LAT_DISARMED;
            }
            lateral_bench_poll();
            if (radio_pulse.phase == REII_LAT_RUNNING) {
                const uint16_t distance = (uint16_t)(request->seq - radio_pulse.keep_sequence);
                if (distance == 0 || distance >= 0x8000) {
                    return REII_LAT_DISARMED;
                }
                radio_pulse.keep_sequence = (uint16_t)request->seq;
                radio_pulse.keep_deadline_us = esp_timer_get_time() + 1000LL * MOTOR_RAMP_LINK_MS;
            }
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
            start_burst(i, duty, duration, powered, false, false);
            return;
        }
    }
    puts("LAT_ERROR,invalid_request");
    if (state == DRIVE_ARMED || state == SCOPE_ARMED) {
        stop_burst("LAT_DISABLED", false);
    }
}

static void report_pwm_sample(void)
{
    if (!pwm_channel && state != MOTION_RUNNING) {
        puts("LAT_SAMPLE,idle");
        return;
    }
    /* Read the active pad's input buffer for up to 2 ms without disturbing RMT output routing. */
    const int64_t end = esp_timer_get_time() + 2000;
    int last_level = gpio_get_level(active_gpio);
    bool steady = true;
    int64_t rise = 0;
    int64_t fall = 0;
    unsigned count = 0;
    unsigned period_sum = 0;
    unsigned high_sum = 0;
    int64_t now;
    while ((now = esp_timer_get_time()) < end && count < 8) {
        const int level = gpio_get_level(active_gpio);
        if (level == last_level) {
            continue;
        }
        steady = false;
        last_level = level;
        if (!level) {
            fall = now;
            continue;
        }
        const int64_t period = now - rise;
        if (fall > rise && period >= 80 && period <= 120) {
            ++count;
            period_sum += (unsigned)period;
            high_sum += (unsigned)(fall - rise);
        }
        rise = now;
    }
    printf("LAT_SAMPLE,gpio=%d,cycles=%u,period_sum_us=%u,high_sum_us=%u,enable=%s,steady=%d\n",
           active_gpio, count, period_sum, high_sum, enable_label(), steady ? last_level : -1);
}

bool lateral_bench_command(const char *line)
{
    if (lateral_bench_radio_active() && strncmp(line, "LAT ", 4) == 0
        && strcmp(line, "LAT STATUS") != 0 && strcmp(line, "LAT SAMPLE") != 0
        && strcmp(line, "LAT STOP") != 0 && strcmp(line, "LAT DISABLE") != 0) {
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
        if (pwm_channel || state == MOTION_RUNNING) {
            printf("LAT_ACTIVE,gpio=%d,enable=%s\n", active_gpio, enable_label());
        } else {
            report_levels(state == IDLE ? "LAT_IDLE" : "LAT_ARMED", "");
        }
    } else if (strcmp(line, "LAT SAMPLE") == 0) {
        report_pwm_sample();
    } else if (strcmp(line, "HELP") == 0) {
        puts("ENC | ENC ZERO | SENS INFO | LAT MAP 3 | LAT ENABLE | LAT <1/2> <R/L> [duty] | LAT STOP | LAT STATUS");
        puts("LAT ARM DRIVE | LAT JOG <1/2> <R/L> <duty> <ms> | LAT SAMPLE");
    } else if (strncmp(line, "LAT ", 4) == 0) {
        handle_start(line + 4);
    } else {
        return false;
    }
    return true;
}
