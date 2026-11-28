#include "sensor_bench.h"
#include "board_config.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "hal/gpio_ll.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum { ENCODER_LIMIT = 30000, HX711_BITS = 24 };
static const char *const TAG = "sensor_bench";

typedef struct {
    gpio_num_t a;
    gpio_num_t b;
    pcnt_unit_handle_t counter;
    uint32_t radio_run;
} encoder_input;

static encoder_input lateral = {.a = REII_LATERAL_ENCODER_A_GPIO, .b = REII_LATERAL_ENCODER_B_GPIO};
static encoder_input hoist = {.a = REII_HOIST_ENCODER_A_GPIO, .b = REII_HOIST_ENCODER_B_GPIO};
static sensor_hx711_data read_dout;
static void *dout_context;
static portMUX_TYPE clock_lock = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t configure_encoder(encoder_input *encoder)
{
    const pcnt_unit_config_t unit_config = {
        .low_limit = -ENCODER_LIMIT,
        .high_limit = ENCODER_LIMIT,
        .flags.accum_count = true,
    };
    const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = 1000};
    const pcnt_chan_config_t a_config = {.edge_gpio_num = encoder->a, .level_gpio_num = encoder->b};
    const pcnt_chan_config_t b_config = {.edge_gpio_num = encoder->b, .level_gpio_num = encoder->a};

    pcnt_unit_handle_t unit = NULL;
    pcnt_channel_handle_t a = NULL;
    pcnt_channel_handle_t b = NULL;
    esp_err_t ret;
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_config, &unit), TAG, "allocate encoder counter");
    ESP_GOTO_ON_ERROR(pcnt_unit_set_glitch_filter(unit, &filter), cleanup, TAG, "configure encoder filter");
    ESP_GOTO_ON_ERROR(pcnt_new_channel(unit, &a_config, &a), cleanup, TAG, "configure encoder A");
    ESP_GOTO_ON_ERROR(pcnt_new_channel(unit, &b_config, &b), cleanup, TAG, "configure encoder B");
    /* Weak pull-ups support slow open-collector hand-turn checks. */
    ESP_GOTO_ON_ERROR(gpio_set_pull_mode(encoder->a, GPIO_PULLUP_ONLY), cleanup, TAG, "encoder A pull-up");
    ESP_GOTO_ON_ERROR(gpio_set_pull_mode(encoder->b, GPIO_PULLUP_ONLY), cleanup, TAG, "encoder B pull-up");
    ESP_GOTO_ON_ERROR(pcnt_channel_set_edge_action(a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                  PCNT_CHANNEL_EDGE_ACTION_INCREASE), cleanup, TAG, "encoder A edges");
    ESP_GOTO_ON_ERROR(pcnt_channel_set_edge_action(b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                  PCNT_CHANNEL_EDGE_ACTION_DECREASE), cleanup, TAG, "encoder B edges");
    ESP_GOTO_ON_ERROR(pcnt_channel_set_level_action(a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                   PCNT_CHANNEL_LEVEL_ACTION_INVERSE), cleanup, TAG, "encoder A direction");
    ESP_GOTO_ON_ERROR(pcnt_channel_set_level_action(b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                   PCNT_CHANNEL_LEVEL_ACTION_INVERSE), cleanup, TAG, "encoder B direction");
    ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(unit, -ENCODER_LIMIT), cleanup, TAG, "encoder low limit");
    ESP_GOTO_ON_ERROR(pcnt_unit_add_watch_point(unit, ENCODER_LIMIT), cleanup, TAG, "encoder high limit");
    ESP_GOTO_ON_ERROR(pcnt_unit_clear_count(unit), cleanup, TAG, "zero encoder counter");
    ESP_GOTO_ON_ERROR(pcnt_unit_enable(unit), cleanup, TAG, "enable encoder counter");
    ret = pcnt_unit_start(unit);
    if (ret == ESP_OK) {
        encoder->counter = unit;
        return ESP_OK;
    }
    pcnt_unit_disable(unit);

cleanup:
    if (b) {
        pcnt_del_channel(b);
    }
    if (a) {
        pcnt_del_channel(a);
    }
    pcnt_del_unit(unit);
    return ret;
}

void sensor_bench_init(void)
{
    if (configure_encoder(&lateral) != ESP_OK) {
        puts("ENC_ERROR,lateral_setup");
    }
    if (configure_encoder(&hoist) != ESP_OK) {
        puts("ENC_ERROR,hoist_setup");
    }
}

bool sensor_bench_enable_load(sensor_hx711_data read, void *context)
{
    if (gpio_reset_pin(REII_HX711_CLOCK_GPIO) != ESP_OK
        || gpio_set_level(REII_HX711_CLOCK_GPIO, 0) != ESP_OK
        || gpio_set_direction(REII_HX711_CLOCK_GPIO, GPIO_MODE_OUTPUT) != ESP_OK) {
        return false;
    }
    /* One deliberate reset starts a fresh Channel A, gain 128 conversion. */
    gpio_set_level(REII_HX711_CLOCK_GPIO, 1);
    esp_rom_delay_us(80);
    gpio_set_level(REII_HX711_CLOCK_GPIO, 0);
    read_dout = read;
    dout_context = context;
    return true;
}

static void clock_data_bit(void)
{
    /* Bound SCK high even when a task switch would otherwise stretch it.
     * Expander reads happen only after this pulse ends.
     */
    portENTER_CRITICAL(&clock_lock);
    gpio_ll_set_level(&GPIO, REII_HX711_CLOCK_GPIO, 1);
    esp_rom_delay_us(1);
    gpio_ll_set_level(&GPIO, REII_HX711_CLOCK_GPIO, 0);
    portEXIT_CRITICAL(&clock_lock);
    esp_rom_delay_us(1);
}

reii_load_status sensor_bench_read_load(bool outputs_active, int32_t *value)
{
    if (!read_dout) {
        return REII_LOAD_UNVERIFIED;
    }
    if (outputs_active) {
        return REII_LOAD_BUSY;
    }
    bool high;
    if (!read_dout(dout_context, &high)) {
        return REII_LOAD_IO_ERROR;
    }
    if (high) {
        return REII_LOAD_WAITING;
    }

    uint32_t bits = 0;
    bool ok = true;
    for (unsigned bit = 0; bit < HX711_BITS; ++bit) {
        clock_data_bit();
        // Drain the conversion on an I2C failure to keep the next sample in frame.
        if (ok && read_dout(dout_context, &high)) {
            bits = (bits << 1) | (unsigned)high;
        } else {
            ok = false;
        }
    }
    clock_data_bit();  // The 25th clock selects A128 for the next sample.
    if (!ok || !read_dout(dout_context, &high)) {
        return REII_LOAD_IO_ERROR;
    }
    if (!high) {
        return REII_LOAD_DATA_LOW;
    }
    *value = (int32_t)bits - ((bits & 0x800000U) ? 0x1000000 : 0);
    return (bits == 0x800000U || bits == 0x7fffffU) ? REII_LOAD_SATURATED : REII_LOAD_OK;
}

static bool read_count(const encoder_input *encoder, int *count)
{
    return encoder->counter && pcnt_unit_get_count(encoder->counter, count) == ESP_OK;
}

bool sensor_bench_lateral_count(int *count)
{
    return read_count(&lateral, count);
}

uint8_t sensor_bench_radio_encoder(const reii_rf_frame *request, uint8_t result[3])
{
    const uint8_t axis = request->data[1];
    if ((axis != REII_ENCODER_HOIST && axis != REII_ENCODER_LATERAL)
        || request->data[2] || request->data[3]) {
        return REII_ENCODER_BAD_REQUEST;
    }
    encoder_input *encoder = axis == REII_ENCODER_LATERAL ? &lateral : &hoist;
    if (request->data[0] == REII_ENCODER_INFO) {
        encoder->radio_run = request->run;
        result[0] = REII_ENCODER_BENCH_VERSION;
        result[1] = encoder->a;
        result[2] = encoder->b;
        return 0;
    }
    const bool features = request->data[0] == REII_ENCODER_FEATURES && axis == REII_ENCODER_HOIST;
    if (!features && request->data[0] != REII_ENCODER_READ) {
        return REII_ENCODER_BAD_REQUEST;
    }
    if (encoder->radio_run != request->run) {
        return REII_ENCODER_SESSION_REQUIRED;
    }
    if (features) {
        result[0] = REII_ENCODER_DURING_BRAKE_RELEASE;
        return 0;
    }
    int count;
    if (!read_count(encoder, &count)) {
        return REII_ENCODER_UNAVAILABLE;
    }
    if (count < -8388608 || count > 8388607) {
        return REII_ENCODER_OVER_RANGE;
    }
    uint32_t bits = (uint32_t)count;
    result[0] = (uint8_t)bits;
    result[1] = (uint8_t)(bits >> 8);
    result[2] = (uint8_t)(bits >> 16);
    return (gpio_get_level(encoder->a) ? REII_ENCODER_A_HIGH : 0)
        | (gpio_get_level(encoder->b) ? REII_ENCODER_B_HIGH : 0);
}

static bool zero_count(encoder_input *encoder)
{
    if (!encoder->counter || pcnt_unit_clear_count(encoder->counter) != ESP_OK) {
        return false;
    }
    /* A USB counter reset changes the wireless origin. Require a new handshake. */
    encoder->radio_run = 0;
    return true;
}

static void format_encoder(const encoder_input *encoder, char *value, size_t size)
{
    int count;
    if (read_count(encoder, &count)) {
        snprintf(value, size, "%d/%d/%d", count, gpio_get_level(encoder->a), gpio_get_level(encoder->b));
    } else {
        snprintf(value, size, "-");
    }
}

bool sensor_bench_command(const char *line, bool outputs_active)
{
    static const char *const load_status_names[] = {
        [REII_LOAD_OK] = "ok",
        [REII_LOAD_UNVERIFIED] = "unverified",
        [REII_LOAD_WAITING] = "waiting",
        [REII_LOAD_BUSY] = "busy",
        [REII_LOAD_SATURATED] = "saturated",
        [REII_LOAD_IO_ERROR] = "io_error",
        [REII_LOAD_DATA_LOW] = "data_low",
    };
    uint32_t request;
    int used = 0;
    if (strcmp(line, "SENS INFO") == 0) {
        printf("SENS_INFO,v=1,load_gpa=%d\n", REII_HX711_DATA_GPA);
    } else if (strcmp(line, "SENS ZERO L") == 0 || strcmp(line, "SENS ZERO H") == 0) {
        const char axis = line[10];
        const bool ok = !outputs_active && zero_count(axis == 'L' ? &lateral : &hoist);
        printf("SENS_ZERO,%c,%s\n", axis, ok ? "ok" : (outputs_active ? "busy" : "unavailable"));
    } else if (sscanf(line, "SENS READ %9" SCNu32 "%n", &request, &used) == 1
               && line[used] == '\0' && request > 0 && request <= 999999999) {
        char lat[24], vert[24], raw[16] = "-";
        const int64_t sampled_us = esp_timer_get_time();
        format_encoder(&lateral, lat, sizeof lat);
        format_encoder(&hoist, vert, sizeof vert);
        int32_t value;
        const reii_load_status status = sensor_bench_read_load(outputs_active, &value);
        if (status == REII_LOAD_OK || status == REII_LOAD_SATURATED) {
            snprintf(raw, sizeof raw, "%" PRId32, value);
        }
        printf("SENS,%" PRIu32 ",%" PRId64 ",%s,%s,%s,%s\n",
               request, sampled_us, lat, vert, load_status_names[status], raw);
    } else if (strcmp(line, "ENC") == 0 || strcmp(line, "ENC ZERO") == 0) {
        int count;
        if ((line[3] && (outputs_active || !zero_count(&lateral))) || !read_count(&lateral, &count)) {
            puts("ENC_ERROR,unavailable_or_busy");
        } else {
            printf("ENC,count=%d,A=%d,B=%d\n", count, gpio_get_level(lateral.a), gpio_get_level(lateral.b));
        }
    } else {
        return false;
    }
    return true;
}
