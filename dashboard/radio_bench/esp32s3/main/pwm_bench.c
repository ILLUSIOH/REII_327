#include "pwm_bench.h"
#include "board_config.h"
#include "driver/ledc.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_check.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdatomic.h>

enum {
    BURST_PERIOD_US = 100,
    BURST_TOLERANCE_US = 5,
    STREAM_HZ = 1000,
    STREAM_PERIOD_US = 1000000 / STREAM_HZ,
    STREAM_TOLERANCE_US = 50,
    DUTY_STEPS = 1024,
    PWM_PULSES = 20,
    RMT_SYMBOLS = 48,
    MEASURE_MS = 30,
    MIN_CYCLES = 4,
    OUTPUT_LIMIT_US = 50000
};

typedef struct {
    uint32_t first_rise_us;
    uint32_t last_fall_us;
    uint32_t rise_us;
    uint32_t high_us;
    uint32_t period_sum;
    uint32_t high_sum;
    unsigned cycles;
    unsigned rises;
    unsigned pulses;
    bool invalid_period;
} edge_capture;

typedef struct {
    rmt_channel_handle_t tx;
    rmt_channel_handle_t rx;
    rmt_encoder_handle_t encoder;
    rmt_symbol_word_t symbols[RMT_SYMBOLS];
    atomic_uint received;
} burst_channel;

static const char *const TAG = "pwm_bench";
static const gpio_num_t pins[REII_PWM_CHANNELS] = {REII_PWM_U_GPIO, REII_PWM_V_GPIO, REII_PWM_W_GPIO};
static edge_capture captures[REII_PWM_CHANNELS];
static burst_channel burst_channels[REII_PWM_CHANNELS];
static bool capturing;
static portMUX_TYPE capture_lock = portMUX_INITIALIZER_UNLOCKED;
static esp_timer_handle_t output_limit;

static void stop_outputs(void *arg)
{
    (void)arg;
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, 0);
    }
}

static bool record_edge(edge_capture *sample, bool high, uint32_t now, uint32_t period_min, uint32_t period_max)
{
    if (high) {
        if (sample->rises == 0) {
            sample->first_rise_us = now;
        }
        /* Skip startup when averaging periods. Count every pulse. */
        if (sample->rises > 1 && sample->pulses == sample->rises) {
            const uint32_t period = now - sample->rise_us;
            if (period >= period_min && period <= period_max
                && sample->high_us > 0 && sample->high_us < period) {
                sample->period_sum += period;
                sample->high_sum += sample->high_us;
                ++sample->cycles;
            } else {
                sample->invalid_period = true;
            }
        }
        sample->rise_us = now;
        ++sample->rises;
    } else if (sample->pulses < sample->rises) {
        sample->last_fall_us = now;
        sample->high_us = now - sample->rise_us;
        ++sample->pulses;
        return true;
    }
    return false;
}

static void capture_edge(void *arg)
{
    const unsigned index = (unsigned)(uintptr_t)arg;
    const uint32_t now = (uint32_t)esp_timer_get_time();
    const bool high = gpio_get_level(pins[index]);
    bool burst_complete = false;

    portENTER_CRITICAL_ISR(&capture_lock);
    if (capturing) {
        edge_capture *sample = &captures[index];
        burst_complete = record_edge(sample, high, now,
                                     STREAM_PERIOD_US - STREAM_TOLERANCE_US,
                                     STREAM_PERIOD_US + STREAM_TOLERANCE_US)
                         && sample->pulses == PWM_STREAM_SECONDS * STREAM_HZ;
    }
    portEXIT_CRITICAL_ISR(&capture_lock);

    if (burst_complete) {
        ledc_stop(LEDC_LOW_SPEED_MODE, (ledc_channel_t)index, 0);
    }
}

static bool burst_rx_done(rmt_channel_handle_t rx, const rmt_rx_done_event_data_t *event, void *context)
{
    (void)rx;
    burst_channel *channel = context;
    atomic_store_explicit(&channel->received, (unsigned)event->num_symbols, memory_order_release);
    return false;
}

static esp_err_t init_burst_channel(unsigned index)
{
    burst_channel *channel = &burst_channels[index];
    const rmt_tx_channel_config_t tx = {
        .gpio_num = pins[index],
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,
        .mem_block_symbols = RMT_SYMBOLS,
        .trans_queue_depth = 1,
    };
    const rmt_rx_channel_config_t rx = {
        .gpio_num = pins[index],
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 1000000,
        .mem_block_symbols = RMT_SYMBOLS,
    };
    const rmt_copy_encoder_config_t copy = {};
    const rmt_rx_event_callbacks_t callbacks = {.on_recv_done = burst_rx_done};
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx, &channel->tx), TAG, "allocate burst transmitter");
    ESP_RETURN_ON_ERROR(rmt_new_rx_channel(&rx, &channel->rx), TAG, "allocate burst capture");
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&copy, &channel->encoder), TAG, "allocate burst encoder");
    return rmt_rx_register_event_callbacks(channel->rx, &callbacks, channel);
}

esp_err_t pwm_bench_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = STREAM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer), TAG, "configure PWM timer");
    ESP_RETURN_ON_ERROR(gpio_install_isr_service(0), TAG, "install GPIO interrupt service");

    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        const ledc_channel_config_t channel = {
            .gpio_num = pins[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&channel), TAG, "configure PWM output");
        ESP_RETURN_ON_ERROR(ledc_stop(LEDC_LOW_SPEED_MODE, channel.channel, 0), TAG, "idle PWM output low");
        /* Enable the pad input without changing the LEDC output routing. */
        ESP_RETURN_ON_ERROR(gpio_input_enable(pins[i]), TAG, "enable PWM pad input");
        ESP_RETURN_ON_ERROR(gpio_set_intr_type(pins[i], GPIO_INTR_ANYEDGE), TAG, "configure edge capture");
        ESP_RETURN_ON_ERROR(gpio_isr_handler_add(pins[i], capture_edge, (void *)(uintptr_t)i), TAG, "attach edge capture");
        ESP_RETURN_ON_ERROR(gpio_intr_disable(pins[i]), TAG, "idle edge capture");
        const esp_err_t burst_status = init_burst_channel(i);
        ESP_RETURN_ON_ERROR(ledc_set_pin(pins[i], LEDC_LOW_SPEED_MODE, channel.channel), TAG, "restore idle output");
        ESP_RETURN_ON_ERROR(gpio_input_enable(pins[i]), TAG, "enable PWM pad input");
        ESP_RETURN_ON_ERROR(burst_status, TAG, "configure burst channel");
    }

    const esp_timer_create_args_t limit = {.callback = stop_outputs, .name = "pwm_limit"};
    return esp_timer_create(&limit, &output_limit);
}

static void report_capture(pwm_bench_result *result, unsigned index, const edge_capture *sample,
                           unsigned target, bool running)
{
    if (gpio_get_level(pins[index]) == 0) {
        result->flags |= 1U << (index + REII_PWM_IDLE_SHIFT);
    }
    result->pulses[index] = sample->pulses;
    if (sample->pulses) {
        result->span_us[index] = sample->last_fall_us - sample->first_rise_us;
    }
    if (running && sample->rises == target && sample->pulses == target
        && sample->cycles >= MIN_CYCLES && !sample->invalid_period) {
        result->period_us[index] = (uint16_t)((sample->period_sum + sample->cycles / 2) / sample->cycles);
        result->duty[index] = (uint8_t)((100ULL * sample->high_sum + sample->period_sum / 2) / sample->period_sum);
        result->flags |= 1U << index;
    }
}

static edge_capture decode_burst(unsigned index, unsigned count)
{
    edge_capture sample = {0};
    uint32_t elapsed = 0;
    bool previous = false;
    for (unsigned i = 0; i < count; ++i) {
        const rmt_symbol_word_t word = burst_channels[index].symbols[i];
        const uint16_t durations[] = {word.duration0, word.duration1};
        const bool levels[] = {word.level0, word.level1};
        for (unsigned half = 0; half < 2; ++half) {
            if (durations[half] && levels[half] != previous) {
                record_edge(&sample, levels[half], elapsed,
                            BURST_PERIOD_US - BURST_TOLERANCE_US,
                            BURST_PERIOD_US + BURST_TOLERANCE_US);
                previous = levels[half];
            }
            elapsed += durations[half];
        }
    }
    if (previous && gpio_get_level(pins[index]) == 0) {
        record_edge(&sample, false, elapsed, BURST_PERIOD_US - BURST_TOLERANCE_US,
                    BURST_PERIOD_US + BURST_TOLERANCE_US);
    }
    return sample;
}

static pwm_bench_result measure_burst(const uint8_t requested[REII_PWM_CHANNELS])
{
    pwm_bench_result result = {.flags = REII_PWM_CARRIER_10_KHZ};
    const rmt_transmit_config_t tx_config = {.flags.eot_level = 0};
    const rmt_receive_config_t rx_config = {.signal_range_min_ns = 500, .signal_range_max_ns = 3000000};
    rmt_symbol_word_t pulses[REII_PWM_CHANNELS][PWM_PULSES];
    unsigned tx_enabled = 0;
    unsigned rx_enabled = 0;
    unsigned started = 0;
    bool running = true;

    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        burst_channel *channel = &burst_channels[i];
        if (rmt_tx_switch_gpio(channel->tx, pins[i], false) != ESP_OK || rmt_enable(channel->tx) != ESP_OK) {
            running = false;
            break;
        }
        ++tx_enabled;
        if (rmt_enable(channel->rx) != ESP_OK) {
            running = false;
            break;
        }
        ++rx_enabled;
        for (unsigned pulse = 0; pulse < PWM_PULSES; ++pulse) {
            pulses[i][pulse] = (rmt_symbol_word_t){
                .level0 = 1, .duration0 = requested[i],
                .level1 = 0, .duration1 = BURST_PERIOD_US - requested[i],
            };
        }
        atomic_store_explicit(&channel->received, 0, memory_order_relaxed);
    }
    for (unsigned i = 0; running && i < REII_PWM_CHANNELS; ++i) {
        burst_channel *channel = &burst_channels[i];
        running = rmt_receive(channel->rx, channel->symbols, sizeof channel->symbols, &rx_config) == ESP_OK;
    }
    for (unsigned i = 0; running && i < REII_PWM_CHANNELS; ++i) {
        burst_channel *channel = &burst_channels[i];
        running = rmt_transmit(channel->tx, channel->encoder, pulses[i], sizeof pulses[i], &tx_config) == ESP_OK;
        started += running;
    }
    for (unsigned i = 0; i < started; ++i) {
        if (rmt_tx_wait_all_done(burst_channels[i].tx, 10) != ESP_OK) {
            running = false;
        }
    }
    /* Allow every receiver to finish once the outputs have stayed low for 3 ms. */
    vTaskDelay(pdMS_TO_TICKS(4) + 1);
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        burst_channel *channel = &burst_channels[i];
        if (i < rx_enabled) {
            rmt_disable(channel->rx);
        }
        if (i < tx_enabled) {
            rmt_disable(channel->tx);
        }
        const esp_err_t route = ledc_set_pin(pins[i], LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
        const esp_err_t input = gpio_input_enable(pins[i]);
        const unsigned count = atomic_load_explicit(&channel->received, memory_order_acquire);
        const bool complete = running && route == ESP_OK && input == ESP_OK && count > 0 && count < RMT_SYMBOLS;
        const edge_capture sample = complete ? decode_burst(i, count) : (edge_capture){0};
        report_capture(&result, i, &sample, PWM_PULSES, complete);
    }
    return result;
}

static pwm_bench_result measure_stream(const uint8_t requested[REII_PWM_CHANNELS])
{
    pwm_bench_result result = {0};
    const unsigned duration_ms = PWM_STREAM_SECONDS * 1000U;
    if (esp_timer_start_once(output_limit, OUTPUT_LIMIT_US + duration_ms * 1000U) != ESP_OK) {
        stop_outputs(NULL);
        return result;
    }

    portENTER_CRITICAL(&capture_lock);
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        captures[i] = (edge_capture){0};
    }
    capturing = true;
    portEXIT_CRITICAL(&capture_lock);
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        gpio_intr_enable(pins[i]);
    }

    bool running = true;
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        const ledc_channel_t channel = (ledc_channel_t)i;
        const uint32_t duty = (requested[i] * DUTY_STEPS + 50) / 100;
        if (!esp_timer_is_active(output_limit)
            || ledc_set_duty(LEDC_LOW_SPEED_MODE, channel, duty) != ESP_OK
            || ledc_update_duty(LEDC_LOW_SPEED_MODE, channel) != ESP_OK) {
            running = false;
            break;
        }
    }

    if (running) {
        vTaskDelay(pdMS_TO_TICKS(duration_ms + MEASURE_MS) + 1);
    }

    portENTER_CRITICAL(&capture_lock);
    capturing = false;
    portEXIT_CRITICAL(&capture_lock);

    stop_outputs(NULL);
    esp_timer_stop(output_limit);
    esp_rom_delay_us(25);
    for (unsigned i = 0; i < REII_PWM_CHANNELS; ++i) {
        gpio_intr_disable(pins[i]);
        report_capture(&result, i, &captures[i], PWM_STREAM_SECONDS * STREAM_HZ, running);
    }
    return result;
}

pwm_bench_result pwm_bench_measure(const uint8_t requested[REII_PWM_CHANNELS], bool stream)
{
    return stream ? measure_stream(requested) : measure_burst(requested);
}
