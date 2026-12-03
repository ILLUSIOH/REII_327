#include "board_config.h"
#include "lateral_bench.h"
#include "pwm_bench.h"
#include "reii_rf.h"
#include "sensor_bench.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_err.h"
#include "esp_random.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

enum {
    MCP_IODIRA = 0x00,
    MCP_GPPUA = 0x0c,
    MCP_GPIOA = 0x12,
    MCP_GPIOB = 0x13,
    MCP_OLATA = 0x14,
    NRF_RF_CH = 0x05,
    PWM_STREAM_ARM_MS = 10000,
    BRAKE_ARM_MS = 10000,
    BRAKE_PULSE_MS = 250,
    BRAKE_LATCH_MS = 1500,
    BRAKE_RETRY_MS = 25,
    BRAKE_TOKEN_MASK = 0xffffff,
    CONSOLE_LINE_BYTES = 48,
    CONTROL_PRIORITY = 5,
    RADIO_PRIORITY = 3,
    SENSOR_PRIORITY = 2,
};
static const uint8_t ce_mask = 1U << REII_RF_CE_GPA;
static const uint8_t hx711_mask = 1U << REII_HX711_DATA_GPA;
static const uint8_t magnet_mask = 1U << REII_BRAKE_MAGNET_GPA;
static const uint8_t latch_mask = 1U << REII_BRAKE_LATCH_GPA;
static const uint8_t brake_mask = (1U << REII_BRAKE_MAGNET_GPA) | (1U << REII_BRAKE_LATCH_GPA);
#if REII_LATERAL_ENABLE_GPA >= 0
static const uint8_t lateral_enable_mask = 1U << REII_LATERAL_ENABLE_GPA;
#endif

typedef struct {
    i2c_master_dev_handle_t expander;
    spi_device_handle_t spi;
    SemaphoreHandle_t expander_lock;
    uint8_t latch_a;
#if REII_LATERAL_ENABLE_GPA >= 0
    bool lateral_enable_ready;
#endif
} board_io;

static void output(gpio_num_t pin, gpio_mode_t mode, uint32_t level)
{
    ESP_ERROR_CHECK(gpio_reset_pin(pin));
    ESP_ERROR_CHECK(gpio_set_level(pin, level));
    ESP_ERROR_CHECK(gpio_set_direction(pin, mode));
}

static bool mcp_write(board_io *board, uint8_t reg, uint8_t value)
{
    uint8_t data[] = {reg, value};
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const bool ok = i2c_master_transmit(board->expander, data, sizeof data, 10) == ESP_OK;
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}

static bool mcp_read(board_io *board, uint8_t reg, uint8_t *value)
{
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const bool ok = i2c_master_transmit_receive(board->expander, &reg, 1, value, 1, 10) == ESP_OK;
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}

static bool set_port_a_output(board_io *board, uint8_t mask, bool high)
{
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const uint8_t value = high ? (board->latch_a | mask) : (board->latch_a & ~mask);
    const bool ok = mcp_write(board, MCP_OLATA, value);
    if (ok) {
        board->latch_a = value;
    }
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}

static uint8_t port_a_latch(board_io *board)
{
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const uint8_t latch = board->latch_a;
    xSemaphoreGiveRecursive(board->expander_lock);
    return latch;
}

static bool esp_ce(void *context, bool high)
{
    return set_port_a_output(context, ce_mask, high);
}

static bool configure_low_output(board_io *board, uint8_t mask)
{
    uint8_t direction;
    uint8_t readback;
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const bool ok = mcp_read(board, MCP_IODIRA, &direction)
        && set_port_a_output(board, mask, false)
        && mcp_write(board, MCP_IODIRA, direction & ~mask)
        && mcp_read(board, MCP_IODIRA, &readback)
        && readback == (uint8_t)(direction & ~mask);
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}

static bool read_hx711_data(void *context, bool *high)
{
    uint8_t pins;
    if (!mcp_read(context, MCP_GPIOA, &pins)) {
        return false;
    }
    *high = (pins & hx711_mask) != 0;
    return true;
}

static bool configure_hx711(board_io *board)
{
    uint8_t direction, pulls;
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const bool pins_ready = mcp_read(board, MCP_IODIRA, &direction) && (direction & hx711_mask)
        && mcp_read(board, MCP_GPPUA, &pulls) && mcp_write(board, MCP_GPPUA, pulls | hx711_mask);
    xSemaphoreGiveRecursive(board->expander_lock);
    return pins_ready && sensor_bench_enable_load(read_hx711_data, board);
}

#if REII_LATERAL_ENABLE_GPA >= 0
static bool set_lateral_enable(void *context, bool high)
{
    board_io *board = context;
    if (!board->lateral_enable_ready) {
        return false;
    }
    uint8_t pins;
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    const bool ok = set_port_a_output(board, lateral_enable_mask, high)
        && mcp_read(board, MCP_GPIOA, &pins)
        && ((pins & lateral_enable_mask) != 0) == high;
    if (!ok) {
        /* Keep subsequent CE writes from reasserting enable after an I2C error. */
        board->latch_a &= (uint8_t)~lateral_enable_mask;
        mcp_write(board, MCP_OLATA, board->latch_a);
    }
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}
#endif

static bool esp_spi(void *context, uint8_t *tx, uint8_t *rx, size_t size)
{
    board_io *board = context;
    spi_transaction_t t = {
        .length = size * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(board->spi, &t) == ESP_OK;
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool setup_expander(board_io *board)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = 0,
        .sda_io_num = REII_RF_MCP_SDA_GPIO,
        .scl_io_num = REII_RF_MCP_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus));
    const i2c_device_config_t device_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = REII_RF_MCP_ADDRESS,
        .scl_speed_hz = 100000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &device_config, &board->expander));
    return mcp_read(board, MCP_OLATA, &board->latch_a)
        && configure_low_output(board, ce_mask);
}

static void add_radio_device(board_io *board, int clock_hz)
{
    const spi_device_interface_config_t device = {
        .clock_speed_hz = clock_hz,
        .mode = 0,
        .spics_io_num = REII_RF_CSN_GPIO,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &device, &board->spi));
}

static bool setup_radio(board_io *board, const reii_rf *radio)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = REII_RF_MOSI_GPIO,
        .miso_io_num = REII_RF_MISO_GPIO,
        .sclk_io_num = REII_RF_SCK_GPIO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .data4_io_num = -1,
        .data5_io_num = -1,
        .data6_io_num = -1,
        .data7_io_num = -1,
        .max_transfer_sz = REII_RF_SIZE + 1,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED));
    add_radio_device(board, 1000000);
    if (reii_rf_init(radio) && reii_rf_listen(radio)) {
        return true;
    }

    ESP_ERROR_CHECK(spi_bus_remove_device(board->spi));
    add_radio_device(board, 250000);
    if (reii_rf_init(radio) && reii_rf_listen(radio)) {
        puts("RF_SPI,250000");
        return true;
    }

    uint8_t probe[] = {NRF_RF_CH, 0xff};
    uint8_t readback[sizeof probe];
    if (esp_spi(board, probe, readback, sizeof probe)) {
        printf("RF_ERROR,radio_init,status=0x%02x,channel=0x%02x\n",
               (unsigned)readback[0], (unsigned)readback[1]);
    } else {
        puts("RF_ERROR,radio_init,spi_io");
    }
    return false;
}

typedef enum {
    BRAKE_UNCONFIGURED,
    BRAKE_IDLE,
    BRAKE_ARMED,
    BRAKE_PULSING,
    BRAKE_RELEASED,
    BRAKE_CLEARING,
} brake_state;

typedef struct {
    char line[CONSOLE_LINE_BYTES];
    size_t used;
    bool discard_line;
    uint32_t run;
    uint32_t armed_ms;
    brake_state brake;
    uint32_t brake_since_ms;
    uint32_t release_keep_ms;
    uint32_t brake_rf_run;
    uint32_t brake_rf_token;
    uint32_t brake_token_counter;
    uint16_t brake_rf_seq;
    bool brake_release_armed;
    bool simulated_upper;
    bool sensor_busy;
} bench_console;

typedef enum {
    CONTROL_RADIO_REQUEST,
    CONTROL_RELEASE_ACTIVE,
    CONTROL_RADIO_STOP,
    CONTROL_SENSOR_COMPLETE,
} control_event_kind;

typedef struct {
    control_event_kind kind;
    reii_rf_frame frame;
    bool wireless;
} control_event;

typedef struct {
    bool send;
    reii_rf_frame frame;
    pwm_bench_result pwm;
} radio_reply;

typedef struct {
    reii_rf_frame frame;
    char line[CONSOLE_LINE_BYTES];
    bool wireless;
    bool outputs_active;
} sensor_request;

typedef struct {
    board_io *board;
    const reii_rf *radio;
    QueueHandle_t control_events;
    QueueHandle_t radio_replies;
    QueueHandle_t sensor_requests;
    esp_err_t pwm_status;
    bool expander_ready;
    bool usb_ready;
    bool brake_ready;
} bench_tasks;

static bool brake_active(const bench_console *console)
{
    return console->brake == BRAKE_ARMED || console->brake == BRAKE_PULSING
        || console->brake == BRAKE_RELEASED || console->brake == BRAKE_CLEARING;
}

static bool brake_pin_conflict(void)
{
    uint8_t occupied = ce_mask;
#if REII_LATERAL_ENABLE_GPA >= 0
    occupied |= lateral_enable_mask;
#endif
    return (brake_mask & occupied) != 0;
}

static bool configure_brake_low(board_io *board)
{
    uint8_t pins;
    return configure_low_output(board, brake_mask) && mcp_read(board, MCP_GPIOA, &pins)
        && (pins & brake_mask) == 0;
}

static bool read_upper_switch(board_io *board, bool *upper)
{
    uint8_t pins;
    /* Port B stays at the MCP23017 reset settings: inputs with pull-ups disabled. */
    if (!mcp_read(board, MCP_GPIOB, &pins)) {
        return false;
    }
    *upper = (pins & (1U << REII_BRAKE_UPPER_GPB)) != 0;
    return true;
}

static bool brake_home_inhibit(board_io *board, const bench_console *console)
{
    bool upper;
    return console->simulated_upper || !read_upper_switch(board, &upper) || upper;
}

static bool write_brake_outputs(board_io *board, uint8_t high)
{
    /* Future writes to Port A must keep the brake low after an uncertain I2C write. */
    xSemaphoreTakeRecursive(board->expander_lock, portMAX_DELAY);
    board->latch_a &= (uint8_t)~brake_mask;
    const uint8_t latch = board->latch_a | high;
    uint8_t pins;
    const bool ok = mcp_write(board, MCP_OLATA, latch) && mcp_read(board, MCP_GPIOA, &pins)
        && (pins & brake_mask) == high;
    if (ok) {
        board->latch_a = latch;
    }
    xSemaphoreGiveRecursive(board->expander_lock);
    return ok;
}

static void brake_console_reply(const char *message)
{
    /* A full USB transmit buffer must not stall the latch deadline. */
    usb_serial_jtag_write_bytes(message, strlen(message), 0);
}

static bool finish_brake_test(board_io *board, bench_console *console, const char *event)
{
    console->brake_rf_run = 0;
    console->brake_rf_token = 0;
    console->brake_release_armed = false;
    if (write_brake_outputs(board, 0)) {
        console->brake = BRAKE_IDLE;
        if (event) {
            char message[64];
            snprintf(message, sizeof message, "%s,magnet=0,latch=0\r\n", event);
            brake_console_reply(message);
        }
        return true;
    }
    if (event && console->brake != BRAKE_CLEARING) {
        /* A disconnected terminal must not delay another attempt to clear the outputs. */
        brake_console_reply("BRK_ERROR,outputs_low_unconfirmed\r\n");
    }
    console->brake = BRAKE_CLEARING;
    console->brake_since_ms = now_ms();
    return false;
}

static void poll_brake_test(board_io *board, bench_console *console)
{
    const uint32_t now = now_ms();
    const uint32_t elapsed = now - console->brake_since_ms;
    if (console->brake == BRAKE_RELEASED) {
        if (now - console->release_keep_ms >= REII_BRK_FAST_TEST_MS) {
            finish_brake_test(board, console, "BRK_LINK_STOP");
        } else if (brake_home_inhibit(board, console)) {
            finish_brake_test(board, console, "BRK_HOME_STOP");
        } else if ((port_a_latch(board) & latch_mask) && now_ms() - console->brake_since_ms >= BRAKE_LATCH_MS
                   && !write_brake_outputs(board, magnet_mask)) {
            finish_brake_test(board, console, "BRK_ERROR,latch_low_unconfirmed");
        }
    } else if (console->brake == BRAKE_PULSING) {
        if (elapsed >= BRAKE_PULSE_MS) {
            finish_brake_test(board, console, "BRK_DONE");
        } else if (brake_home_inhibit(board, console)) {
            finish_brake_test(board, console, "BRK_HOME_STOP");
        }
    } else if (console->brake == BRAKE_ARMED
               && (elapsed >= BRAKE_ARM_MS || brake_home_inhibit(board, console))) {
        finish_brake_test(board, console, "BRK_DISARMED");
    } else if (console->brake == BRAKE_CLEARING && elapsed >= BRAKE_RETRY_MS) {
        finish_brake_test(board, console, "BRK_CLEARED");
    }
}

static reii_brk_result sample_brake_status(board_io *board, bench_console *console,
                                         bool keep_release, uint8_t *flags)
{
    *flags = 0;
    bool upper;
    if (!read_upper_switch(board, &upper)) {
        if (console->brake == BRAKE_RELEASED && !finish_brake_test(board, console, NULL)) {
            return REII_BRK_LOW_UNCONFIRMED;
        }
        return REII_BRK_UPPER_READ;
    }
    if (console->brake == BRAKE_RELEASED && (upper || console->simulated_upper)) {
        finish_brake_test(board, console, "BRK_HOME_STOP");
    }
    if (console->brake == BRAKE_CLEARING) {
        return REII_BRK_LOW_UNCONFIRMED;
    }
    *flags = (upper ? REII_BRK_UPPER_HIGH : 0)
        | (console->simulated_upper ? REII_BRK_SIMULATED_HIGH : 0);
    if (console->brake == BRAKE_UNCONFIGURED) {
        return REII_BRK_UNCONFIGURED;
    }
    const bool released = console->brake == BRAKE_RELEASED;
    uint8_t pins;
    if (!mcp_read(board, MCP_GPIOA, &pins) || (released && (pins & brake_mask) != (port_a_latch(board) & brake_mask))) {
        if (released) {
            return finish_brake_test(board, console, NULL) ? REII_BRK_READBACK : REII_BRK_LOW_UNCONFIRMED;
        }
        return REII_BRK_OUTPUT_READ;
    }
    if (released && keep_release) {
        console->release_keep_ms = now_ms();
    }
    *flags |= ((pins & magnet_mask) ? REII_BRK_MAGNET_HIGH : 0)
        | ((pins & latch_mask) ? REII_BRK_LATCH_HIGH : 0)
        | (console->brake == BRAKE_ARMED ? REII_BRK_ARMED : 0);
    return REII_BRK_OK;
}

static void report_brake_status(board_io *board, bench_console *console, bool keep_release)
{
    uint8_t flags;
    const reii_brk_result result = sample_brake_status(board, console, keep_release, &flags);
    char reply[96];
    if (result == REII_BRK_OK) {
        snprintf(reply, sizeof reply, "BRK_STATUS,upper=%d,simulated=%d,magnet=%d,latch=%d,armed=%d,latch_ms=%d\r\n",
                 !!(flags & REII_BRK_UPPER_HIGH), !!(flags & REII_BRK_SIMULATED_HIGH),
                 !!(flags & REII_BRK_MAGNET_HIGH), !!(flags & REII_BRK_LATCH_HIGH),
                 !!(flags & REII_BRK_ARMED), BRAKE_LATCH_MS);
    } else if (result == REII_BRK_UNCONFIGURED) {
        snprintf(reply, sizeof reply, "BRK_STATUS,upper=%d,simulated=%d,outputs=unconfigured,latch_ms=%d\r\n",
                 !!(flags & REII_BRK_UPPER_HIGH), !!(flags & REII_BRK_SIMULATED_HIGH), BRAKE_LATCH_MS);
    } else if (result == REII_BRK_READBACK) {
        brake_console_reply("BRK_ERROR,release_readback,magnet=0,latch=0\r\n");
        return;
    } else {
        const char *reason = result == REII_BRK_UPPER_READ ? "upper_read"
            : (result == REII_BRK_OUTPUT_READ ? "output_read" : "outputs_low_unconfirmed");
        snprintf(reply, sizeof reply, "BRK_ERROR,%s\r\n", reason);
    }
    brake_console_reply(reply);
}

static reii_brk_result prepare_brake_arm(board_io *board, bench_console *console)
{
    if (brake_active(console) || lateral_bench_active() || console->sensor_busy) {
        return REII_BRK_BUSY;
    }
    if (brake_pin_conflict()) {
        return REII_BRK_CONFLICT;
    }
    if (brake_home_inhibit(board, console)) {
        return REII_BRK_INHIBITED;
    }
    if (!configure_brake_low(board)) {
        return REII_BRK_SETUP;
    }
    console->run = 0;
    console->brake_release_armed = false;
    console->brake = BRAKE_ARMED;
    console->brake_since_ms = now_ms();
    return REII_BRK_OK;
}

static void arm_brake_test(board_io *board, bench_console *console, const char *command)
{
    char expected[sizeof("ARM 0 0 1")];
    snprintf(expected, sizeof expected, "ARM %d %d", REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA);
    const bool pulse = strcmp(command, expected) == 0;
    snprintf(expected, sizeof expected, "ARM %d %d 1", REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA);
    const bool release = strcmp(command, expected) == 0;
    if (!pulse && !release) {
        printf("BRK_BLOCKED,verify_u4_mapping,use=BRK %s\n", expected);
        return;
    }
    switch (prepare_brake_arm(board, console)) {
    case REII_BRK_OK:
        console->brake_release_armed = release;
        printf("BRK_ARMED,magnet=0,latch=0,pulse_ms=%d,arm_ms=%d\n", BRAKE_PULSE_MS, BRAKE_ARM_MS);
        break;
    case REII_BRK_BUSY: puts("BRK_BLOCKED,bench_active"); break;
    case REII_BRK_CONFLICT: puts("BRK_BLOCKED,port_a_conflict"); break;
    case REII_BRK_INHIBITED: puts("BRK_BLOCKED,home_inhibit"); break;
    default: puts("BRK_ERROR,output_setup"); break;
    }
}

static reii_brk_result start_brake_test(board_io *board, bench_console *console, uint8_t high, brake_state state)
{
    if (brake_home_inhibit(board, console)) {
        return finish_brake_test(board, console, NULL) ? REII_BRK_INHIBITED : REII_BRK_LOW_UNCONFIRMED;
    }
    console->brake_since_ms = now_ms();
    if (!write_brake_outputs(board, high)) {
        return finish_brake_test(board, console, NULL) ? REII_BRK_READBACK : REII_BRK_LOW_UNCONFIRMED;
    }
    console->brake = state;
    if (state == BRAKE_RELEASED) {
        console->release_keep_ms = console->brake_since_ms;
    }
    return REII_BRK_OK;
}

static void handle_brake_command(board_io *board, bool expander_ready, bench_console *console,
                                 const char *command)
{
    if (strcmp(command, "FEATURES") == 0) {
        printf("BRK_FEATURES,lease_ms=%u,isolated=1\r\n", REII_BRK_FAST_TEST_MS);
        fflush(stdout);
        return;
    }
    if (strcmp(command, "STOP") == 0) {
        if (console->brake == BRAKE_UNCONFIGURED) {
            puts("BRK_DISARMED,outputs=unconfigured");
            fflush(stdout);
        } else {
            finish_brake_test(board, console, "BRK_STOPPED");
        }
        return;
    }
    if (strcmp(command, "HOME 1") == 0 || strcmp(command, "HOME 0") == 0) {
        console->simulated_upper = command[5] == '1';
        if (console->brake == BRAKE_UNCONFIGURED) {
            puts("BRK_ERROR,output_setup");
            fflush(stdout);
        } else {
            finish_brake_test(board, console, console->simulated_upper ? "BRK_HOME,simulated=1"
                                                                      : "BRK_HOME,simulated=0");
        }
        return;
    }
    if (console->brake == BRAKE_PULSING || console->brake == BRAKE_CLEARING) {
        return;
    }
    const bool keep_release = strcmp(command, "KEEP") == 0;
    const bool status_requested = strcmp(command, "STATUS") == 0 || keep_release;
    const bool release_requested = strcmp(command, "RELEASE") == 0;
    if (console->brake == BRAKE_RELEASED && !status_requested) {
        brake_console_reply("BRK_BLOCKED,release_active\r\n");
        return;
    }
    if (strcmp(command, "HELP") == 0) {
        printf("BRK ARM %d %d for a pulse | BRK ARM %d %d 1 for release | BRK MAGNET | BRK LATCH | BRK RELEASE | BRK KEEP | BRK STOP\n",
               REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA, REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA);
    } else if (!expander_ready) {
        puts("BRK_ERROR,expander_unavailable");
    } else if (status_requested) {
        report_brake_status(board, console, keep_release && console->brake_rf_run == 0);
        return;
    } else if (strncmp(command, "ARM", 3) == 0) {
        arm_brake_test(board, console, command);
    } else if (release_requested || strcmp(command, "MAGNET") == 0 || strcmp(command, "LATCH") == 0) {
        if (console->brake == BRAKE_ARMED && console->brake_rf_run == 0
            && (!release_requested || console->brake_release_armed)) {
            const uint8_t high = release_requested ? brake_mask : (command[0] == 'M' ? magnet_mask : latch_mask);
            const reii_brk_result result = start_brake_test(board, console, high,
                                                          release_requested ? BRAKE_RELEASED : BRAKE_PULSING);
            if (result == REII_BRK_OK && release_requested) {
                brake_console_reply("BRK_RELEASE,magnet=1,latch=1\r\n");
            } else if (result == REII_BRK_INHIBITED) {
                brake_console_reply("BRK_HOME_STOP,magnet=0,latch=0\r\n");
            } else if (result == REII_BRK_READBACK) {
                brake_console_reply("BRK_ERROR,pulse_unconfirmed,magnet=0,latch=0\r\n");
            } else if (result == REII_BRK_LOW_UNCONFIRMED) {
                brake_console_reply("BRK_ERROR,outputs_low_unconfirmed\r\n");
            }
            return;
        }
        puts(brake_home_inhibit(board, console) ? "BRK_BLOCKED,home_inhibit" : "BRK_BLOCKED,disarmed");
    } else {
        puts("BRK_ERROR,unknown_command");
    }
    fflush(stdout);
}

static reii_brk_result run_radio_brake_command(board_io *board, bench_console *console,
                                              const reii_rf_frame *request, uint8_t reply[3])
{
    const uint8_t operation = request->data[0];
    const uint32_t argument = (uint32_t)request->data[1] | ((uint32_t)request->data[2] << 8)
        | ((uint32_t)request->data[3] << 16);
    const bool owns_release = console->brake_rf_run == request->run && console->brake_rf_token == argument;
    switch (operation) {
    case REII_BRK_FEATURES:
        if (argument != 0) {
            return REII_BRK_BAD_REQUEST;
        }
        reply[0] = (uint8_t)REII_BRK_FAST_TEST_MS;
        reply[1] = 1;
        return REII_BRK_OK;
    case REII_BRK_STOP:
    case REII_BRK_HOME:
        if ((operation == REII_BRK_STOP && argument != 0) || argument > 1) {
            return REII_BRK_BAD_REQUEST;
        }
        if (operation == REII_BRK_HOME) {
            console->simulated_upper = argument == 1;
        }
        if (console->brake == BRAKE_UNCONFIGURED) {
            return REII_BRK_UNCONFIGURED;
        }
        if (!finish_brake_test(board, console, NULL)) {
            return REII_BRK_LOW_UNCONFIRMED;
        }
        reply[0] = console->simulated_upper ? REII_BRK_SIMULATED_HIGH : 0;
        return REII_BRK_OK;
    case REII_BRK_STATUS:
    case REII_BRK_KEEP: {
        const bool keep = operation == REII_BRK_KEEP;
        const bool released = console->brake == BRAKE_RELEASED;
        if ((keep && argument == 0) || (!keep && argument != 0)) {
            return REII_BRK_BAD_REQUEST;
        }
        if (keep && released && !owns_release) {
            return REII_BRK_DISARMED;
        }
        /* A repeated or reordered keep must not extend the lease. */
        const uint16_t distance = (uint16_t)(request->seq - console->brake_rf_seq);
        const bool renew = keep && released && distance != 0 && distance < 0x8000;
        const reii_brk_result result = sample_brake_status(board, console, renew, &reply[0]);
        if (result == REII_BRK_OK && renew && console->brake == BRAKE_RELEASED) {
            console->brake_rf_seq = (uint16_t)request->seq;
        }
        reply[1] = (uint8_t)BRAKE_LATCH_MS;
        reply[2] = (uint8_t)(BRAKE_LATCH_MS >> 8);
        return result;
    }
    case REII_BRK_ARM: {
        if (argument != (REII_BRAKE_MAGNET_GPA | (REII_BRAKE_LATCH_GPA << 8) | REII_BRK_FAST_TEST_FLAG)) {
            return REII_BRK_MAPPING;
        }
        const reii_brk_result result = prepare_brake_arm(board, console);
        if (result != REII_BRK_OK) {
            return result;
        }
        console->brake_release_armed = true;
        if (console->brake_token_counter == 0) {
            console->brake_token_counter = esp_random() & BRAKE_TOKEN_MASK;
        }
        const uint32_t token = (console->brake_token_counter % BRAKE_TOKEN_MASK) + 1;
        console->brake_token_counter = token;
        console->brake_rf_token = token;
        console->brake_rf_run = request->run;
        console->brake_rf_seq = (uint16_t)request->seq;
        reply[0] = (uint8_t)token;
        reply[1] = (uint8_t)(token >> 8);
        reply[2] = (uint8_t)(token >> 16);
        return REII_BRK_OK;
    }
    case REII_BRK_RELEASE: {
        const uint16_t next_seq = console->brake_rf_seq == UINT16_MAX ? 1 : console->brake_rf_seq + 1;
        if (console->brake != BRAKE_ARMED || !console->brake_release_armed || !owns_release || request->seq != next_seq) {
            return brake_home_inhibit(board, console) ? REII_BRK_INHIBITED : REII_BRK_DISARMED;
        }
        const reii_brk_result result = start_brake_test(board, console, brake_mask, BRAKE_RELEASED);
        if (result == REII_BRK_OK) {
            console->brake_rf_seq = (uint16_t)request->seq;
            reply[0] = REII_BRK_MAGNET_HIGH | REII_BRK_LATCH_HIGH;
        }
        return result;
    }
    default:
        return REII_BRK_BAD_REQUEST;
    }
}

static reii_load_status run_radio_load_command(board_io *board, uint32_t *load_run,
                                               const reii_rf_frame *request, uint8_t reply[3])
{
    const uint8_t operation = request->data[0];
    const uint8_t gpa = request->data[1];
    if (request->data[2] || request->data[3]) {
        return REII_LOAD_BAD_REQUEST;
    }
    if (operation == REII_LOAD_START) {
        if (gpa != REII_HX711_DATA_GPA) {
            return REII_LOAD_MAPPING;
        }
        *load_run = 0;
        if (!configure_hx711(board)) {
            return REII_LOAD_SETUP;
        }
        *load_run = request->run;
        reply[0] = REII_HX711_DATA_GPA;
        return REII_LOAD_OK;
    }
    if (gpa != 0) {
        return REII_LOAD_BAD_REQUEST;
    }
    if (operation == REII_LOAD_INFO) {
        reply[0] = REII_LOAD_BENCH_VERSION;
        reply[1] = REII_HX711_DATA_GPA;
        return REII_LOAD_OK;
    }
    if (operation != REII_LOAD_READ) {
        return REII_LOAD_BAD_REQUEST;
    }
    if (*load_run != request->run) {
        return REII_LOAD_UNVERIFIED;
    }
    int32_t count;
    const reii_load_status status = sensor_bench_read_load(false, &count);
    if (status == REII_LOAD_OK || status == REII_LOAD_SATURATED) {
        const uint32_t bits = (uint32_t)count;
        reply[0] = (uint8_t)bits;
        reply[1] = (uint8_t)(bits >> 8);
        reply[2] = (uint8_t)(bits >> 16);
    }
    return status;
}

static bool queue_sensor_request(const bench_tasks *tasks, bench_console *console, const sensor_request *request)
{
    if (console->sensor_busy || xQueueSend(tasks->sensor_requests, request, 0) != pdTRUE) {
        return false;
    }
    console->sensor_busy = true;
    return true;
}

static void sensor_task(void *context)
{
    const bench_tasks *tasks = context;
    uint32_t load_run = 0;
    sensor_request request;
    for (;;) {
        if (xQueueReceive(tasks->sensor_requests, &request, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        control_event complete = {.kind = CONTROL_SENSOR_COMPLETE, .wireless = request.wireless};
        if (request.wireless) {
            complete.frame.run = request.frame.run;
            complete.frame.seq = request.frame.seq;
            if (request.frame.kind == REII_ENCODER_REQUEST) {
                complete.frame.kind = REII_ENCODER_RESULT;
                complete.frame.data[0] = sensor_bench_radio_encoder(&request.frame, &complete.frame.data[1]);
            } else {
                complete.frame.kind = REII_LOAD_RESULT;
                complete.frame.data[0] = run_radio_load_command(tasks->board, &load_run, &request.frame,
                                                                &complete.frame.data[1]);
            }
        } else if (strncmp(request.line, "SENS LOAD ", 10) == 0) {
            load_run = 0;
            if (tasks->expander_ready && configure_hx711(tasks->board)) {
                printf("SENS_LOAD,gpa=%d\n", REII_HX711_DATA_GPA);
            } else {
                puts("SENS_ERROR,load_setup");
            }
        } else if (!sensor_bench_command(request.line, request.outputs_active)) {
            puts("SENS_ERROR,unknown_command");
        }
        /* Publish completion before flushing console output. */
        xQueueSend(tasks->control_events, &complete, portMAX_DELAY);
        if (!request.wireless) {
            fflush(stdout);
        }
    }
}

static bool encoder_radio_allowed(const bench_console *console, const reii_rf_frame *request)
{
    return !brake_active(console)
        || (console->brake == BRAKE_RELEASED && console->brake_rf_run != 0
            && request->run == console->brake_rf_run && request->data[0] == REII_ENCODER_READ
            && request->data[1] == REII_ENCODER_HOIST && request->data[2] == 0 && request->data[3] == 0);
}

static bool configure_lateral_mapping(board_io *board)
{
#if REII_LATERAL_ENABLE_GPA >= 0
    board->lateral_enable_ready = configure_low_output(board, lateral_enable_mask);
    return lateral_bench_configure_enable(set_lateral_enable, board);
#else
    (void)board;
    return false;
#endif
}

static reii_lat_status run_radio_lateral_command(board_io *board, bench_console *console,
                                                const reii_rf_frame *request, uint8_t reply[3])
{
    if (brake_active(console) || (console->sensor_busy && request->data[0] != REII_LAT_STOP)) {
        return REII_LAT_BUSY;
    }
    if (request->data[0] == REII_LAT_MAP) {
        if (request->data[1] != REII_LATERAL_ENABLE_GPA || request->data[2] || request->data[3]) {
            return REII_LAT_BAD_REQUEST;
        }
        if (lateral_bench_active() || brake_pin_conflict()) {
            return REII_LAT_BUSY;
        }
        if (!configure_lateral_mapping(board)) {
            return REII_LAT_LOW_UNCONFIRMED;
        }
        reply[0] = lateral_bench_flags();
        return REII_LAT_OK;
    }
    const reii_lat_status result = lateral_bench_radio_command(request, reply);
    if (result == REII_LAT_ARMED || result == REII_LAT_RUNNING) {
        console->run = 0;  /* Cancel the hoist PWM stream arm. */
    }
    return result;
}

static void handle_console_line(const bench_tasks *tasks, bench_console *console)
{
    board_io *board = tasks->board;
    const bool expander_ready = tasks->expander_ready;
    console->line[console->used] = '\0';
    if (strncmp(console->line, "BRK ", 4) == 0) {
        handle_brake_command(board, expander_ready, console, console->line + 4);
        return;
    }
    const bool outputs_active = brake_active(console) || lateral_bench_active();
    if (strncmp(console->line, "SENS LOAD ", 10) == 0) {
        char expected[sizeof("SENS LOAD 0")];
        snprintf(expected, sizeof expected, "SENS LOAD %d", REII_HX711_DATA_GPA);
        if (strcmp(console->line, expected) != 0 || outputs_active) {
            puts("SENS_ERROR,check_load_mapping_and_idle");
            fflush(stdout);
            return;
        }
    }
    if (strncmp(console->line, "SENS ", 5) == 0 || strcmp(console->line, "ENC") == 0
        || strcmp(console->line, "ENC ZERO") == 0) {
        sensor_request request = {.outputs_active = outputs_active};
        memcpy(request.line, console->line, console->used + 1);
        if (!queue_sensor_request(tasks, console, &request)) {
            brake_console_reply("SENS_ERROR,busy\r\n");
        }
        return;
    }
    if (brake_active(console)) {
        if (strncmp(console->line, "LAT ", 4) == 0) {
            puts("LAT_BLOCKED,brake_active");
            fflush(stdout);
        }
        return;
    }
    if (console->sensor_busy && strncmp(console->line, "LAT ", 4) == 0
        && strcmp(console->line, "LAT STOP") != 0 && strcmp(console->line, "LAT DISABLE") != 0
        && strcmp(console->line, "LAT STATUS") != 0) {
        brake_console_reply("LAT_BUSY\r\n");
        return;
    }
    if (strncmp(console->line, "LAT MAP ", 8) == 0) {
#if REII_LATERAL_ENABLE_GPA >= 0
        char expected[sizeof("LAT MAP 0")];
        snprintf(expected, sizeof expected, "LAT MAP %d", REII_LATERAL_ENABLE_GPA);
        if (strcmp(console->line, expected) == 0 && !outputs_active && expander_ready && !brake_pin_conflict()) {
            if (configure_lateral_mapping(board)) {
                lateral_bench_command("LAT STATUS");
            } else {
                puts("LAT_ERROR,enable_setup");
            }
        } else {
            puts("LAT_ERROR,check_enable_mapping_and_idle");
        }
#else
        puts("LAT_ERROR,enable_unmapped");
#endif
        fflush(stdout);
        return;
    }
    if (lateral_bench_command(console->line)) {
        if (lateral_bench_active()) {
            console->run = 0;
        }
        if (strcmp(console->line, "HELP") == 0) {
            puts("BRK HELP for USB brake signal tests");
        }
        fflush(stdout);
        return;
    }

    uint32_t run;
    int consumed = 0;
    if (console->used == sizeof("PWM30 00000000") - 1
        && sscanf(console->line, "PWM30 %8" SCNx32 "%n", &run, &consumed) == 1
        && consumed == (int)console->used && run != 0) {
        if (lateral_bench_active()) {
            puts("PWM_ERROR,lateral_active");
        } else {
            console->run = run;
            console->armed_ms = now_ms();
            printf("PWM_ARMED,%08" PRIx32 ",%d\n", run, PWM_STREAM_SECONDS);
        }
        fflush(stdout);
    }
}

static void poll_console(const bench_tasks *tasks, bench_console *console)
{
    uint8_t incoming[32];
    const int length = usb_serial_jtag_read_bytes(incoming, sizeof incoming, 0);
    for (int i = 0; i < length; ++i) {
        const uint8_t byte = incoming[i];
        if (byte == '\r' || byte == '\n') {
            if (!console->discard_line && console->used) {
                poll_brake_test(tasks->board, console);
                lateral_bench_poll();
                handle_console_line(tasks, console);
            }
            console->used = 0;
            console->discard_line = false;
        } else if (!console->discard_line) {
            if (byte < ' ' || byte > '~' || console->used == sizeof console->line - 1) {
                console->discard_line = true;
            } else {
                console->line[console->used++] = (char)byte;
            }
        }
    }
}

typedef struct {
    reii_rf_frame frame;
    pwm_bench_result measurement;
} hoist_pwm_result;

static void prepare_radio_reply(const bench_tasks *tasks, bench_console *console,
                                hoist_pwm_result *last_pwm, const reii_rf_frame *request)
{
    board_io *board = tasks->board;
    radio_reply reply = {0};
    if ((lateral_bench_active() && !lateral_bench_radio_active())
        || (brake_active(console) && console->brake_rf_run == 0)) {
        xQueueOverwrite(tasks->radio_replies, &reply);
        return;
    }

    reply.frame.run = request->run;
    reply.frame.seq = request->seq;
    reply.send = true;
    if (request->kind == REII_LATERAL_REQUEST
        && (!lateral_bench_radio_running() || request->data[0] == REII_LAT_STOP || request->data[0] == REII_LAT_KEEP
            || request->data[0] == REII_LAT_MOTION_TICK)) {
        reply.frame.kind = REII_LATERAL_RESULT;
        reply.frame.data[0] = run_radio_lateral_command(board, console, request, &reply.frame.data[1]);
    } else if (lateral_bench_active()) {
        reply.send = false;
    } else if (request->kind == REII_BRAKE_REQUEST) {
        reply.frame.kind = REII_BRAKE_RESULT;
        reply.frame.data[0] = run_radio_brake_command(board, console, request, &reply.frame.data[1]);
    } else if ((request->kind == REII_LOAD_REQUEST && !brake_active(console))
               || (request->kind == REII_ENCODER_REQUEST && encoder_radio_allowed(console, request))) {
        const sensor_request sample = {.frame = *request, .wireless = true};
        if (queue_sensor_request(tasks, console, &sample)) {
            return;
        }
        const bool load = request->kind == REII_LOAD_REQUEST;
        reply.frame.kind = load ? REII_LOAD_RESULT : REII_ENCODER_RESULT;
        reply.frame.data[0] = load ? REII_LOAD_BUSY : REII_ENCODER_UNAVAILABLE;
    } else if (!brake_active(console) && request->kind == REII_PING) {
        reply.frame = *request;
        reply.frame.kind = REII_PONG;
    } else if (!brake_active(console) && !console->sensor_busy && request->kind == REII_PWM_REQUEST) {
        bool stream = false;
        if (request->run != last_pwm->frame.run || request->seq != last_pwm->frame.seq) {
            if (tasks->pwm_status == ESP_OK) {
                stream = request->run == console->run && now_ms() - console->armed_ms < PWM_STREAM_ARM_MS;
                if (stream) {
                    console->run = 0;
                }
                /* The legacy scope test owns the outputs until its waveform ends. */
                last_pwm->measurement = pwm_bench_measure(request->data, stream);
            } else {
                printf("PWM_ERROR,setup,%s\n", esp_err_to_name(tasks->pwm_status));
            }
            last_pwm->frame = (reii_rf_frame){.run = request->run, .seq = request->seq, .kind = REII_PWM_RESULT};
            memcpy(last_pwm->frame.data, last_pwm->measurement.duty, REII_PWM_CHANNELS);
            last_pwm->frame.data[REII_PWM_CHANNELS] = last_pwm->measurement.flags;
        }
        reply.frame = last_pwm->frame;
        reply.pwm = last_pwm->measurement;
        /* The stream exceeds the reply window. A repeat reads the cached measurement. */
        reply.send = !stream;
    } else {
        reply.send = false;
    }
    xQueueOverwrite(tasks->radio_replies, &reply);
}

static void handle_control_event(const bench_tasks *tasks, bench_console *console,
                                 hoist_pwm_result *last_pwm, const control_event *event)
{
    radio_reply reply = {0};
    switch (event->kind) {
    case CONTROL_RADIO_REQUEST:
        prepare_radio_reply(tasks, console, last_pwm, &event->frame);
        return;
    case CONTROL_RELEASE_ACTIVE:
        reply.send = console->brake == BRAKE_RELEASED && console->brake_rf_run == event->frame.run
            && console->brake_rf_seq == event->frame.seq;
        break;
    case CONTROL_RADIO_STOP:
        lateral_bench_abort_radio();
        if (console->brake_rf_run) {
            finish_brake_test(tasks->board, console, "BRK_LINK_STOP");
        }
        break;
    case CONTROL_SENSOR_COMPLETE:
        console->sensor_busy = false;
        if (!event->wireless) {
            return;
        }
        reply.send = true;
        reply.frame = event->frame;
        break;
    }
    xQueueOverwrite(tasks->radio_replies, &reply);
}

static void control_task(void *context)
{
    const bench_tasks *tasks = context;
    bench_console console = {.brake = tasks->brake_ready ? BRAKE_IDLE : BRAKE_UNCONFIGURED};
    hoist_pwm_result last_pwm = {0};
    for (;;) {
        poll_brake_test(tasks->board, &console);
        lateral_bench_poll();
        if (tasks->usb_ready) {
            poll_console(tasks, &console);
        }
        control_event event;
        if (xQueueReceive(tasks->control_events, &event, 1) == pdTRUE) {
            poll_brake_test(tasks->board, &console);
            lateral_bench_poll();
            handle_control_event(tasks, &console, &last_pwm, &event);
        }
    }
}

static radio_reply ask_control(const bench_tasks *tasks, control_event_kind kind, reii_rf_frame frame)
{
    const control_event event = {.kind = kind, .frame = frame};
    radio_reply reply = {0};
    xQueueSend(tasks->control_events, &event, portMAX_DELAY);
    xQueueReceive(tasks->radio_replies, &reply, portMAX_DELAY);
    return reply;
}

static void log_radio_reply(const radio_reply *reply, reii_tx_report tx)
{
    const reii_rf_frame *frame = &reply->frame;
    if (frame->kind == REII_PWM_RESULT) {
        const pwm_bench_result *pwm = &reply->pwm;
        printf("PWM_CHECK,%08" PRIx32 ",%" PRIu32 ",period_us=%u/%u/%u,duty=%u/%u/%u,"
               "pulses=%u/%u/%u,span_us=%" PRIu32 "/%" PRIu32 "/%" PRIu32 ",flags=%u\n",
               frame->run, frame->seq,
               (unsigned)pwm->period_us[0], (unsigned)pwm->period_us[1], (unsigned)pwm->period_us[2],
               (unsigned)frame->data[0], (unsigned)frame->data[1], (unsigned)frame->data[2],
               pwm->pulses[0], pwm->pulses[1], pwm->pulses[2],
               pwm->span_us[0], pwm->span_us[1], pwm->span_us[2], (unsigned)frame->data[REII_PWM_CHANNELS]);
        fflush(stdout);
    } else if (frame->kind == REII_PONG) {
        printf("RF_RX,%08" PRIx32 ",%" PRIu32 ",%s,%d\n",
               frame->run, frame->seq, reii_rf_tx_name(tx.state), tx.retries);
    }
}

static void radio_task(void *context)
{
    const bench_tasks *tasks = context;
    for (;;) {
        uint8_t payload[REII_RF_SIZE];
        const int received = reii_rf_receive(tasks->radio, payload);
        if (received < 0) {
            ask_control(tasks, CONTROL_RADIO_STOP, (reii_rf_frame){0});
            puts("RF_ERROR,radio_rx");
            break;
        }
        reii_rf_frame frame;
        if (received == 1 && reii_frame_decode(payload, &frame)) {
            const bool stop = (frame.kind == REII_LATERAL_REQUEST && frame.data[0] == REII_LAT_STOP)
                || (frame.kind == REII_BRAKE_REQUEST && frame.data[0] == REII_BRK_STOP);
            /* Apply STOP while the ground station is still turning around. */
            radio_reply reply = {0};
            if (stop) {
                reply = ask_control(tasks, CONTROL_RADIO_REQUEST, frame);
            }
            vTaskDelay(pdMS_TO_TICKS(REII_RF_TURN_MS) + 1);
            if (!stop) {
                reply = ask_control(tasks, CONTROL_RADIO_REQUEST, frame);
            }
            reii_tx_report tx = {0};
            if (reply.send) {
                reii_frame_encode(payload, reply.frame);
                const bool released = frame.kind == REII_BRAKE_REQUEST && frame.data[0] == REII_BRK_RELEASE
                    && reply.frame.data[0] == REII_BRK_OK;
                tx = reii_rf_send(tasks->radio, payload);
                if (released && tx.state == REII_TX_MAX_RT
                    && ask_control(tasks, CONTROL_RELEASE_ACTIVE, frame).send) {
                    tx = reii_rf_send(tasks->radio, payload);
                }
                const bool listening = reii_rf_listen(tasks->radio);
                if (!listening || (released && tx.state != REII_TX_ACK)) {
                    ask_control(tasks, CONTROL_RADIO_STOP, frame);
                }
                if (!listening) {
                    puts("RF_ERROR,turnaround");
                    break;
                }
            }
            log_radio_reply(&reply, tx);
        }
        vTaskDelay(1);
    }
    vTaskDelete(NULL);
}

void app_main(void)
{
    /* This bench app requires isolated brake and hoist loads. Lateral power
     * tests use a secured motor, verified PA3 and an independent stop path.
     */
    output(REII_RF_MCP_RESET_GPIO, GPIO_MODE_OUTPUT_OD, 0);
    output(REII_RF_SD_CS_GPIO, GPIO_MODE_OUTPUT, 1);
    output(REII_RF_ADS1220_CS_GPIO, GPIO_MODE_OUTPUT, 1);
    output(REII_RF_CSN_GPIO, GPIO_MODE_OUTPUT, 1);
    output(REII_RF_3V3P_ENABLE_GPIO, GPIO_MODE_OUTPUT, 1);
    esp_rom_delay_us(20000);
    ESP_ERROR_CHECK(gpio_set_level(REII_RF_MCP_RESET_GPIO, 1));
    esp_rom_delay_us(2000);

    usb_serial_jtag_driver_config_t usb = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    const bool usb_ready = usb_serial_jtag_driver_install(&usb) == ESP_OK;
    if (usb_ready) {
        usb_serial_jtag_vfs_use_driver();
    } else {
        printf("PWM_ERROR,stream_console\n");
    }

    static board_io board;
    board.expander_lock = xSemaphoreCreateRecursiveMutex();
    ESP_ERROR_CHECK(board.expander_lock ? ESP_OK : ESP_ERR_NO_MEM);
    const bool expander_ready = setup_expander(&board);
    bool brake_ready = false;
    if (expander_ready) {
        if (!brake_pin_conflict() && configure_brake_low(&board)) {
            brake_ready = true;
            puts("BRK_READY,BRK HELP for USB brake signal tests");
        } else {
            puts("BRK_ERROR,output_setup");
        }
    }
    lateral_bench_init();
    sensor_bench_init();

    static const reii_rf radio = {&board, esp_spi, esp_ce, esp_rom_delay_us, now_ms};
    bool radio_ready = false;
    if (!expander_ready) {
        printf("RF_ERROR,expander_init\n");
    } else {
        radio_ready = setup_radio(&board, &radio);
    }
    const esp_err_t pwm_status = radio_ready ? pwm_bench_init() : ESP_ERR_INVALID_STATE;
    if (radio_ready) {
        if (pwm_status != ESP_OK) {
            printf("PWM_ERROR,setup,%s\n", esp_err_to_name(pwm_status));
        }
        printf("RF_READY,%d,%d,%d,%d,%d,%d,GPA%d\n",
               REII_RF_VERSION, REII_RF_CHANNEL, REII_RF_KBPS, REII_RF_POWER,
               REII_RF_ARC, REII_RF_ARD_US, REII_RF_CE_GPA);
    }

    static bench_tasks tasks;
    tasks = (bench_tasks){
        .board = &board, .radio = &radio, .expander_ready = expander_ready,
        .usb_ready = usb_ready, .brake_ready = brake_ready, .pwm_status = pwm_status,
        .control_events = xQueueCreate(4, sizeof(control_event)),
        .radio_replies = xQueueCreate(1, sizeof(radio_reply)),
        .sensor_requests = xQueueCreate(1, sizeof(sensor_request)),
    };
    ESP_ERROR_CHECK(tasks.control_events && tasks.radio_replies && tasks.sensor_requests ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(sensor_task, "bench_sensors", 4096, &tasks, SENSOR_PRIORITY, NULL) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(control_task, "bench_control", 6144, &tasks, CONTROL_PRIORITY, NULL) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);
    if (radio_ready) {
        ESP_ERROR_CHECK(xTaskCreate(radio_task, "bench_radio", 4096, &tasks, RADIO_PRIORITY, NULL) == pdPASS
                        ? ESP_OK : ESP_ERR_NO_MEM);
    }
    puts("BENCH_TASKS_READY");
}
