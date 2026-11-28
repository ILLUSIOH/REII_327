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
    BRAKE_RELEASE_LEASE_MS = 2000,
    BRAKE_RETRY_MS = 25,
    BRAKE_TOKEN_MASK = 0xffffff,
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
    return i2c_master_transmit(board->expander, data, sizeof data, 10) == ESP_OK;
}

static bool mcp_read(board_io *board, uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(board->expander, &reg, 1, value, 1, 10) == ESP_OK;
}

static bool set_port_a_output(board_io *board, uint8_t mask, bool high)
{
    uint8_t value = high ? (board->latch_a | mask) : (board->latch_a & ~mask);
    if (!mcp_write(board, MCP_OLATA, value)) {
        return false;
    }
    board->latch_a = value;
    return true;
}

static bool esp_ce(void *context, bool high)
{
    return set_port_a_output(context, ce_mask, high);
}

static bool configure_low_output(board_io *board, uint8_t mask)
{
    uint8_t direction;
    uint8_t readback;
    return mcp_read(board, MCP_IODIRA, &direction)
        && set_port_a_output(board, mask, false)
        && mcp_write(board, MCP_IODIRA, direction & ~mask)
        && mcp_read(board, MCP_IODIRA, &readback)
        && readback == (uint8_t)(direction & ~mask);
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
    return mcp_read(board, MCP_IODIRA, &direction) && (direction & hx711_mask)
        && mcp_read(board, MCP_GPPUA, &pulls) && mcp_write(board, MCP_GPPUA, pulls | hx711_mask)
        && sensor_bench_enable_load(read_hx711_data, board);
}

#if REII_LATERAL_ENABLE_GPA >= 0
static bool set_lateral_enable(void *context, bool high)
{
    board_io *board = context;
    if (!board->lateral_enable_ready) {
        return false;
    }
    uint8_t pins;
    if (set_port_a_output(board, lateral_enable_mask, high)
        && mcp_read(board, MCP_GPIOA, &pins)
        && ((pins & lateral_enable_mask) != 0) == high) {
        return true;
    }
    /* Keep subsequent CE writes from reasserting enable after an I2C error. */
    board->latch_a &= (uint8_t)~lateral_enable_mask;
    mcp_write(board, MCP_OLATA, board->latch_a);
    return false;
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
    char line[48];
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
    uint32_t load_rf_run;
    uint16_t brake_rf_seq;
    bool simulated_upper;
} bench_console;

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
    board->latch_a &= (uint8_t)~brake_mask;
    const uint8_t latch = board->latch_a | high;
    uint8_t pins;
    if (!mcp_write(board, MCP_OLATA, latch) || !mcp_read(board, MCP_GPIOA, &pins)
        || (pins & brake_mask) != high) {
        return false;
    }
    board->latch_a = latch;
    return true;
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
    if (write_brake_outputs(board, 0)) {
        console->brake = BRAKE_IDLE;
        if (event) {
            printf("%s,magnet=0,latch=0\n", event);
            fflush(stdout);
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
        if (now - console->release_keep_ms >= BRAKE_RELEASE_LEASE_MS) {
            finish_brake_test(board, console, "BRK_LINK_STOP");
        } else if (brake_home_inhibit(board, console)) {
            finish_brake_test(board, console, "BRK_HOME_STOP");
        } else if ((board->latch_a & latch_mask) && now_ms() - console->brake_since_ms >= BRAKE_LATCH_MS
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
    if (!mcp_read(board, MCP_GPIOA, &pins) || (released && (pins & brake_mask) != (board->latch_a & brake_mask))) {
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
    if (brake_active(console) || lateral_bench_active()) {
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
    console->brake = BRAKE_ARMED;
    console->brake_since_ms = now_ms();
    return REII_BRK_OK;
}

static void arm_brake_test(board_io *board, bench_console *console, const char *command)
{
    char expected[sizeof("ARM 0 0")];
    snprintf(expected, sizeof expected, "ARM %d %d", REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA);
    if (strcmp(command, expected) != 0) {
        printf("BRK_BLOCKED,verify_u4_mapping,use=BRK %s\n", expected);
        return;
    }
    switch (prepare_brake_arm(board, console)) {
    case REII_BRK_OK:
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
        printf("BRK STATUS | BRK HOME 1 | BRK HOME 0 | BRK ARM %d %d | BRK MAGNET | BRK LATCH | BRK RELEASE | BRK KEEP | BRK STOP\n",
               REII_BRAKE_MAGNET_GPA, REII_BRAKE_LATCH_GPA);
    } else if (!expander_ready) {
        puts("BRK_ERROR,expander_unavailable");
    } else if (status_requested) {
        report_brake_status(board, console, keep_release && console->brake_rf_run == 0);
        return;
    } else if (strncmp(command, "ARM", 3) == 0) {
        arm_brake_test(board, console, command);
    } else if (release_requested || strcmp(command, "MAGNET") == 0 || strcmp(command, "LATCH") == 0) {
        if (console->brake == BRAKE_ARMED && console->brake_rf_run == 0) {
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
        if (argument != (REII_BRAKE_MAGNET_GPA | (REII_BRAKE_LATCH_GPA << 8))) {
            return REII_BRK_MAPPING;
        }
        const reii_brk_result result = prepare_brake_arm(board, console);
        if (result != REII_BRK_OK) {
            return result;
        }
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
        if (console->brake != BRAKE_ARMED || !owns_release || request->seq != next_seq) {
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

static bool reply_to_radio_brake(const reii_rf *radio, board_io *board, bench_console *console,
                                const reii_rf_frame *request)
{
    /* Give the STM32 time to finish transmitting and start listening. */
    esp_rom_delay_us(REII_RF_TURN_MS * 1000);
    poll_brake_test(board, console);
    reii_rf_frame reply = {.kind = REII_BRAKE_RESULT, .run = request->run, .seq = request->seq};
    reply.data[0] = run_radio_brake_command(board, console, request, &reply.data[1]);
    uint8_t payload[REII_RF_SIZE];
    reii_frame_encode(payload, reply);
    const bool release_started = request->data[0] == REII_BRK_RELEASE && reply.data[0] == REII_BRK_OK;
    reii_tx_report tx = reii_rf_send(radio, payload);
    if (release_started && tx.state == REII_TX_MAX_RT) {
        /* A lost reply ACK can leave the peer waiting for an already started release.
         * Retry the same result once, subject to the local inhibit and existing timer.
         */
        poll_brake_test(board, console);
        if (console->brake == BRAKE_RELEASED) {
            tx = reii_rf_send(radio, payload);
        }
    }
    const bool listening = reii_rf_listen(radio);
    if (console->brake_rf_run && (!listening || (release_started && tx.state != REII_TX_ACK))) {
        finish_brake_test(board, console, "BRK_LINK_STOP");
    }
    poll_brake_test(board, console);
    return listening;
}

static reii_load_status run_radio_load_command(board_io *board, bench_console *console,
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
        console->load_rf_run = 0;
        if (!configure_hx711(board)) {
            return REII_LOAD_SETUP;
        }
        console->load_rf_run = request->run;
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
    if (console->load_rf_run != request->run) {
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

static bool send_sensor_reply(const reii_rf *radio, reii_rf_frame reply)
{
    uint8_t payload[REII_RF_SIZE];
    reii_frame_encode(payload, reply);
    reii_rf_send(radio, payload);
    return reii_rf_listen(radio);
}

static bool reply_to_radio_load(const reii_rf *radio, board_io *board, bench_console *console,
                                const reii_rf_frame *request)
{
    esp_rom_delay_us(REII_RF_TURN_MS * 1000);
    reii_rf_frame reply = {.kind = REII_LOAD_RESULT, .run = request->run, .seq = request->seq};
    reply.data[0] = run_radio_load_command(board, console, request, &reply.data[1]);
    return send_sensor_reply(radio, reply);
}

static bool encoder_radio_allowed(const bench_console *console, const reii_rf_frame *request)
{
    return !brake_active(console)
        || (console->brake == BRAKE_RELEASED && console->brake_rf_run != 0
            && request->run == console->brake_rf_run && request->data[0] == REII_ENCODER_READ
            && request->data[1] == REII_ENCODER_HOIST && request->data[2] == 0 && request->data[3] == 0);
}

static bool reply_to_radio_encoder(const reii_rf *radio, board_io *board, bench_console *console,
                                   const reii_rf_frame *request)
{
    esp_rom_delay_us(REII_RF_TURN_MS * 1000);
    poll_brake_test(board, console);
    reii_rf_frame reply = {.kind = REII_ENCODER_RESULT, .run = request->run, .seq = request->seq};
    reply.data[0] = sensor_bench_radio_encoder(request, &reply.data[1]);
    const bool listening = send_sensor_reply(radio, reply);
    if (!listening && console->brake_rf_run) {
        finish_brake_test(board, console, "BRK_LINK_STOP");
    }
    poll_brake_test(board, console);
    return listening;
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
    if (brake_active(console)) {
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

static bool reply_to_radio_lateral(const reii_rf *radio, board_io *board, bench_console *console,
                                   const reii_rf_frame *request)
{
    reii_rf_frame reply = {.kind = REII_LATERAL_RESULT, .run = request->run, .seq = request->seq};
    const bool stop = request->data[0] == REII_LAT_STOP;
    if (stop) {
        /* Apply STOP before waiting for the STM32 to enter receive mode. */
        reply.data[0] = run_radio_lateral_command(board, console, request, &reply.data[1]);
    }
    esp_rom_delay_us(REII_RF_TURN_MS * 1000);
    lateral_bench_poll();
    if (!stop) {
        reply.data[0] = run_radio_lateral_command(board, console, request, &reply.data[1]);
    }
    const bool listening = send_sensor_reply(radio, reply);
    if (!listening) {
        lateral_bench_abort_radio();
    }
    lateral_bench_poll();
    return listening;
}

static void handle_console_line(board_io *board, bool expander_ready, bench_console *console)
{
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
        } else {
            console->load_rf_run = 0;
            if (expander_ready && configure_hx711(board)) {
                printf("SENS_LOAD,gpa=%d\n", REII_HX711_DATA_GPA);
            } else {
                puts("SENS_ERROR,load_setup");
            }
        }
        fflush(stdout);
        return;
    }
    if (sensor_bench_command(console->line, outputs_active)) {
        fflush(stdout);
        return;
    }
    if (brake_active(console)) {
        if (strncmp(console->line, "LAT ", 4) == 0) {
            puts("LAT_BLOCKED,brake_active");
            fflush(stdout);
        }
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

static void poll_console(board_io *board, bool expander_ready, bench_console *console)
{
    uint8_t incoming[32];
    const int length = usb_serial_jtag_read_bytes(incoming, sizeof incoming, 0);
    for (int i = 0; i < length; ++i) {
        const uint8_t byte = incoming[i];
        if (byte == '\r' || byte == '\n') {
            if (!console->discard_line && console->used) {
                poll_brake_test(board, console);
                lateral_bench_poll();
                handle_console_line(board, expander_ready, console);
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

    board_io board = {0};
    const bool expander_ready = setup_expander(&board);
    bench_console console = {0};
    if (expander_ready) {
        if (!brake_pin_conflict() && configure_brake_low(&board)) {
            console.brake = BRAKE_IDLE;
            puts("BRK_READY,BRK HELP for USB brake signal tests");
        } else {
            puts("BRK_ERROR,output_setup");
        }
    }
    lateral_bench_init();
    sensor_bench_init();

    const reii_rf radio = {&board, esp_spi, esp_ce, esp_rom_delay_us, now_ms};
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

    reii_rf_frame last_pwm_reply = {0};
    pwm_bench_result last_pwm_measurement = {0};
    for (;;) {
        poll_brake_test(&board, &console);
        lateral_bench_poll();
        if (usb_ready) {
            poll_console(&board, expander_ready, &console);
        }
        /* A USB test and output-clear recovery retain exclusive use of the expander. */
        if ((lateral_bench_active() && !lateral_bench_radio_active())
            || (brake_active(&console) && console.brake_rf_run == 0)) {
            vTaskDelay(1);
            continue;
        }
        if (!radio_ready) {
            if (!usb_ready) {
                return;
            }
            vTaskDelay(1);
            continue;
        }
        uint8_t payload[REII_RF_SIZE];
        int received = reii_rf_receive(&radio, payload);
        if (received < 0) {
            lateral_bench_abort_radio();
            if (console.brake_rf_run) {
                finish_brake_test(&board, &console, "BRK_LINK_STOP");
            }
            printf("RF_ERROR,radio_rx\n");
            radio_ready = false;
            continue;
        }
        reii_rf_frame frame;
        const bool decoded = received == 1 && reii_frame_decode(payload, &frame);
        if (decoded && frame.kind == REII_LATERAL_REQUEST
            && (!lateral_bench_radio_running() || frame.data[0] == REII_LAT_STOP)) {
            radio_ready = reply_to_radio_lateral(&radio, &board, &console, &frame);
        } else if (lateral_bench_active()) {
            /* Service the local pulse deadline between radio checks. */
            vTaskDelay(1);
            continue;
        } else if (decoded && frame.kind == REII_BRAKE_REQUEST) {
            radio_ready = reply_to_radio_brake(&radio, &board, &console, &frame);
        } else if (decoded && !brake_active(&console) && frame.kind == REII_LOAD_REQUEST) {
            radio_ready = reply_to_radio_load(&radio, &board, &console, &frame);
        } else if (decoded && frame.kind == REII_ENCODER_REQUEST && encoder_radio_allowed(&console, &frame)) {
            radio_ready = reply_to_radio_encoder(&radio, &board, &console, &frame);
        } else if (decoded && !brake_active(&console)
                   && (frame.kind == REII_PING || frame.kind == REII_PWM_REQUEST)) {
            /* Let the ground station finish retrying and enter RX. */
            esp_rom_delay_us(REII_RF_TURN_MS * 1000);
            bool stream = false;
            if (frame.kind == REII_PWM_REQUEST) {
                if (frame.run != last_pwm_reply.run || frame.seq != last_pwm_reply.seq) {
                    /* An immediate retry of this request returns the saved measurement. */
                    if (pwm_status == ESP_OK) {
                        stream = !lateral_bench_active() && frame.run == console.run
                            && now_ms() - console.armed_ms < PWM_STREAM_ARM_MS;
                        if (stream) {
                            console.run = 0;
                        }
                        last_pwm_measurement = pwm_bench_measure(frame.data, stream);
                    } else {
                        printf("PWM_ERROR,setup,%s\n", esp_err_to_name(pwm_status));
                    }
                    last_pwm_reply = (reii_rf_frame){.run = frame.run, .seq = frame.seq, .kind = REII_PWM_RESULT};
                    memcpy(last_pwm_reply.data, last_pwm_measurement.duty, REII_PWM_CHANNELS);
                    last_pwm_reply.data[REII_PWM_CHANNELS] = last_pwm_measurement.flags;
                }
                frame = last_pwm_reply;
            } else {
                frame.kind = REII_PONG;
            }
            reii_tx_report tx = {0};
            bool listening = true;
            /* A stream exceeds the sender's reply window. It can fetch the saved result afterward. */
            if (!stream) {
                reii_frame_encode(payload, frame);
                tx = reii_rf_send(&radio, payload);
                listening = reii_rf_listen(&radio);
            }
            if (frame.kind == REII_PWM_RESULT) {
                printf("PWM_CHECK,%08" PRIx32 ",%" PRIu32 ",period_us=%u/%u/%u,duty=%u/%u/%u,"
                       "pulses=%u/%u/%u,span_us=%" PRIu32 "/%" PRIu32 "/%" PRIu32 ",flags=%u\n",
                       frame.run, frame.seq,
                       (unsigned)last_pwm_measurement.period_us[0], (unsigned)last_pwm_measurement.period_us[1],
                       (unsigned)last_pwm_measurement.period_us[2], (unsigned)frame.data[0], (unsigned)frame.data[1],
                       (unsigned)frame.data[2], last_pwm_measurement.pulses[0], last_pwm_measurement.pulses[1],
                       last_pwm_measurement.pulses[2], last_pwm_measurement.span_us[0], last_pwm_measurement.span_us[1],
                       last_pwm_measurement.span_us[2], (unsigned)frame.data[REII_PWM_CHANNELS]);
                fflush(stdout);
            } else {
                printf("RF_RX,%08" PRIx32 ",%" PRIu32 ",%s,%d\n",
                       frame.run, frame.seq, reii_rf_tx_name(tx.state), tx.retries);
            }
            if (!listening) {
                printf("RF_ERROR,turnaround\n");
                radio_ready = false;
            }
        }
        vTaskDelay(1);
    }
}
