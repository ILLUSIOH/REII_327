#include "reii_rf_stm32.h"
#include "reii_rf.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static uint32_t cycles_per_us;

enum { NRF_RF_CH = 0x05, NRF_FIFO_STATUS = 0x17, NRF_W_REGISTER = 0x20 };

typedef struct {
    SPI_HandleTypeDef *spi;
    bool gpio_spi;
    bool capture_startup;
    unsigned startup_transfers;
    HAL_StatusTypeDef last_result;
    uint8_t last_command;
    size_t last_reply_size;
    uint8_t last_reply[REII_RF_SIZE + 1];
} stm_radio_bus;

typedef struct {
    int expected;
    int readback;
} channel_probe;

static void stm_delay_us(uint32_t us)
{
    const uint32_t start = DWT->CYCCNT;
    while (DWT->CYCCNT - start < us * cycles_per_us) {
    }
}

static void transfer_with_gpio(const uint8_t *tx, uint8_t *rx, size_t size)
{
    for (size_t i = 0; i < size; ++i) {
        uint8_t data = 0;
        for (uint8_t bit = 0x80; bit != 0; bit >>= 1) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, (tx[i] & bit) ? GPIO_PIN_SET : GPIO_PIN_RESET);
            stm_delay_us(4);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
            stm_delay_us(4);
            if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET) {
                data |= bit;
            }
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        }
        rx[i] = data;
    }
}

static void use_gpio_spi(stm_radio_bus *bus)
{
    __HAL_SPI_DISABLE(bus->spi);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_15, GPIO_PIN_RESET);
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_13 | GPIO_PIN_15,
        .Mode = GPIO_MODE_OUTPUT_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(GPIOB, &pins);
    pins.Pin = GPIO_PIN_14;
    pins.Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOB, &pins);
    bus->gpio_spi = true;
}

static bool stm_spi(void *context, uint8_t *tx, uint8_t *rx, size_t size)
{
    stm_radio_bus *bus = context;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_OK;
    if (bus->gpio_spi) {
        transfer_with_gpio(tx, rx, size);
    } else {
        status = HAL_SPI_TransmitReceive(bus->spi, tx, rx, (uint16_t)size, 20);
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    if (bus->capture_startup) {
        ++bus->startup_transfers;
        bus->last_result = status;
        bus->last_command = tx[0];
        bus->last_reply_size = 0;
        if (status == HAL_OK) {
            memcpy(bus->last_reply, rx, size);
            bus->last_reply_size = size;
        }
    }
    return status == HAL_OK;
}

static bool stm_ce(void *context, bool high)
{
    (void)context;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return true;
}

static bool init_cycle_counter(void)
{
    cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t start = DWT->CYCCNT;
    for (unsigned i = 0; i < 32; ++i) {
        __NOP();
    }
    return cycles_per_us != 0 && DWT->CYCCNT != start;
}

static void send_line(UART_HandleTypeDef *uart, const char *line)
{
    HAL_UART_Transmit(uart, (const uint8_t *)line, (uint16_t)strlen(line), 100);
}

static int read_spi_register(stm_radio_bus *bus, uint8_t address)
{
    /* R_REGISTER takes the five-bit register address as the command byte. */
    uint8_t tx[] = {address, 0};
    uint8_t rx[sizeof tx];
    return stm_spi(bus, tx, rx, sizeof tx) ? rx[1] : -1;
}

static channel_probe probe_channel_write(stm_radio_bus *bus)
{
    channel_probe probe = {.expected = -1, .readback = -1};
    const int original = read_spi_register(bus, NRF_RF_CH);
    if (original < 0 || original > 125) {
        return probe;
    }

    probe.expected = original == 42 ? 43 : 42;
    uint8_t tx[] = {NRF_W_REGISTER | NRF_RF_CH, (uint8_t)probe.expected};
    uint8_t rx[sizeof tx];
    if (stm_spi(bus, tx, rx, sizeof tx)) {
        probe.readback = read_spi_register(bus, NRF_RF_CH);
    }
    /* Restore the original channel while CE is low. */
    tx[1] = (uint8_t)original;
    stm_spi(bus, tx, rx, sizeof tx);
    return probe;
}

static void read_register_hex(stm_radio_bus *bus, uint8_t address, char value[3])
{
    int readback = read_spi_register(bus, address);
    if (readback >= 0) {
        snprintf(value, 3, "%02X", (unsigned)readback);
    } else {
        memcpy(value, "--", 3);
    }
}

static void send_radio_init_error(UART_HandleTypeDef *uart, stm_radio_bus *bus,
                                  channel_probe hardware, channel_probe gpio)
{
    static const char hex[] = "0123456789ABCDEF";
    char reply[2 * sizeof bus->last_reply + 1];
    for (size_t i = 0; i < bus->last_reply_size; ++i) {
        reply[2 * i] = hex[bus->last_reply[i] >> 4];
        reply[2 * i + 1] = hex[bus->last_reply[i] & 0x0F];
    }
    reply[2 * bus->last_reply_size] = '\0';

    char channel[3];
    char fifo_status[3];
    read_register_hex(bus, NRF_RF_CH, channel);
    read_register_hex(bus, NRF_FIFO_STATUS, fifo_status);

    char line[164];
    snprintf(line, sizeof line,
             "ERR,radio_init,step=%u,hal=%u,cmd=%02X,rx=%s,ch=%s,fifo=%s,hal_ch=%d/%d,gpio_ch=%d/%d\r\n",
             bus->startup_transfers, (unsigned)bus->last_result, (unsigned)bus->last_command,
             bus->last_reply_size ? reply : "-", channel, fifo_status,
             hardware.readback, hardware.expected, gpio.readback, gpio.expected);
    send_line(uart, line);
}

static void send_info(UART_HandleTypeDef *uart)
{
    char line[96];
    snprintf(line, sizeof line, "CFG,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
             REII_RF_VERSION, REII_RF_CHANNEL, REII_RF_KBPS, REII_RF_POWER,
             REII_RF_ARC, REII_RF_ARD_US, REII_RF_TURN_MS, REII_RF_SIZE, REII_RF_REPLY_MS);
    send_line(uart, line);
}

static void run_probe(const reii_rf *radio, UART_HandleTypeDef *uart, reii_rf_frame request)
{
    uint8_t payload[REII_RF_SIZE];
    const bool pwm = request.kind == REII_PWM_REQUEST;
    const bool brake = request.kind == REII_BRAKE_REQUEST;
    const bool load = request.kind == REII_LOAD_REQUEST;
    const bool encoder = request.kind == REII_ENCODER_REQUEST;
    const bool lateral = request.kind == REII_LATERAL_REQUEST;
    uint8_t reply_kind = REII_PONG;
    if (pwm) {
        reply_kind = REII_PWM_RESULT;
    } else if (brake) {
        reply_kind = REII_BRAKE_RESULT;
    } else if (load) {
        reply_kind = REII_LOAD_RESULT;
    } else if (encoder) {
        reply_kind = REII_ENCODER_RESULT;
    } else if (lateral) {
        reply_kind = REII_LATERAL_RESULT;
    }
    reii_frame_encode(payload, request);
    uint32_t started = HAL_GetTick();
    reii_tx_report tx = reii_rf_send(radio, payload);
    const char *outcome = "radio_error";
    unsigned unexpected = 0;
    reii_rf_frame matched = {0};
    /* A missing hardware ACK can coexist with a valid PONG. */
    if ((tx.state == REII_TX_ACK || tx.state == REII_TX_MAX_RT) && reii_rf_listen(radio)) {
        outcome = "no_echo";
        while (HAL_GetTick() - started < REII_RF_REPLY_MS) {
            int received = reii_rf_receive(radio, payload);
            if (received < 0) {
                outcome = "radio_error";
                break;
            }
            if (received == 0) {
                stm_delay_us(150);
                continue;
            }
            reii_rf_frame response;
            if (reii_frame_decode(payload, &response) && response.kind == reply_kind
                && response.run == request.run && response.seq == request.seq) {
                outcome = "echo";
                matched = response;
                break;
            }
            ++unexpected;
        }
    }
    uint32_t elapsed = HAL_GetTick() - started;
    char line[144];
    if (pwm) {
        snprintf(line, sizeof line, "PWM_R,%08" PRIx32 ",%" PRIu32 ",%s,%d,%s,%" PRIu32 ",%u,%u,%u,%u,%u\r\n",
                 request.run, request.seq, reii_rf_tx_name(tx.state), tx.retries, outcome, elapsed, unexpected,
                 (unsigned)matched.data[0], (unsigned)matched.data[1], (unsigned)matched.data[2],
                 (unsigned)matched.data[REII_PWM_CHANNELS]);
    } else if (brake || load || encoder || lateral) {
        const char *tag = brake ? "BRK_R" : load ? "LOAD_R" : encoder ? "ENC_R" : "LAT_R";
        snprintf(line, sizeof line, "%s,%08" PRIx32 ",%" PRIu32 ",%s,%s,%u,%u,%u,%u\r\n",
                 tag,
                 request.run, request.seq, reii_rf_tx_name(tx.state), outcome,
                 (unsigned)matched.data[0], (unsigned)matched.data[1],
                 (unsigned)matched.data[2], (unsigned)matched.data[3]);
    } else {
        snprintf(line, sizeof line, "R,%08" PRIx32 ",%" PRIu32 ",%s,%d,%s,%" PRIu32 ",%u\r\n",
                 request.run, request.seq, reii_rf_tx_name(tx.state), tx.retries, outcome, elapsed, unexpected);
    }
    send_line(uart, line);
}

static void run_serial_probe(const reii_rf *radio, UART_HandleTypeDef *uart, const char *line)
{
    reii_rf_frame request = {.kind = REII_PING};
    char extra;
    const bool brake = strncmp(line, "B ", 2) == 0;
    const bool load = strncmp(line, "L ", 2) == 0;
    const bool encoder = strncmp(line, "E ", 2) == 0;
    const bool lateral = strncmp(line, "M ", 2) == 0;
    if (brake || load || encoder || lateral) {
        const char *invalid = brake ? "ERR,brake_request\r\n"
            : load ? "ERR,load_request\r\n" : encoder ? "ERR,encoder_request\r\n" : "ERR,lateral_request\r\n";
        unsigned data[4];
        if (sscanf(line + 2, "%8" SCNx32 " %5" SCNu32 " %3u %3u %3u %3u %c",
                   &request.run, &request.seq, &data[0], &data[1], &data[2], &data[3], &extra) != 6
            || request.run == 0 || request.seq == 0 || request.seq > UINT16_MAX) {
            send_line(uart, invalid);
            return;
        }
        for (size_t i = 0; i < sizeof request.data; ++i) {
            if (data[i] > UINT8_MAX) {
                send_line(uart, invalid);
                return;
            }
            request.data[i] = (uint8_t)data[i];
        }
        request.kind = brake ? REII_BRAKE_REQUEST : load ? REII_LOAD_REQUEST
            : encoder ? REII_ENCODER_REQUEST : REII_LATERAL_REQUEST;
        run_probe(radio, uart, request);
        return;
    }
    if (sscanf(line, "P %8" SCNx32 " %7" SCNu32 " %c", &request.run, &request.seq, &extra) == 2
        && request.run != 0 && request.seq != 0) {
        run_probe(radio, uart, request);
        return;
    }

    unsigned duty[REII_PWM_CHANNELS];
    if (sscanf(line, "PWM %8" SCNx32 " %5" SCNu32 " %3u %3u %3u %c",
               &request.run, &request.seq, &duty[0], &duty[1], &duty[2], &extra) != 5
        || request.run == 0 || request.seq == 0 || request.seq > UINT16_MAX) {
        send_line(uart, "ERR,expected_INFO_P_PWM_B_L_E_or_M\r\n");
        return;
    }
    for (size_t i = 0; i < REII_PWM_CHANNELS; ++i) {
        if (duty[i] < REII_PWM_MIN_DUTY || duty[i] > REII_PWM_MAX_DUTY) {
            send_line(uart, "ERR,pwm_duty_range\r\n");
            return;
        }
        request.data[i] = (uint8_t)duty[i];
    }
    request.kind = REII_PWM_REQUEST;
    run_probe(radio, uart, request);
}

void reii_rf_stm32_run(SPI_HandleTypeDef *spi, UART_HandleTypeDef *uart)
{
    stm_radio_bus bus = {.spi = spi, .capture_startup = true};
    const reii_rf radio = {&bus, stm_spi, stm_ce, stm_delay_us, HAL_GetTick};
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
    const bool timer_ok = init_cycle_counter();
    bool radio_ok = timer_ok && reii_rf_init(&radio);
    bus.capture_startup = false;
    channel_probe hardware = {-1, -1};
    channel_probe gpio = {-1, -1};
    if (timer_ok && !radio_ok) {
        hardware = probe_channel_write(&bus);
        use_gpio_spi(&bus);
        bus.startup_transfers = 0;
        bus.capture_startup = true;
        radio_ok = reii_rf_init(&radio);
        bus.capture_startup = false;
        if (!radio_ok) {
            gpio = probe_channel_write(&bus);
        }
    }
    char line[40];
    size_t used = 0;
    bool discard = false;
    for (;;) {
        uint8_t byte;
        if (HAL_UART_Receive(uart, &byte, 1, 25) != HAL_OK || byte == '\r') {
            continue;
        }
        if (byte != '\n') {
            if (used < sizeof line - 1 && byte >= 32 && byte <= 126 && !discard) {
                line[used++] = (char)byte;
            } else {
                discard = true;
            }
            continue;
        }
        line[used] = '\0';
        if (discard) {
            send_line(uart, "ERR,invalid_line\r\n");
        } else if (!timer_ok) {
            send_line(uart, "ERR,cycle_counter\r\n");
        } else if (strcmp(line, "SPIMODE") == 0) {
            send_line(uart, bus.gpio_spi ? "SPI,GPIO\r\n" : "SPI,HAL\r\n");
        } else if (!radio_ok) {
            send_radio_init_error(uart, &bus, hardware, gpio);
        } else if (strcmp(line, "INFO") == 0) {
            send_info(uart);
        } else if (used != 0) {
            run_serial_probe(&radio, uart, line);
        }
        used = 0;
        discard = false;
    }
}
