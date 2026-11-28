#include "reii_rf.h"
#include <string.h>

#if REII_RF_CHANNEL < 0 || REII_RF_CHANNEL > 125
#error "Set REII_RF_CHANNEL to a valid nRF24L01+ channel"
#endif
#if REII_RF_POWER < 0 || REII_RF_POWER > 3 || REII_RF_ARC < 0 || REII_RF_ARC > 3
#error "This bench setup supports RF power code and ARC values from 0 to 3"
#endif

#if REII_RF_KBPS == 250
#define RATE_BITS 0x20
#elif REII_RF_KBPS == 1000
#define RATE_BITS 0x00
#elif REII_RF_KBPS == 2000
#define RATE_BITS 0x08
#else
#error "Choose 250, 1000, or 2000 for REII_RF_KBPS"
#endif

enum {
    REG_CONFIG = 0x00, REG_EN_AA = 0x01, REG_EN_RXADDR = 0x02,
    REG_SETUP_AW = 0x03, REG_SETUP_RETR = 0x04, REG_RF_CH = 0x05,
    REG_RF_SETUP = 0x06, REG_STATUS = 0x07, REG_OBSERVE_TX = 0x08,
    REG_RX_ADDR_P0 = 0x0A, REG_TX_ADDR = 0x10, REG_RX_PW_P0 = 0x11,
    REG_FIFO_STATUS = 0x17, REG_DYNPD = 0x1C, REG_FEATURE = 0x1D,
    CMD_W_REGISTER = 0x20, CMD_RX_PAYLOAD = 0x61, CMD_TX_PAYLOAD = 0xA0,
    CMD_FLUSH_TX = 0xE1, CMD_FLUSH_RX = 0xE2, CMD_NOP = 0xFF,
    STATUS_RESERVED = 0x80, STATUS_RX_DR = 0x40,
    STATUS_TX_DS = 0x20, STATUS_MAX_RT = 0x10,
    FIFO_RESERVED = 0x8C, FIFO_RX_EMPTY = 0x01,
    CONFIG_CRC16 = 0x0C, CONFIG_PWR_UP = 0x02, CONFIG_PRIM_RX = 0x01
};

static bool transfer(const reii_rf *r, uint8_t cmd, const uint8_t *out,
                     uint8_t *in, size_t count, uint8_t *status)
{
    uint8_t tx[REII_RF_SIZE + 1] = {0};
    uint8_t rx[REII_RF_SIZE + 1];
    tx[0] = cmd;
    if (out) {
        memcpy(tx + 1, out, count);
    }
    if (!r->spi(r->context, tx, rx, count + 1)) {
        return false;
    }
    if (in) {
        memcpy(in, rx + 1, count);
    }
    if (status) {
        *status = rx[0];
    }
    return true;
}

static bool command(const reii_rf *r, uint8_t cmd)
{
    return transfer(r, cmd, NULL, NULL, 0, NULL);
}

static bool write_reg(const reii_rf *r, uint8_t reg, uint8_t value)
{
    return transfer(r, CMD_W_REGISTER | reg, &value, NULL, 1, NULL);
}

static bool read_reg(const reii_rf *r, uint8_t reg, uint8_t *value)
{
    return transfer(r, reg, NULL, value, 1, NULL);
}

static bool set_and_check(const reii_rf *r, uint8_t reg, uint8_t value, uint8_t mask)
{
    uint8_t readback;
    return write_reg(r, reg, value) && read_reg(r, reg, &readback)
        && (readback & mask) == (value & mask);
}

static bool set_address(const reii_rf *r, uint8_t reg)
{
    static const uint8_t address[] = {0xC7, 0x35, 0xE2, 0x7D, 0xA6};
    uint8_t readback[sizeof address];
    return transfer(r, CMD_W_REGISTER | reg, address, NULL, sizeof address, NULL)
        && transfer(r, reg, NULL, readback, sizeof readback, NULL)
        && memcmp(address, readback, sizeof address) == 0;
}

bool reii_rf_init(const reii_rf *r)
{
    if (!r->ce(r->context, false)) {
        return false;
    }
    /* Allow module power-on reset to finish before issuing SPI commands. */
    r->delay_us(110000);
    const uint8_t retry = (((REII_RF_ARD_US / 250) - 1) << 4) | REII_RF_ARC;
    const uint8_t rf_setup = RATE_BITS | (REII_RF_POWER << 1);
    uint8_t probe_channel = REII_RF_CHANNEL == 42 ? 43 : 42;
    if (!set_and_check(r, REG_CONFIG, CONFIG_CRC16, 0x7F)
        || !set_and_check(r, REG_RF_CH, probe_channel, 0x7F)
        || !set_and_check(r, REG_RF_CH, REII_RF_CHANNEL, 0x7F)
        || !set_and_check(r, REG_RF_SETUP, rf_setup, 0x2E)
        || !set_and_check(r, REG_SETUP_AW, 3, 0x03)
        || !set_and_check(r, REG_EN_AA, 1, 0x3F)
        || !set_and_check(r, REG_EN_RXADDR, 1, 0x3F)
        || !set_and_check(r, REG_SETUP_RETR, retry, 0xFF)
        || !set_and_check(r, REG_DYNPD, 0, 0x3F)
        || !set_and_check(r, REG_FEATURE, 0, 0x07)
        || !set_and_check(r, REG_RX_PW_P0, REII_RF_SIZE, 0x3F)
        || !set_address(r, REG_RX_ADDR_P0)
        || !set_address(r, REG_TX_ADDR)
        || !command(r, CMD_FLUSH_TX) || !command(r, CMD_FLUSH_RX)
        || !write_reg(r, REG_STATUS, STATUS_RX_DR | STATUS_TX_DS | STATUS_MAX_RT)
        || !set_and_check(r, REG_CONFIG, CONFIG_CRC16 | CONFIG_PWR_UP, 0x7F)) {
        return false;
    }
    r->delay_us(5000);
    return true;
}

bool reii_rf_listen(const reii_rf *r)
{
    if (!r->ce(r->context, false)
        || !write_reg(r, REG_CONFIG, CONFIG_CRC16 | CONFIG_PWR_UP | CONFIG_PRIM_RX)
        || !r->ce(r->context, true)) {
        return false;
    }
    r->delay_us(150);
    return true;
}

/* Return 1 for data, 0 for an empty FIFO and -1 for an SPI error. */
int reii_rf_receive(const reii_rf *r, uint8_t data[REII_RF_SIZE])
{
    uint8_t fifo;
    if (!read_reg(r, REG_FIFO_STATUS, &fifo) || (fifo & FIFO_RESERVED)) {
        return -1;
    }
    if (fifo & FIFO_RX_EMPTY) {
        return 0;
    }
    /* IRQ is unused. Poll the FIFO without writing registers while in RX. */
    if (!transfer(r, CMD_RX_PAYLOAD, NULL, data, REII_RF_SIZE, NULL)) {
        return -1;
    }
    return 1;
}

reii_tx_report reii_rf_send(const reii_rf *r, const uint8_t data[REII_RF_SIZE])
{
    reii_tx_report report = {REII_TX_IO, -1};
    const uint8_t tx_flags = STATUS_TX_DS | STATUS_MAX_RT;
    if (!r->ce(r->context, false)
        || !write_reg(r, REG_CONFIG, CONFIG_CRC16 | CONFIG_PWR_UP)
        || !write_reg(r, REG_STATUS, STATUS_RX_DR | tx_flags) || !command(r, CMD_FLUSH_TX)
        || !transfer(r, CMD_TX_PAYLOAD, data, NULL, REII_RF_SIZE, NULL)
        || !r->ce(r->context, true)) {
        return report;
    }
    r->delay_us(15);
    if (!r->ce(r->context, false)) {
        return report;
    }
    const uint32_t start = r->now_ms();
    report.state = REII_TX_TIMEOUT;
    while (r->now_ms() - start < 35) {
        uint8_t status;
        if (!transfer(r, CMD_NOP, NULL, NULL, 0, &status)
            || (status & STATUS_RESERVED) || (status & tx_flags) == tx_flags) {
            report.state = REII_TX_IO;
            break;
        }
        if (status & tx_flags) {
            uint8_t observe;
            if (read_reg(r, REG_OBSERVE_TX, &observe) && (observe & 0x0F) <= REII_RF_ARC) {
                report.state = (status & STATUS_MAX_RT) ? REII_TX_MAX_RT : REII_TX_ACK;
                report.retries = observe & 0x0F;
            } else {
                report.state = REII_TX_IO;
            }
            break;
        }
        r->delay_us(100);
    }
    if ((report.state != REII_TX_ACK && !command(r, CMD_FLUSH_TX))
        || !write_reg(r, REG_STATUS, tx_flags)) {
        return (reii_tx_report){REII_TX_IO, -1};
    }
    return report;
}

const char *reii_rf_tx_name(reii_tx_state state)
{
    switch (state) {
    case REII_TX_ACK: return "ack";
    case REII_TX_MAX_RT: return "max_rt";
    case REII_TX_TIMEOUT: return "tx_timeout";
    default: return "io";
    }
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8)
        | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_le32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4; i++) {
        p[i] = (uint8_t)(value >> (i * 8));
    }
}

static uint32_t pattern(reii_rf_frame frame)
{
    return UINT32_C(0xA6D94F31) ^ frame.run
        ^ (frame.seq * UINT32_C(0x9E3779B1)) ^ frame.kind;
}

static uint16_t data_frame_crc(const uint8_t *data)
{
    /* CRC-16/CCITT-FALSE over the header and data, before the CRC field. */
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < REII_RF_SIZE - 2; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
        }
    }
    return crc;
}

static bool has_data_payload(uint8_t kind)
{
    return kind == REII_PWM_REQUEST || kind == REII_PWM_RESULT
        || kind == REII_BRAKE_REQUEST || kind == REII_BRAKE_RESULT
        || kind == REII_LOAD_REQUEST || kind == REII_LOAD_RESULT
        || kind == REII_ENCODER_REQUEST || kind == REII_ENCODER_RESULT
        || kind == REII_LATERAL_REQUEST || kind == REII_LATERAL_RESULT;
}

void reii_frame_encode(uint8_t data[REII_RF_SIZE], reii_rf_frame frame)
{
    data[0] = 'R';
    data[1] = 'F';
    data[2] = REII_RF_VERSION;
    data[3] = frame.kind;
    put_le32(data + 4, frame.run);
    if (has_data_payload(frame.kind)) {
        data[8] = (uint8_t)frame.seq;
        data[9] = (uint8_t)(frame.seq >> 8);
        memcpy(data + 10, frame.data, sizeof frame.data);
        const uint16_t crc = data_frame_crc(data);
        data[14] = (uint8_t)crc;
        data[15] = (uint8_t)(crc >> 8);
    } else {
        put_le32(data + 8, frame.seq);
        put_le32(data + 12, pattern(frame));
    }
}

bool reii_frame_decode(const uint8_t data[REII_RF_SIZE], reii_rf_frame *frame)
{
    reii_rf_frame decoded = {.run = get_le32(data + 4), .kind = data[3]};
    if (data[0] != 'R' || data[1] != 'F' || data[2] != REII_RF_VERSION
        || decoded.run == 0) {
        return false;
    }
    if (decoded.kind == REII_PING || decoded.kind == REII_PONG) {
        decoded.seq = get_le32(data + 8);
        if (get_le32(data + 12) != pattern(decoded)) {
            return false;
        }
    } else if (has_data_payload(decoded.kind)) {
        decoded.seq = (uint32_t)data[8] | ((uint32_t)data[9] << 8);
        if (data_frame_crc(data) != ((uint16_t)data[14] | ((uint16_t)data[15] << 8))) {
            return false;
        }
        memcpy(decoded.data, data + 10, sizeof decoded.data);
        if (decoded.kind == REII_PWM_REQUEST) {
            if (decoded.data[REII_PWM_CHANNELS] != 0) {
                return false;
            }
            for (size_t i = 0; i < REII_PWM_CHANNELS; ++i) {
                if (decoded.data[i] < REII_PWM_MIN_DUTY || decoded.data[i] > REII_PWM_MAX_DUTY) {
                    return false;
                }
            }
        }
    } else {
        return false;
    }
    if (decoded.seq == 0) {
        return false;
    }
    *frame = decoded;
    return true;
}
