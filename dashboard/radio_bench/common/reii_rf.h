#ifndef REII_RF_H
#define REII_RF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Program the same settings into both radios. ARC=0 keeps auto-ACK on. */
#define REII_RF_CHANNEL 80
#define REII_RF_KBPS 250
#define REII_RF_POWER 0
#define REII_RF_ARC 3
#define REII_RF_ARD_US 1000
#define REII_RF_TURN_MS 20
#define REII_RF_REPLY_MS 120
#define REII_RF_VERSION 1
#define REII_RF_SIZE 16

typedef struct {
    void *context;
    bool (*spi)(void *context, uint8_t *tx, uint8_t *rx, size_t size);
    bool (*ce)(void *context, bool high);
    void (*delay_us)(uint32_t us);
    uint32_t (*now_ms)(void);
} reii_rf;

typedef enum {
    REII_TX_ACK,
    REII_TX_MAX_RT,
    REII_TX_TIMEOUT,
    REII_TX_IO
} reii_tx_state;

typedef struct {
    reii_tx_state state;
    int retries;  /* -1 when OBSERVE_TX has no completed result */
} reii_tx_report;

enum {
    REII_PING = 1,
    REII_PONG = 2,
    REII_PWM_REQUEST = 3,
    REII_PWM_RESULT = 4,
    REII_BRAKE_REQUEST = 5,
    REII_BRAKE_RESULT = 6,
    REII_LOAD_REQUEST = 7,
    REII_LOAD_RESULT = 8,
    REII_ENCODER_REQUEST = 9,
    REII_ENCODER_RESULT = 10,
    REII_LATERAL_REQUEST = 11,
    REII_LATERAL_RESULT = 12,
};

#define REII_LATERAL_BENCH_VERSION 1

enum {
    REII_LAT_INFO = 1,
    REII_LAT_MAP,
    REII_LAT_ARM,
    REII_LAT_START,
    REII_LAT_RESULT,
    REII_LAT_COUNT,
    REII_LAT_STOP,
    REII_LAT_ENABLE_TEST,
    REII_LAT_KEEP,
    REII_LAT_MOTION_INFO,
    REII_LAT_MOTION_ARM,
    REII_LAT_MOTION_REVERSE,
    REII_LAT_MOTION_FORWARD,
    REII_LAT_MOTION_TICK,
};

enum {
    REII_LAT_ENABLE_TIMED,
    REII_LAT_ENABLE_HOLD,
    REII_LAT_ENABLE_KEEP,
};

typedef enum {
    REII_LAT_OK,
    REII_LAT_ARMED,
    REII_LAT_RUNNING,
    REII_LAT_COMPLETE,
    REII_LAT_STOPPED,
    REII_LAT_BUSY,
    REII_LAT_UNMAPPED,
    REII_LAT_NOT_READY,
    REII_LAT_DISARMED,
    REII_LAT_BAD_REQUEST,
    REII_LAT_LOW_UNCONFIRMED,
    REII_LAT_NO_COUNT,
    REII_LAT_START_FAILED,
    REII_LAT_POSITION_LIMIT,
    REII_LAT_NO_PROGRESS,
    REII_LAT_WRONG_DIRECTION,
    REII_LAT_ENABLE_HIGH_UNCONFIRMED,
    REII_LAT_LINK_EXPIRED,
} reii_lat_status;

/* Ramp requests put the hold time in seconds in the duration field. */
enum {
    REII_LAT_OUTPUT_MASK = 0x03,
    REII_LAT_DURATION_HIGH = 0x04,
    REII_LAT_SCOPE = 0x08,
    REII_LAT_RAMP = 0x10,
    REII_LAT_RAMP_ENABLE = 0x20,
    REII_LAT_SETTINGS_MASK = 0x3f,
};

enum {
    REII_LAT_PWM_LOW = 1 << 0,
    REII_LAT_ENABLE_MAPPED = 1 << 1,
    REII_LAT_ENABLE_LOW = 1 << 2,
};

#define REII_ENCODER_BENCH_VERSION 1

enum {
    REII_ENCODER_INFO = 1,
    REII_ENCODER_READ,
    REII_ENCODER_FEATURES,
};

enum {
    REII_ENCODER_DURING_BRAKE_RELEASE = 1 << 0,
};

/* Encoder requests carry the operation, axis and two zero bytes. */
enum {
    REII_ENCODER_HOIST = 0,
    REII_ENCODER_LATERAL = 1,
};

/* READ result byte 0 contains the A/B bits or one of these error codes. */
enum {
    REII_ENCODER_A_HIGH = 1 << 0,
    REII_ENCODER_B_HIGH = 1 << 1,
    REII_ENCODER_UNAVAILABLE = 0x80,
    REII_ENCODER_OVER_RANGE,
    REII_ENCODER_SESSION_REQUIRED,
    REII_ENCODER_BAD_REQUEST,
};

#define REII_LOAD_BENCH_VERSION 1

enum {
    REII_LOAD_INFO = 1,
    REII_LOAD_START,
    REII_LOAD_READ,
};

typedef enum {
    REII_LOAD_OK,
    REII_LOAD_UNVERIFIED,
    REII_LOAD_WAITING,
    REII_LOAD_BUSY,
    REII_LOAD_SATURATED,
    REII_LOAD_IO_ERROR,
    REII_LOAD_DATA_LOW,
    REII_LOAD_MAPPING,
    REII_LOAD_SETUP,
    REII_LOAD_BAD_REQUEST,
} reii_load_status;

enum {
    REII_BRK_STOP = 1,
    REII_BRK_STATUS,
    REII_BRK_HOME,
    REII_BRK_ARM,
    REII_BRK_RELEASE,
    REII_BRK_KEEP,
    REII_BRK_FEATURES,
};

#define REII_BRK_FAST_TEST_MS 100U
#define REII_BRK_FAST_TEST_FLAG (1UL << 16)

typedef enum {
    REII_BRK_OK,
    REII_BRK_UNCONFIGURED,
    REII_BRK_INHIBITED,
    REII_BRK_BUSY,
    REII_BRK_MAPPING,
    REII_BRK_CONFLICT,
    REII_BRK_SETUP,
    REII_BRK_DISARMED,
    REII_BRK_UPPER_READ,
    REII_BRK_OUTPUT_READ,
    REII_BRK_READBACK,
    REII_BRK_LOW_UNCONFIRMED,
    REII_BRK_BAD_REQUEST,
} reii_brk_result;

enum {
    REII_BRK_UPPER_HIGH = 1 << 0,
    REII_BRK_SIMULATED_HIGH = 1 << 1,
    REII_BRK_MAGNET_HIGH = 1 << 2,
    REII_BRK_LATCH_HIGH = 1 << 3,
    REII_BRK_ARMED = 1 << 4,
};

#define REII_PWM_CHANNELS 3
#define REII_PWM_MIN_DUTY 10
#define REII_PWM_MAX_DUTY 90
#define REII_PWM_PERIOD_MASK 0x07U
#define REII_PWM_IDLE_SHIFT 3
#define REII_PWM_CARRIER_10_KHZ 0x40U

typedef struct {
    uint32_t run;
    uint32_t seq;
    uint8_t kind;
    /* Bench request and result frames carry four data bytes and an application CRC. */
    uint8_t data[REII_PWM_CHANNELS + 1];
} reii_rf_frame;

/* The SPI callback holds CSN low for the entire transfer. */
bool reii_rf_init(const reii_rf *radio);
bool reii_rf_listen(const reii_rf *radio);
int reii_rf_receive(const reii_rf *radio, uint8_t data[REII_RF_SIZE]);
reii_tx_report reii_rf_send(const reii_rf *radio, const uint8_t data[REII_RF_SIZE]);
const char *reii_rf_tx_name(reii_tx_state state);

void reii_frame_encode(uint8_t data[REII_RF_SIZE], reii_rf_frame frame);
bool reii_frame_decode(const uint8_t data[REII_RF_SIZE], reii_rf_frame *frame);

#endif
