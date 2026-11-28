#ifndef REII_RF_BOARD_CONFIG_H
#define REII_RF_BOARD_CONFIG_H

#include "driver/gpio.h"

/* nRF24L01+ SPI on the university board's J1 header. */
#define REII_RF_MOSI_GPIO GPIO_NUM_11
#define REII_RF_SCK_GPIO GPIO_NUM_12
#define REII_RF_MISO_GPIO GPIO_NUM_13
#define REII_RF_CSN_GPIO GPIO_NUM_17

/* MCP23017 bus and reset. */
#define REII_RF_MCP_SDA_GPIO GPIO_NUM_8
#define REII_RF_MCP_SCL_GPIO GPIO_NUM_9
#define REII_RF_MCP_RESET_GPIO GPIO_NUM_5
#define REII_RF_MCP_ADDRESS 0x20

#define REII_RF_SD_CS_GPIO GPIO_NUM_2
#define REII_RF_ADS1220_CS_GPIO GPIO_NUM_14
#define REII_RF_3V3P_ENABLE_GPIO GPIO_NUM_47

/* Hoist PWM bench outputs on J7 IO1, IO2 and IO3. */
#define REII_PWM_U_GPIO GPIO_NUM_38
#define REII_PWM_V_GPIO GPIO_NUM_39
#define REII_PWM_W_GPIO GPIO_NUM_40

/* Lateral bench signals on J7. The console uses USB, freeing UART0 RXD. */
#define REII_LATERAL_ENCODER_A_GPIO GPIO_NUM_4  /* IOC */
#define REII_LATERAL_ENCODER_B_GPIO GPIO_NUM_21 /* IOD */
#define REII_HOIST_ENCODER_A_GPIO GPIO_NUM_18   /* IOA, green */
#define REII_HOIST_ENCODER_B_GPIO GPIO_NUM_10   /* IOB, white */
#define REII_HX711_CLOCK_GPIO GPIO_NUM_43      /* TXD, console uses native USB */
#define REII_HX711_DATA_GPA 4                  /* J3 PA4, expected U4 pin 25 */
#define REII_LATERAL_M1_RPWM_GPIO GPIO_NUM_41   /* IO4 */
#define REII_LATERAL_M1_LPWM_GPIO GPIO_NUM_1    /* IO6 */
#define REII_LATERAL_M2_RPWM_GPIO GPIO_NUM_42   /* IO5 */
#define REII_LATERAL_M2_LPWM_GPIO GPIO_NUM_44   /* RXD */

/* The J3 PA7 CE lead has continuity to U4 GPA7 (pin 28). */
#define REII_RF_CE_GPA 7

/* Brake bench candidates. Confirm the printed pads against U4 before arming. */
#define REII_BRAKE_MAGNET_GPA 5 /* J3 PA5, U4 pin 26 */
#define REII_BRAKE_LATCH_GPA 2  /* J3 PA2, U4 pin 23 */
#define REII_BRAKE_UPPER_GPB 2  /* J4 PB2, U4 pin 3 */

/* J3 printed PA3, expected U4 pin 24. LAT MAP must confirm this after continuity. */
#ifndef REII_LATERAL_ENABLE_GPA
#define REII_LATERAL_ENABLE_GPA 3
#endif

#if REII_RF_CE_GPA < 0 || REII_RF_CE_GPA > 7
#error "Set REII_RF_CE_GPA in board_config.h from the measured U4 pin (21 = GPA0, 28 = GPA7)"
#endif

#if REII_LATERAL_ENABLE_GPA < -1 || REII_LATERAL_ENABLE_GPA > 7 \
    || REII_LATERAL_ENABLE_GPA == REII_RF_CE_GPA || REII_LATERAL_ENABLE_GPA == REII_HX711_DATA_GPA
#error "Lateral enable must be unmapped (-1) or its verified GPA bit, separate from radio CE"
#endif

#if REII_BRAKE_MAGNET_GPA < 0 || REII_BRAKE_MAGNET_GPA > 7 \
    || REII_BRAKE_LATCH_GPA < 0 || REII_BRAKE_LATCH_GPA > 7 \
    || REII_BRAKE_MAGNET_GPA == REII_BRAKE_LATCH_GPA \
    || REII_BRAKE_MAGNET_GPA == REII_HX711_DATA_GPA || REII_BRAKE_LATCH_GPA == REII_HX711_DATA_GPA
#error "The brake bench requires two distinct U4 Port A bits"
#endif

#if REII_HX711_DATA_GPA < 0 || REII_HX711_DATA_GPA > 6 || REII_HX711_DATA_GPA == REII_RF_CE_GPA
#error "HX711 DOUT requires a distinct input-capable U4 Port A bit"
#endif

#endif
