idf_component_register(
    SRCS "app_main.c" "lateral_bench.c" "pwm_bench.c" "sensor_bench.c" "../../common/reii_rf.c"
    INCLUDE_DIRS "../../common"
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_ledc esp_driver_pcnt esp_driver_rmt esp_driver_spi esp_driver_usb_serial_jtag esp_timer esp_rom esp_hal_gpio esp_hw_support
)
