#ifndef REII_SENSOR_BENCH_H
#define REII_SENSOR_BENCH_H

#include "reii_rf.h"

typedef bool (*sensor_hx711_data)(void *context, bool *high);

void sensor_bench_init(void);
bool sensor_bench_enable_load(sensor_hx711_data read, void *context);
reii_load_status sensor_bench_read_load(bool outputs_active, int32_t *value);
bool sensor_bench_lateral_count(int *count);
bool sensor_bench_command(const char *line, bool outputs_active);
uint8_t sensor_bench_radio_encoder(const reii_rf_frame *request, uint8_t result[3]);

#endif
