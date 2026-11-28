#ifndef REII_LATERAL_BENCH_H
#define REII_LATERAL_BENCH_H

#include "reii_rf.h"

/* Called by the bench application task. */
typedef bool (*lateral_enable_output)(void *context, bool high);
void lateral_bench_init(void);
bool lateral_bench_configure_enable(lateral_enable_output output, void *context);
bool lateral_bench_command(const char *line);
void lateral_bench_poll(void);
bool lateral_bench_active(void);
bool lateral_bench_radio_active(void);
bool lateral_bench_radio_running(void);
void lateral_bench_abort_radio(void);
uint8_t lateral_bench_flags(void);
reii_lat_status lateral_bench_radio_command(const reii_rf_frame *request, uint8_t reply[3]);

#endif
