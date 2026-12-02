/*
 * One scenario run on the native firmware emulation, with optional
 * per-run CSV trace. The scenario logic itself (world, commands, monitor,
 * verdict) is the shared components/car_sim/sim_scenario.c.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "sim_scenario.h"

typedef struct {
    const char *trace_path;   /* CSV time series for this run, or NULL      */
    int         trace_every_ms;
    int64_t     cmd_delay_us; /* command link latency (sender -> control)   */
} run_opts_t;

/* Run one scenario to completion. Fills *r and, if line != NULL, the same
 * one-line verdict the QEMU build prints. */
void run_scenario(const scn_params_t *p, const run_opts_t *o,
                  scn_result_t *r, char *line, size_t n);
