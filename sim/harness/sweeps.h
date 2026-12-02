/*
 * Native parameter sweeps for the feasibility scenarios.
 */
#pragma once

#include <stdbool.h>

typedef enum { TRACES_NONE, TRACES_FIRST, TRACES_ALL } traces_t;

typedef struct {
    const char *out_dir;   /* e.g. "../sim_out"                     */
    int         seeds;     /* 0 = per-sweep default                 */
    traces_t    traces;
    bool        verbose;   /* print every run's verdict line        */
} sweep_opts_t;

void sweep_estop(const sweep_opts_t *o);      /* a */
void sweep_blind(const sweep_opts_t *o);      /* b */
void sweep_straight(const sweep_opts_t *o);   /* c */
void sweep_linkloss(const sweep_opts_t *o);   /* d */
