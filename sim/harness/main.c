/*
 * carsim - native simulation harness for the robot car.
 *
 *   carsim run <spec...> [--trace FILE]     one scenario, same verdict line as QEMU
 *   carsim sweep <a|b|c|d|all> [options]    parameter sweeps -> CSV
 *
 * Specs are the same strings the QEMU build accepts, e.g.
 *   carsim run estop v=0.6 brake=1.5
 *   carsim run blind case=wall off=50 sweep=1
 *
 * Sweep options:
 *   --out DIR        output directory (default sim_out)
 *   --seeds N        seeds per configuration (default: per sweep)
 *   --traces MODE    first (default) | all | none
 *   -v               print every run
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "runner.h"
#include "sweeps.h"

static int cmd_run(int argc, char **argv)
{
    char spec[256] = "";
    const char *trace = NULL;
    for (int i = 0; i < argc; i++) {
        if (strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            trace = argv[++i];
            continue;
        }
        strncat(spec, argv[i], sizeof spec - strlen(spec) - 2);
        strcat(spec, " ");
    }
    scn_params_t p;
    if (!scn_parse(spec, &p)) {
        fprintf(stderr, "bad scenario spec: '%s'\n", spec);
        return 2;
    }
    run_opts_t o = { .trace_path = trace, .trace_every_ms = 10 };
    scn_result_t r;
    char line[320];
    run_scenario(&p, &o, &r, line, sizeof line);
    printf("RESULT: %s\n", line);
    return r.pass ? 0 : 1;
}

static int cmd_sweep(int argc, char **argv)
{
    sweep_opts_t o = { .out_dir = "sim_out", .traces = TRACES_FIRST };
    const char *which = "all";
    for (int i = 0; i < argc; i++) {
        if (strcmp(argv[i], "--out") == 0 && i + 1 < argc)        o.out_dir = argv[++i];
        else if (strcmp(argv[i], "--seeds") == 0 && i + 1 < argc) o.seeds = atoi(argv[++i]);
        else if (strcmp(argv[i], "--traces") == 0 && i + 1 < argc) {
            const char *m = argv[++i];
            o.traces = strcmp(m, "all") == 0 ? TRACES_ALL
                     : strcmp(m, "none") == 0 ? TRACES_NONE : TRACES_FIRST;
        }
        else if (strcmp(argv[i], "-v") == 0) o.verbose = true;
        else which = argv[i];
    }
    const bool all = strcmp(which, "all") == 0;
    if (all || strcmp(which, "a") == 0) sweep_estop(&o);
    if (all || strcmp(which, "b") == 0) sweep_blind(&o);
    if (all || strcmp(which, "c") == 0) sweep_straight(&o);
    if (all || strcmp(which, "d") == 0) sweep_linkloss(&o);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "run") == 0)
        return cmd_run(argc - 2, argv + 2);
    if (argc >= 2 && strcmp(argv[1], "sweep") == 0)
        return cmd_sweep(argc - 2, argv + 2);
    if (argc >= 2 && strcmp(argv[1], "square") == 0) {
        char *a[] = { "square" };
        return cmd_run(1, a);
    }
    fprintf(stderr,
            "usage: %s run <spec...> [--trace FILE]\n"
            "       %s sweep <a|b|c|d|all> [--out DIR] [--seeds N] [--traces first|all|none] [-v]\n",
            argv[0], argv[0]);
    return 2;
}
