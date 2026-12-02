# Native build of the car simulation: the same plain-C control/safety/
# navigation logic (components/car_core) and physics (components/car_sim)
# that run under QEMU, compiled with the host gcc for fast sweeps.
#
#   make            build build/carsim
#   make square     run the phase-1 demo natively
#   make sweeps     scenarios a-d -> ../sim_out/*.csv (a few seconds)
#   make plots      sweeps + sim/plot.py -> ../docs/img/*.png
#   make clean

CC      ?= gcc
CFLAGS  ?= -O2 -g
CFLAGS  += -std=c11 -Wall -Wextra -Wdouble-promotion -Wno-unused-parameter \
           -D_DEFAULT_SOURCE -MMD -MP
LDLIBS  += -lm

ROOT    := ..
CORE    := $(ROOT)/components/car_core
PHYS    := $(ROOT)/components/car_sim

INC     := -I$(CORE)/include -I$(PHYS)/include -Iharness
SRC     := $(wildcard $(CORE)/*.c) $(wildcard $(PHYS)/*.c) $(wildcard harness/*.c)
OBJ     := $(patsubst $(ROOT)/%.c,build/obj/%.o,$(patsubst harness/%.c,build/obj/harness/%.o,$(SRC)))

BIN     := build/carsim

all: $(BIN)

$(BIN): $(OBJ)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

build/obj/%.o: $(ROOT)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(INC) -c -o $@ $<

build/obj/harness/%.o: harness/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) $(INC) -c -o $@ $<

OUT     := ../sim_out

square: $(BIN)
	./$(BIN) run square

sweeps: $(BIN)
	@mkdir -p $(OUT)
	./$(BIN) run square --trace $(OUT)/square.csv
	./$(BIN) sweep all --out $(OUT)

plots: sweeps
	python3 plot.py

clean:
	rm -rf build

.PHONY: all clean square sweeps plots

-include $(OBJ:.o=.d)
