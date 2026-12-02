#!/usr/bin/env bash
# Run one representative case of every scenario on the full firmware under
# QEMU and summarise the verdicts. Behaviour check only: QEMU's timing is
# not real time, so the numbers come from the native sweeps (make -C sim sweeps).
#
#   idf.py -B build-sim -DCAR_SIM=1 build
#   sim/qemu_scenarios.sh            # -> sim_out/qemu_summary.txt
#
# Lines marked "expect FAIL" demonstrate a failure mode on purpose.
set -u
cd "$(dirname "$0")/.."
mkdir -p sim_out
out=sim_out/qemu_summary.txt
: > "$out"

run() {   # run <expected PASS|FAIL> <spec...>
    local expect=$1; shift
    local spec="$*"
    local log="sim_out/qemu_$(echo "$spec" | tr ' =' '__').log"
    local line
    line=$(python3 sim/run_qemu.py --quiet --timeout 150 --scenario "$spec" --log "$log" \
           | grep "QEMU RESULT" || echo "QEMU RESULT: $spec | NO VERDICT")
    local got=FAIL; [[ $line == *"| PASS"* ]] && got=PASS
    local mark="ok "; [[ $got == "$expect" ]] || mark="!! "
    echo "$mark(expect $expect) ${line#QEMU RESULT: }" | tee -a "$out"
}

run PASS square
run PASS estop v=0.6 brake=2
run FAIL estop v=0.7 brake=1 belief=2
run FAIL blind case=wall off=60 sweep=0
run PASS blind case=wall off=60 sweep=1
run FAIL blind case=near off=0.06 ahead=0.2 sweep=0
run PASS blind case=near off=0.06 ahead=0.2 sweep=1
run FAIL straight gyro=0 mm=0.1
run FAIL straight gyro=1 mm=0.1
run PASS straight gyro=2 mm=0.1
run PASS linkloss v=0.6
echo "summary in $out"
