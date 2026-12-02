#!/usr/bin/env python3
"""Run the CAR_SIM firmware under QEMU unattended and report its verdict.

Starts `idf.py -B <build> qemu` (the firmware must already be built with
`idf.py -B build-sim -DCAR_SIM=1 build`), echoes the serial output, writes it
to a log file, and stops as soon as the firmware prints its
"QEMU RESULT: PASS|FAIL" line or the timeout expires.

    python3 sim/run_qemu.py                              # square demo
    python3 sim/run_qemu.py --scenario "estop v=0.6 brake=1.5"
    python3 sim/run_qemu.py --scenario "blind case=wall off=60 sweep=1" --quiet
    python3 sim/run_qemu.py --build build-simst    # bench self-test vs the sim car

The scenario spec is the same string `carsim run` takes natively; it is
sent to the firmware's console as "scenario <spec>" when the firmware
prints its "SIM? scenario" boot prompt.

Exit status: 0 on PASS, 1 on FAIL, 2 on timeout / no verdict.
Run inside the ESP-IDF environment (nix develop, or export.sh).
"""
import argparse
import os
import signal
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--build", default="build-sim", help="IDF build directory")
    ap.add_argument("--timeout", type=float, default=120.0, help="seconds")
    ap.add_argument("--log", default=os.path.join("sim_out", "qemu.log"))
    ap.add_argument("--quiet", action="store_true", help="only print SIM/RESULT lines")
    ap.add_argument("--scenario", default=None, help='e.g. "linkloss v=0.7"')
    args = ap.parse_args()

    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    proc = subprocess.Popen(
        ["idf.py", "-B", args.build, "qemu"],
        cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        stdin=subprocess.PIPE, text=True, bufsize=1, start_new_session=True,
    )
    verdict = None
    selftest_fails = None
    deadline = time.monotonic() + args.timeout
    with open(args.log, "w") as log:
        for line in proc.stdout:
            log.write(line)
            if not args.quiet or line.startswith(("SIM[", "QEMU RESULT")) or "sim scenario" in line:
                sys.stdout.write(line)
            if line.startswith("SIM? scenario") and args.scenario:
                # answer the firmware's boot prompt (input sent earlier, while
                # the bootloader runs, stalls the emulated UART)
                proc.stdin.write(f"scenario {args.scenario}\n")
                proc.stdin.flush()
            if line.startswith("QEMU RESULT:"):
                verdict = "| PASS" in line
                break
            if line.startswith("== ") and " FAIL, " in line:
                selftest_fails = line.split(" FAIL,")[0].split()[-1]
            if line.startswith("SELFTEST DONE"):        # -DCAR_SELFTEST=1 build
                verdict = selftest_fails == "0"
                break
            if time.monotonic() > deadline:
                print(f"run_qemu: timeout after {args.timeout:.0f} s")
                break
    os.killpg(proc.pid, signal.SIGTERM)
    proc.wait()
    if verdict is None:
        return 2
    return 0 if verdict else 1


if __name__ == "__main__":
    sys.exit(main())
