#!/usr/bin/env python3
"""Offline checks for the scale-tracking firmware and PC logger. No hardware needed.

    pip install ziglang wasmtime pyserial
    python run_tests.py

1. Strict compile of scale_tracking_fw.cpp against the stub headers in stubs/
   (32-bit target like the ESP32; -Wall -Wextra -Wformat=2 -Wshadow -Wconversion;
   the log functions carry printf format attributes, so every log line's
   format string is checked against its arguments).
2. Closed-loop simulation (sim_fw.cpp + stubs_sim/): the real firmware code
   drives a virtual stage with two end switches and a fake clock through boot,
   SETTIME, HOME, a scheduled HOLD run, a RUNIN run, the campaign end, HELLO
   replay, a rehome after a lost position, ABORT inside a block, a driver
   reset while off, and one full default night (34 blocks). It is compiled to
   WebAssembly and run inside Python (wasmtime), so no native test executable
   is needed.
3. Protocol test of pc/scale_logger.py against a simulated ESP32.

The stubs only mirror the API calls the sketch makes (Arduino-ESP32 core 3.x,
TMCStepper, Preferences, IDF 5 RMT TX). The bench compile in the Arduino IDE is
still the real check of the APIs; this catches logic, syntax and format errors.
"""

import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "firmware", "scale_tracking", "scale_tracking_fw.cpp")
WARN = ["-Wall", "-Wextra", "-Wformat=2", "-Wno-unused-parameter", "-Wno-gnu-anonymous-struct",
        "-Wno-nested-anon-types", "-Wshadow", "-Wconversion", "-Wno-sign-conversion"]


def zig(args):
    return subprocess.run([sys.executable, "-m", "ziglang", "c++"] + args,
                          capture_output=True, text=True)


def main() -> int:
    tmp = tempfile.mkdtemp(prefix="scale_tracking_test_")
    ok = True

    print("1. strict compile against stubs/")
    r = zig(["-target", "x86-linux-musl", "-std=gnu++17", "-O2", "-c", "-o",
             os.path.join(tmp, "fw.o"), "-I", os.path.join(HERE, "stubs")] + WARN + [FW])
    out = (r.stdout + r.stderr).strip()
    print("   " + ("clean" if r.returncode == 0 and not out else out))
    ok &= r.returncode == 0 and not out

    print("2. closed-loop simulation")
    wasm = os.path.join(tmp, "sim_fw.wasm")
    r = zig(["-target", "wasm32-wasi", "-std=gnu++17", "-O2", "-fno-exceptions",
             "-Wno-gnu-anonymous-struct", "-Wno-nested-anon-types",
             "-I", os.path.join(HERE, "stubs_sim"), os.path.join(HERE, "sim_fw.cpp"), "-o", wasm])
    if r.returncode != 0:
        print(r.stdout + r.stderr)
        return 1
    from wasmtime import Engine, ExitTrap, Linker, Module, Store, WasiConfig
    engine = Engine()
    store = Store(engine)
    wasi = WasiConfig()
    wasi.inherit_stdout()
    wasi.inherit_stderr()
    store.set_wasi(wasi)
    linker = Linker(engine)
    linker.define_wasi()
    inst = linker.instantiate(store, Module.from_file(engine, wasm))
    sys.stdout.flush()
    code = 0
    try:
        inst.exports(store)["_start"](store)
    except ExitTrap as exc:
        code = exc.code
    ok &= code == 0

    print("3. PC logger protocol test")
    r = subprocess.run([sys.executable, os.path.join(HERE, "test_logger.py")],
                       capture_output=True, text=True)
    print("\n".join("   " + line for line in (r.stdout + r.stderr).strip().splitlines()[:9]))
    ok &= r.returncode == 0

    print("\nALL PASSED" if ok else "\nFAILURES ABOVE")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
