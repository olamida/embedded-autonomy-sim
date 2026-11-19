"""Cross-compile the controller for 8-bit AVR (ATmega328P) and Cortex-M0 and
report code size + the number of runtime-library helper calls.

No hardware is involved: this is compilation only. Sizes are of the step
function alone (no startup code, no libgcc bodies). Helper calls are the key
number: each ``__mulsf3`` / ``__addsf3`` etc. is a software-float routine that
costs far more than one instruction on an MCU without an FPU.

Requires clang with the AVR and ARM targets plus llvm-size / llvm-objdump.
"""
import csv
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.join(os.path.dirname(__file__), "..")
SRC = os.path.join(ROOT, "c", "controller.c")
OUT = os.path.join(ROOT, "results", "footprint.csv")

TARGETS = {
    "ATmega328P (8-bit AVR)": ["--target=avr", "-mmcu=atmega328p"],
    "Cortex-M0 (32-bit, no FPU)": ["--target=thumbv6m-none-eabi", "-mcpu=cortex-m0"],
}
VARIANTS = {
    "float": ["-DONLY_FLOAT_STEP"],       # float step only
    "fixed": ["-DONLY_FIXED", "-DCTRL_NO_INIT"],   # fixed step only (no host-side init)
}


def build(target_flags, variant_flags, obj):
    # keep only the function we care about
    flags = ["clang", *target_flags, "-Os", "-ffreestanding", "-fno-builtin",
             "-Wall", "-c", SRC, "-o", obj]
    if variant_flags == ["-DONLY_FLOAT_STEP"]:
        flags += ["-DONLY_FLOAT", "-DCTRL_NO_INIT"]
    else:
        flags += variant_flags
    subprocess.run(flags, check=True, capture_output=True)


def text_bytes(obj):
    out = subprocess.run(["llvm-size", obj], capture_output=True, text=True, check=True).stdout
    nums = out.strip().splitlines()[-1].split()
    return int(nums[0])


def helper_calls(obj):
    """Call sites to runtime-library helpers (symbols starting with '__'), from relocations."""
    rel = subprocess.run(["llvm-objdump", "-r", obj], capture_output=True, text=True,
                         check=True).stdout
    syms = re.findall(r"R_\w+\s+(__\w+)", rel)
    return len(syms), sorted(set(syms))


def main():
    rows = []
    with tempfile.TemporaryDirectory() as tmp:
        for tname, tflags in TARGETS.items():
            for vname, vflags in VARIANTS.items():
                obj = os.path.join(tmp, f"{vname}.o")
                try:
                    build(tflags, vflags, obj)
                except (FileNotFoundError, subprocess.CalledProcessError) as exc:
                    print("skip", tname, vname, ":", getattr(exc, "stderr", exc))
                    continue
                n, names = helper_calls(obj)
                rows.append(dict(target=tname, variant=vname, text_bytes=text_bytes(obj),
                                 helper_call_sites=n, helpers=" ".join(names)))
    if not rows:
        sys.exit("no target could be built (need clang with AVR/ARM backends)")
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
