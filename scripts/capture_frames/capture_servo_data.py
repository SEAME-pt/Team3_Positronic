#!/usr/bin/env python3
# Copyright 2026 Positronic
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Step 0 of #160: before the driver can read and write the servo gains, record the real
#   get_servo_data (0x53) and set_servo_data (0x52) frames, so positronic_protocol has a capture
#   to test its encoder and decoder against. Same shape as capture_gripper.py, reusing
#   capture_frames. Read the gain registers (21 P, 22 D, 23 I, 24 start force, 26/27 dead zones)
#   and the firmware version (3) on all six joints, read one address outside the table to see
#   what a bad read returns, and write J5 P once with the value it already holds, in a raw window
#   so a late ack shows up, then read it back. No motion command, nothing that changes a gain.
"""Record the raw serial bytes of get_servo_data and set_servo_data, one section per step (#160)."""

import argparse
import hashlib
import os
import platform
import time

import capture_frames as cf
import pymycobot
from pymycobot import MyCobot280

JOINTS = range(1, 7)
# Firmware version first (it tells the servo models apart), then the gain registers the driver
# will check and write (docs/03_verification/servo_gains/tools/servo_params.py).
REGISTERS = (3, 21, 22, 23, 24, 26, 27)
# Not in the servo's memory table: shows what the Atom answers to a read that has no register.
BAD_REGISTER = 99
BAD_REGISTER_JOINT = 1
# The one write: J5 P, with the value it already holds, so the gains do not change.
WRITE_JOINT = 5
WRITE_REGISTER = 21
# Long enough for an ack that comes late; pymycobot sends set_servo_data without waiting.
WRITE_WINDOW_S = 1.0


def read_register(log, mc, joint, register, label=""):
    """One get_servo_data, as one section. Returns pymycobot's result."""
    name = f"get_servo_data_j{joint}_r{register}{label}"
    result, _ = cf.step(log, name, lambda: mc.get_servo_data(joint, register))
    return result


def run(log, mc):
    for joint in JOINTS:
        for register in REGISTERS:
            read_register(log, mc, joint, register)

    read_register(log, mc, BAD_REGISTER_JOINT, BAD_REGISTER, "_not_in_table")

    value = read_register(log, mc, WRITE_JOINT, WRITE_REGISTER, "_before_write")
    if not isinstance(value, int) or not 0 <= value <= 254:
        print(f"J{WRITE_JOINT} register {WRITE_REGISTER} read {value!r}: no write is sent.")
        return
    cf.confirm(
        f"set_servo_data: J{WRITE_JOINT} register {WRITE_REGISTER} (P) gets {value}, the value "
        "it already holds, so nothing should change. Arm at rest and a hand on the power switch?"
    )
    cf.window(
        log,
        f"set_servo_data_j{WRITE_JOINT}_r{WRITE_REGISTER}_same_{value}",
        mc,
        WRITE_WINDOW_S,
        actions=[(0.0, lambda: mc.set_servo_data(WRITE_JOINT, WRITE_REGISTER, value))],
    )
    read_register(log, mc, WRITE_JOINT, WRITE_REGISTER, "_after_write")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--operator", required=True, help="who is running the capture")
    parser.add_argument("--arm", required=True, help="label of the arm being recorded")
    parser.add_argument("--out-dir", default=".", help="where to write the capture file")
    parser.add_argument("--port", default=cf.PORT)
    args = parser.parse_args()

    out_dir = os.path.abspath(args.out_dir)
    if f"{os.sep}positronic{os.sep}" in out_dir + os.sep:
        print(f"WARNING: {out_dir} is inside the folder nano-sync mirrors with --delete.")
        cf.confirm("The capture would be lost on the next make nano-*. Continue anyway?")
    out = os.path.join(out_dir, f"frames_servo_data_{time.strftime('%Y%m%d_%H%M%S')}.txt")

    print("Before starting:")
    print("  - the driver is stopped and nobody else has the port (fuser /dev/ttyTHS1)")
    print("  - the arm is powered on and stands still; no motion command is sent")
    print("  - one person keeps a hand on the power switch the whole time")
    cf.confirm("Ready?")

    mc = MyCobot280(args.port, cf.BAUD)
    time.sleep(0.5)

    with open(out, "w") as log:
        date = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        with open(os.path.abspath(__file__), "rb") as script:
            script_sha = hashlib.sha256(script.read()).hexdigest()
        header = [
            f"# pymycobot {pymycobot.__version__}",
            f"# date: {date}  operator: {args.operator}  arm: {args.arm}",
            f"# port: {args.port}  baud: {cf.BAUD}  python: {platform.python_version()}",
            f"# script: scripts/capture_frames/capture_servo_data.py  sha256: {script_sha}",
            f"# registers: {' '.join(str(r) for r in REGISTERS)}  "
            f"bad register: {BAD_REGISTER}  write: J{WRITE_JOINT} r{WRITE_REGISTER}",
            "# TXT/RXT: bursts of bytes, ms after the first TX of the section",
            "# (or after the section start when nothing was sent)",
        ]
        log.write("\n".join(header) + "\n\n")
        try:
            run(log, mc)
        except BaseException:
            cf.emergency_stop(mc)
            raise

    print(f"\nSaved to {out}")
    print("Copy the file to src/positronic_protocol/test/data/.")


if __name__ == "__main__":
    main()
