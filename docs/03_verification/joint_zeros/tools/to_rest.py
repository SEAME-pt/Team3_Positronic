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
#   For #201: after the look at zero, send the arm to the rest pose of 26 Nov 2026 used for #201
#   (the "rest" group_state of positronic.srdf before #261) at send_angles speed 30, read the
#   angles and close the serial port. Leave the servos powered.
"""Send the arm to the #201 rest pose at speed 30, read it, close the serial port.

The pose is the rest pose of 26 Nov 2026, from before #261, not the rest pose thermal_park.py
uses now.

Run on the Jetson, nothing else on /dev/ttyTHS1:
  ssh nano 'docker run --rm -i --device /dev/ttyTHS1 positronic-runtime:nano python3 -' \
    < docs/03_verification/joint_zeros/tools/to_rest.py
"""
import time

from pymycobot import MyCobot280

REST_DEG = [147.83, 0.87, -126.65, -16.08, -14.58, 107.88]
mc = MyCobot280('/dev/ttyTHS1', 1000000)
time.sleep(0.5)
print('start:', mc.get_angles())
mc.send_angles(REST_DEG, 30)
deadline = time.time() + 30.0
time.sleep(1.0)
while time.time() < deadline:
    time.sleep(0.5)
    if mc.is_moving() == 0:
        break
time.sleep(2.0)
print('rest :', mc.get_angles())
mc._serial_port.close()
print('serial closed, servos left on: remember to release them (hold the arm first)')
