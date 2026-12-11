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
#   For #201: on the Jetson, with no driver on the serial port, power the arm on, send every joint
#   to 0 at send_angles speed 30, wait until it stops, then read get_angles() 5 times so we can
#   compare the reading with what the arm looks like.
"""Send every joint to 0 at speed 30, then read the angles 5 times (#201).

Run on the Jetson, nothing else on /dev/ttyTHS1:
  ssh nano 'docker run --rm -i --device /dev/ttyTHS1 positronic-runtime:nano python3 -' \
    < docs/03_verification/joint_zeros/tools/zero_and_read.py
The arm stays powered at zero, for the look. Send it back with to_rest.py.
"""
import time

from pymycobot import MyCobot280

mc = MyCobot280('/dev/ttyTHS1', 1000000)
time.sleep(0.5)
print('before :', mc.get_angles())
mc.power_on()
time.sleep(1.0)
mc.send_angles([0, 0, 0, 0, 0, 0], 30)
# Wait for the move to finish (at most 20 s), then let it settle.
deadline = time.time() + 20.0
while time.time() < deadline:
    time.sleep(0.5)
    if mc.is_moving() == 0:
        break
time.sleep(2.0)
for i in range(5):
    print(f'read {i + 1}:', mc.get_angles())
    time.sleep(0.5)
