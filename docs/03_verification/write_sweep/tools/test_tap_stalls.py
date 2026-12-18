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
#   Unit tests for the reader of tap_stalls.py, no ROS and no arm, on rows written in the test:
#   a request and its reply, an empty file, a last row cut by Ctrl+C, a row with bad hex and a
#   row whose time is not a number. A row that cannot be read is skipped and the rows around it
#   are kept.

import tap_stalls

REQUEST = 'fefe0220fa'
REPLY = 'fefe0e20' + '00' * 12 + 'fa'


def write_tap(tmp_path, text):
    """Write `text` as a tap file and return its path."""
    path = tmp_path / 'tap.csv'
    path.write_text(text, encoding='utf-8')
    return path


def test_load_reads_a_request_and_its_reply(tmp_path):
    path = write_tap(tmp_path, f'0.100000,DRV,5,{REQUEST}\n0.107000,ATOM,17,{REPLY}\n')

    rows = tap_stalls.load(path)

    assert rows == [(0.1, 'DRV', bytes.fromhex(REQUEST)), (0.107, 'ATOM', bytes.fromhex(REPLY))]
    numbers = tap_stalls.analyse(rows)
    assert (numbers.requests, numbers.replies, numbers.stalls) == (1, 1, [])


def test_load_of_an_empty_file_is_no_rows(tmp_path):
    assert tap_stalls.load(write_tap(tmp_path, '')) == []


def test_load_skips_a_last_row_cut_before_its_bytes(tmp_path):
    path = write_tap(tmp_path, f'0.100000,DRV,5,{REQUEST}\n0.107000,ATOM')

    assert tap_stalls.load(path) == [(0.1, 'DRV', bytes.fromhex(REQUEST))]


def test_load_skips_a_row_with_bad_hex_and_keeps_the_next(tmp_path):
    # 'fefe022' has an odd number of digits: the row was cut inside a byte.
    path = write_tap(tmp_path, f'0.100000,DRV,5,fefe022\n0.200000,DRV,5,{REQUEST}\n')

    assert tap_stalls.load(path) == [(0.2, 'DRV', bytes.fromhex(REQUEST))]


def test_load_skips_a_row_whose_time_is_not_a_number(tmp_path):
    path = write_tap(tmp_path, f'soon,DRV,5,{REQUEST}\n0.200000,DRV,5,{REQUEST}\n')

    assert tap_stalls.load(path) == [(0.2, 'DRV', bytes.fromhex(REQUEST))]
