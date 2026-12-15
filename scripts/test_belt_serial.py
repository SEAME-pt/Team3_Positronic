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
#   #290: check the worked examples of the belt serial protocol page
#   (docs/02_architecture/contracts/belt_serial.md, section 7) straight from the page: each
#   frame starts with FE FE, ends with FA, has the LEN its TYPE needs and a matching
#   CRC-16/CCITT-FALSE. Also the CRC's check value, and that a frame with one byte changed fails.

"""The worked examples of the belt serial protocol of issue #290 are valid frames."""

import binascii
import pathlib
import re

PAGE = (pathlib.Path(__file__).resolve().parent.parent
        / 'docs' / '02_architecture' / 'contracts' / 'belt_serial.md')

# TYPE -> LEN, from section 3 of the page.
LENGTHS = {0x01: 0x06, 0x81: 0x0E, 0x82: 0x0C}


def crc16(data):
    """CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection."""
    return binascii.crc_hqx(data, 0xFFFF)


def is_valid(frame):
    if len(frame) < 7 or frame[:2] != b'\xfe\xfe' or frame[-1] != 0xFA:
        return False
    length, kind = frame[2], frame[3]
    if LENGTHS.get(kind) != length or len(frame) != length + 3:
        return False
    return crc16(frame[2:-3]) == int.from_bytes(frame[-3:-1], 'big')


def examples():
    section = PAGE.read_text(encoding='utf-8').split('## 7. Worked examples')[1].split('## 8.')[0]
    return [bytes.fromhex(hex_text) for hex_text in re.findall(r'`(FE FE [0-9A-F ]+)`', section)]


def test_crc_check_value():
    assert crc16(b'123456789') == 0x29B1


def test_page_has_one_example_per_message():
    assert len(examples()) == 4
    assert {frame[3] for frame in examples()} == set(LENGTHS)


def test_every_example_is_a_valid_frame():
    for frame in examples():
        assert is_valid(frame), frame.hex(' ')


def test_one_changed_byte_is_not_valid():
    for frame in examples():
        for i in range(2, len(frame) - 1):
            damaged = bytearray(frame)
            damaged[i] ^= 0x01
            assert not is_valid(bytes(damaged)), (frame.hex(' '), i)


def test_encoder_example_decodes():
    encoder = next(frame for frame in examples() if frame[3] == 0x81)
    data = encoder[4:-3]
    assert int.from_bytes(data[0:4], 'big') == 1000
    assert int.from_bytes(data[4:8], 'big') == 123456
    assert (data[8], data[9]) == (1, 0)
