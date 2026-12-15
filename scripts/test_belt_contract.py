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
#   #290: a pytest that loads the arm-belt contract YAML (docs/02_architecture/contracts/
#   arm_belt.yaml) and checks it has the sections of the M3 format and a version. Its content
#   is checked against the belt node in a later issue.

"""The arm-belt contract of issue #290 loads and has the M3 sections (no ROS 2 needed)."""

import pathlib
import re

import yaml

CONTRACT = (pathlib.Path(__file__).resolve().parent.parent
            / 'docs' / '02_architecture' / 'contracts' / 'arm_belt.yaml')


def load():
    with CONTRACT.open(encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_contract_loads():
    assert isinstance(load(), dict)


def test_contract_has_the_m3_sections():
    contract = load()
    for key in ('version', 'units', 'frames', 'nodes', 'topics', 'services', 'timeouts_s',
                'failures'):
        assert key in contract, key


def test_timeouts_are_positive_seconds():
    for name, value in load()['timeouts_s'].items():
        assert isinstance(value, (int, float)) and 0 < value <= 1.0, name


def test_version_is_semver():
    assert re.fullmatch(r'\d+\.\d+\.\d+', str(load()['version']))


def test_units_are_si():
    assert load()['units'] == {'length': 'm', 'time': 's', 'speed': 'm/s'}


def test_every_topic_has_type_qos_and_rate():
    for topic in load()['topics']:
        assert {'name', 'type', 'qos'} <= topic.keys(), topic.get('name')
        assert 'rate' in topic or 'rate_hz' in topic, topic['name']
