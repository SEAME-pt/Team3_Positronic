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

import glob
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest


@pytest.fixture(scope='module')
def srdf():
    found = glob.glob(
        os.path.join(get_package_share_directory('positronic_moveit_config'), '**',
                     'positronic.srdf'),
        recursive=True)
    assert len(found) == 1, found
    return ET.parse(found[0]).getroot()


def test_arm_tip_is_tcp(srdf):
    chain = srdf.find("group[@name='arm']/chain")
    assert chain is not None, 'no arm chain'
    assert chain.get('tip_link') == 'tcp'


def test_end_effector_parent_is_tcp(srdf):
    ee = srdf.find("end_effector[@name='gripper_ee']")
    assert ee is not None, 'no gripper_ee'
    assert ee.get('parent_link') == 'tcp'
