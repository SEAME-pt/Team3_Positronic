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
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# AI-generated (Claude, Anthropic).
# Prompt:
#   Write a pytest for the detector_node executable and detector.launch.py of issue #271, with
#   no GPU. It must pass in a build with TensorRT and in one without, and ldd says which one it
#   is. Run the installed executable: a backend that is not tensorrt or fake, the default
#   backend with no engine and with a file that is not an engine (without TensorRT both say
#   that the build has none), a threshold out of its range, a parameter of another type (10
#   where 10.0 is wanted) and a parameter with no value each end it with exit code 1 and the
#   reason in the output, never with a signal. The launch file asks for tensorrt, no engine,
#   best effort images and no timing file by default. Start it with backend:=fake,
#   reliable:=true, and an engine and a timing file with a date as their names: the node has
#   the name of the engine, an image published on /wrist_camera/image_raw comes out on
#   /wrist_camera/detections as an empty array with the stamp of the image, the subscription of
#   the node is reliable, and after a SIGINT the node ends cleanly and the timing file has the
#   header and the image.

"""Check the detector executable and its launch file, with the fake network."""

import os
import re
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

EXECUTABLE = os.path.join(
    get_package_prefix('positronic_detector'), 'lib', 'positronic_detector', 'detector_node')
# A process starts and a message crosses in well under a second. The rest is for a loaded CI
# runner: a test that passes leaves as soon as the answer is there.
WAIT_S = 30.0


def run(*command):
    """Run a command until it ends: (exit code, output)."""
    done = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, timeout=WAIT_S, check=False)
    return done.returncode, done.stdout


# The reason for every engine in a build without TensorRT, None in a build with it.
NO_TENSORRT = (
    None if 'libnvinfer' in run('ldd', EXECUTABLE)[1] else 'this build has no TensorRT')


@pytest.mark.parametrize('parameters, reason', [
    (['backend:=onnx'], 'backend must be tensorrt or fake, not onnx'),
    ([], NO_TENSORRT or "engine '': the file cannot be read"),
    ([f'engine:={__file__}'], NO_TENSORRT or f"engine '{__file__}': TensorRT cannot load it"),
    (['backend:=fake', 'score_threshold:=1.5'], 'score_threshold (1.5'),
    (['backend:=fake', 'stats_period_s:=10'], "'stats_period_s' has invalid type"),
    (['backend'], "rule: '-p backend'"),
])
def test_node_that_cannot_start_ends_with_1_and_the_reason(parameters, reason):
    """Check the exit code and the text, for each way the node refuses to start."""
    arguments = [word for parameter in parameters for word in ('-p', parameter)]
    code, output = run(EXECUTABLE, '--ros-args', *arguments)
    assert code == 1, output
    assert reason in output


def test_launch_defaults():
    """Check the defaults: with the fake, the node would report no object for every image."""
    _, output = run('ros2', 'launch', 'positronic_detector', 'detector.launch.py', '--show-args')
    defaults = dict(re.findall(r"'(\w+)':.*?\(default: '(.*?)'\)", output, re.DOTALL))
    assert defaults == {
        'backend': 'tensorrt', 'engine': '', 'reliable': 'false', 'timing_csv': ''}, output


def image(stamp_sec):
    """Return a small grey bgr8 image with this stamp."""
    message = Image()
    message.header.stamp.sec = stamp_sec
    message.width = 64
    message.height = 48
    message.encoding = 'bgr8'
    message.step = 3 * message.width
    message.data = bytes([100]) * (message.step * message.height)
    return message


def test_launch_gives_an_empty_array_for_an_image(tmp_path):
    """Check the launch file end to end: topics, parameters, a clean stop."""
    # A name that launch reads as a date, in the folder the node runs in.
    timing = tmp_path / '2026-12-30'
    rclpy.init()
    # Not interactive: the launch then sends the SIGINT it gets to the node.
    launch = subprocess.Popen(
        ['ros2', 'launch', '--noninteractive', 'positronic_detector', 'detector.launch.py',
         'backend:=fake', 'engine:=2027-01-02', 'reliable:=true',
         f'timing_csv:={timing.name}'],
        cwd=tmp_path, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        node = rclpy.create_node('detector_main_test')
        received = []
        subscriptions = []
        node.create_subscription(
            Detection2DArray, '/wrist_camera/detections', received.append, 10)
        publisher = node.create_publisher(Image, '/wrist_camera/image_raw', 5)
        end = time.monotonic() + WAIT_S
        # The two processes find each other in steps, in any order: an image or an answer sent
        # before the last step is lost, and the list of subscriptions can fill after the answer.
        while not (received and subscriptions) and time.monotonic() < end:
            publisher.publish(image(42))
            rclpy.spin_once(node, timeout_sec=0.1)
            subscriptions = node.get_subscriptions_info_by_topic('/wrist_camera/image_raw')
        client = AsyncParameterClient(node, '/wrist_camera/detector')
        client.wait_for_services(end - time.monotonic())
        engine = client.get_parameters(['engine'])
        rclpy.spin_until_future_complete(
            node, engine, timeout_sec=max(0.0, end - time.monotonic()))
    finally:
        rclpy.shutdown()
        # Only to the launch: a second SIGINT kills a node that is already on its way out.
        launch.send_signal(signal.SIGINT)
        output, _ = launch.communicate(timeout=WAIT_S)

    assert received, output
    assert received[0].header.stamp.sec == 42
    assert list(received[0].detections) == []
    assert [info.qos_profile.reliability for info in subscriptions] == [
        QoSReliabilityPolicy.RELIABLE]
    assert engine.done(), output
    assert [value.string_value for value in engine.result().values] == ['2027-01-02']
    assert '[detector_node-1]: process has finished cleanly' in output
    header, *rows = timing.read_text(encoding='utf-8').splitlines()
    assert header.startswith('stamp_s,')
    assert rows
    assert all(row.startswith('42.000000000,') and row.endswith(',0') for row in rows), rows
