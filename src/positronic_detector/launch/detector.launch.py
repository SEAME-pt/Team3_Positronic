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

"""
Start the detector on the images of the wrist camera, which starts separately.

The node runs in the namespace wrist_camera, so it reads /wrist_camera/image_raw and publishes
/wrist_camera/detections.

Launch arguments:
  backend:=tensorrt    tensorrt | fake (no GPU: finds nothing, publishes empty arrays)
  engine:=<file>       the TensorRT engine file; tensorrt does not start without it
  reliable:=false      true asks for reliable images, not best effort
  timing_csv:=<file>   writes the times of each image to this file; not given: no file
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Return the detector launch: the arguments and the node."""
    arguments = [
        DeclareLaunchArgument('backend', default_value='tensorrt',
                              description='tensorrt or fake.'),
        DeclareLaunchArgument('engine', default_value='',
                              description='The TensorRT engine file.'),
        DeclareLaunchArgument('reliable', default_value='false',
                              description='true asks for reliable images.'),
        DeclareLaunchArgument('timing_csv', default_value='',
                              description='File for the times of each image; not given: none.'),
    ]

    detector = Node(
        package='positronic_detector',
        executable='detector_node',
        name='detector',
        namespace='wrist_camera',
        output='both',
        parameters=[{
            'backend': LaunchConfiguration('backend'),
            'reliable': LaunchConfiguration('reliable'),
            # As text: launch refuses a name like 2026-12-30, which it reads as a date.
            'engine': ParameterValue(LaunchConfiguration('engine'), value_type=str),
            'timing_csv': ParameterValue(LaunchConfiguration('timing_csv'), value_type=str),
        }])
    return LaunchDescription(arguments + [detector])
