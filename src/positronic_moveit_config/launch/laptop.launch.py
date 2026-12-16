# Copyright 2026 Team Positronic
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

# AI-generated (Claude, Anthropic).
# Prompt:
#   #304: one laptop launch for a run on the real arm. It includes move_group.launch.py
#   (move_group, the planning scene loader, RViz) and positronic_bringup's mission.launch.py, then
#   configures and activates mission_node by itself, the way supervised.launch.py configures the
#   supervisor with an EmitEvent(ChangeState). The safety supervisor's activate stays manual (#45).
#   Activate only after mission_node's own configure, never after a person's deactivate.

"""
Start the laptop side of a run on the real arm (#304): move_group, the mission node and RViz.

The Jetson side (driver and safety supervisor, both inactive) starts at boot. This launch:

- includes move_group.launch.py: move_group, the planning scene loader (#42) and RViz;
- includes positronic_bringup's mission.launch.py: mission_node, unconfigured;
- configures mission_node (the ChangeState waits for the node's service);
- activates mission_node when that configure succeeds. Its heartbeat then reaches the
  supervisor. A person's later deactivate of mission_node is left alone.

Nothing here can move the arm: it moves only after a person activates the safety supervisor
(make activate, #45). The activate of mission_node asks move_group for 2 s: if move_group is not
up by then the node stays inactive and logs "MoveIt not available"; then
`ros2 lifecycle set /mission_node activate` tries again.

Launch arguments: rviz (default true), use_sim_time (default false), planning_scene (default
true), passed on to the two launches.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, LogInfo
from launch.actions import RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events import matches_node_name
from launch_ros.events.lifecycle import ChangeState, StateTransition
from lifecycle_msgs.msg import Transition

MISSION_NODE = '/mission_node'


def change_state(transition_id):
    """Return the event that asks mission_node for one lifecycle transition."""
    return EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_node_name(MISSION_NODE), transition_id=transition_id))


def is_mission_node_configured(event):
    """Match mission_node's configuring -> inactive, and not a later deactivate."""
    return (isinstance(event, StateTransition)
            and event.action.node_name == MISSION_NODE
            and event.start_state == 'configuring'
            and event.goal_state == 'inactive')


def generate_launch_description():
    """Return the laptop launch: move_group, RViz, mission_node, and its configure/activate."""
    arguments = {name: LaunchConfiguration(name)
                 for name in ('use_sim_time', 'rviz', 'planning_scene')}
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('positronic_moveit_config'), 'launch',
            'move_group.launch.py')),
        launch_arguments=arguments.items())
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('positronic_bringup'), 'launch', 'mission.launch.py')),
        launch_arguments={'use_sim_time': arguments['use_sim_time']}.items())

    activate_mission = RegisterEventHandler(OnStateTransition(
        matcher=is_mission_node_configured,
        entities=[LogInfo(msg='mission_node configured: activating it'),
                  change_state(Transition.TRANSITION_ACTIVATE)]))

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true when the clock comes from Gazebo'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('planning_scene', default_value='true',
                              description='Load the workcell obstacles (#42) into move_group'),
        activate_mission,
        move_group,
        mission,
        change_state(Transition.TRANSITION_CONFIGURE),
    ])
