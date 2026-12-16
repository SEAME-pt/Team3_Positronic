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
#   #304: unit tests for laptop.launch.py, without launching anything. It declares rviz,
#   use_sim_time and planning_scene with the defaults of move_group.launch.py; it includes
#   move_group.launch.py and positronic_bringup's mission.launch.py, and those start move_group,
#   the planning scene loader, RViz and mission_node as a lifecycle node named /mission_node. The
#   launch emits the configure of /mission_node and of no other node; the activate follows only
#   mission_node's configuring -> inactive, not another node's and not a later deactivate.

"""Check what laptop.launch.py starts, and when it configures and activates mission_node."""

import importlib.util
import os
from types import SimpleNamespace

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState, StateTransition
from lifecycle_msgs.msg import Transition, TransitionEvent
import pytest


def load(package, name):
    """Import the installed launch/<name> of package as a module, without launching anything."""
    path = os.path.join(get_package_share_directory(package), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def laptop():
    """Return the laptop.launch.py module."""
    return load('positronic_moveit_config', 'laptop.launch.py')


@pytest.fixture(scope='module')
def description(laptop):
    """Return its LaunchDescription."""
    return laptop.generate_launch_description()


def of_type(description, kind):
    """Return the entities of the description that are a kind."""
    return [entity for entity in description.entities if isinstance(entity, kind)]


def test_declares_the_arguments_with_their_defaults(description):
    """Check rviz on, real clock, workcell obstacles loaded: a run on the real arm."""
    defaults = {argument.name: ''.join(part.text for part in argument.default_value)
                for argument in of_type(description, DeclareLaunchArgument)}
    assert defaults == {'rviz': 'true', 'use_sim_time': 'false', 'planning_scene': 'true'}


def include_path(include):
    """Return the path of the launch file an include loads (its location once loaded)."""
    source = include.launch_description_source
    source.get_launch_description(LaunchContext())
    return source.location


def started_nodes(description):
    """Return the nodes the two included launches start, with the default arguments."""
    context = LaunchContext()
    context.launch_configurations.update(
        {'use_sim_time': 'false', 'rviz': 'true', 'planning_scene': 'true'})
    nodes = []
    for include in of_type(description, IncludeLaunchDescription):
        path = include_path(include)
        module = load(path.split(os.sep)[-3], os.path.basename(path))
        nodes += [entity for entity in module.launch_setup(context) if isinstance(entity, Node)]
    return nodes


def test_includes_move_group_and_mission_launches(description):
    """Check the two includes: move_group.launch.py and bringup's mission.launch.py."""
    paths = sorted(include_path(include)
                   for include in of_type(description, IncludeLaunchDescription))
    assert [path.split(os.sep)[-3:] for path in paths] == [
        ['positronic_bringup', 'launch', 'mission.launch.py'],
        ['positronic_moveit_config', 'launch', 'move_group.launch.py'],
    ]


def test_starts_move_group_planning_scene_rviz_and_mission(description):
    """Check the four nodes of a run: move_group, the scene loader, RViz, mission_node."""
    executables = sorted(node.node_executable for node in started_nodes(description))
    assert executables == ['mission_node', 'move_group', 'planning_scene.py', 'rviz2']


def test_mission_node_is_a_lifecycle_node_named_mission_node(description):
    """Check mission_node can get ChangeState events, matched by its name."""
    mission = [node for node in started_nodes(description)
               if node.node_executable == 'mission_node']
    assert len(mission) == 1
    assert isinstance(mission[0], LifecycleNode)
    assert mission[0]._Node__node_name == 'mission_node'  # no public getter before launch
    assert mission[0]._Node__node_namespace == ''


def change_state_of(actions):
    """Return the transition id of the ChangeState emitted among actions, and its matcher."""
    events = [action.event for action in actions if isinstance(action, EmitEvent)]
    assert len(events) == 1
    assert isinstance(events[0], ChangeState)
    return events[0].transition_id, events[0].lifecycle_node_matcher


def test_configures_mission_node_at_start(description):
    """Check the launch emits the configure of /mission_node, and of no other node."""
    transition, matcher = change_state_of(description.entities)
    assert transition == Transition.TRANSITION_CONFIGURE
    assert matcher(SimpleNamespace(node_name='/mission_node'))
    assert not matcher(SimpleNamespace(node_name='/safety_supervisor'))


def transition_event(node_name, start, goal):
    """Return a StateTransition of node_name from start to goal."""
    message = TransitionEvent()
    message.start_state.label = start
    message.goal_state.label = goal
    return StateTransition(action=SimpleNamespace(node_name=node_name), msg=message)


@pytest.mark.parametrize('event, expected', [
    (transition_event('/mission_node', 'configuring', 'inactive'), True),
    (transition_event('/safety_supervisor', 'configuring', 'inactive'), False),
    (transition_event('/mission_node', 'deactivating', 'inactive'), False),
    (transition_event('/mission_node', 'activating', 'active'), False),
    (transition_event('/mission_node', 'configuring', 'unconfigured'), False),
    (SimpleNamespace(), False),
])
def test_activates_only_after_mission_node_is_configured(laptop, event, expected):
    """Check the activate follows mission_node's own configure only."""
    assert laptop.is_mission_node_configured(event) is expected


def test_the_activate_handler_activates_mission_node(description):
    """Check the state transition handler emits the activate of /mission_node."""
    handlers = [action.event_handler for action in of_type(description, RegisterEventHandler)
                if isinstance(action.event_handler, OnStateTransition)]
    assert len(handlers) == 1
    actions = handlers[0].handle(
        transition_event('/mission_node', 'configuring', 'inactive'), LaunchContext())
    transition, matcher = change_state_of(actions)
    assert transition == Transition.TRANSITION_ACTIVATE
    assert matcher(SimpleNamespace(node_name='/mission_node'))
    assert not matcher(SimpleNamespace(node_name='/safety_supervisor'))
