#!/usr/bin/env python3

# Software License Agreement (BSD)
#
# @author    Luis Camero <lcamero@clearpathrobotics.com>
# @copyright (c) 2024, Clearpath Robotics, Inc., All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of Clearpath Robotics nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# Redistribution and use in source and binary forms, with or without
# modification, is not permitted without the express permission
# of Clearpath Robotics.
import os
import tempfile
import xacro
import xml.etree.ElementTree as ET
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, RegisterEventHandler
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from clearpath_config.clearpath_config import ClearpathConfig
from clearpath_config.common.utils.yaml import read_yaml
from launch.event_handlers import OnProcessStart

def launch_setup(context, *args, **kwargs):
    # Launch Configurations
    setup_path = LaunchConfiguration('setup_path')
    use_sim_time = LaunchConfiguration('use_sim_time')
    setup_path_context = setup_path.perform(context)

    # Namespace
    namespace = ClearpathConfig(
        os.path.join(setup_path_context, 'robot.yaml')
    ).get_namespace()

    # Robot Description
    robot_description = {
        'robot_description': xacro.process_file(
            os.path.join(setup_path_context, 'robot.urdf.xacro')
        ).toxml()
    }

    # Semantic Robot Description
    srdf = xacro.process_file(os.path.join(setup_path_context, 'robot.srdf'))
    # The cutter EE (mtu32_description's ee_cutter_link) replaces the 2F Lite's fingers, whose links stay
    # in the model inside its jaw: never check them against it. The generated SRDF disables only the pairs its random
    # samples saw touching (j100_0921, 2026-10-30: left_finger_dist was missed, and Servo stopped every cut).
    urdf_links = {link.get('name') for link in ET.fromstring(robot_description['robot_description']).iter('link')}
    if 'ee_cutter_link' in urdf_links:
        for finger in sorted(n for n in urdf_links if n.startswith('arm_0_gripper_') and '_finger_' in n):
            pair = srdf.createElement('disable_collisions')
            pair.setAttribute('link1', 'ee_cutter_link')
            pair.setAttribute('link2', finger)
            pair.setAttribute('reason', 'Never')
            srdf.documentElement.appendChild(pair)
    robot_description_semantic = {'robot_description_semantic': srdf.toxml()}

    # MoveIt Configuration
    # The generated moveit.yaml is scoped to <namespace>/move_group, so the servo
    # node does not receive its parameters. Extract the kinematics (IK solver) and
    # planning (joint limits) sections to pass to the servo node explicitly.
    moveit_yaml = os.path.join(setup_path_context, 'manipulators', 'config', 'moveit.yaml')
    moveit_params = read_yaml(moveit_yaml)
    moveit_params = moveit_params.get(namespace, moveit_params)
    moveit_params = moveit_params.get('move_group', moveit_params)
    moveit_params = moveit_params.get('ros__parameters', moveit_params)
    servo_moveit_params = {
        key: moveit_params[key]
        for key in ('robot_description_kinematics', 'robot_description_planning')
        if key in moveit_params
    }

    # Load Servo Configuration
    servo_yaml = os.path.join(
        get_package_share_directory('mtu32_bringup'),
        "config", "j100", "servo_config.yaml"
    )

    # MoveIt Servo Node
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        name="servo_node",
        namespace=namespace,
        parameters=[
            servo_yaml,
            robot_description,
            robot_description_semantic,
            servo_moveit_params,
            {"use_sim_time": use_sim_time},
        ],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
            ('joint_states', 'platform/joint_states'),
        ],
        output="screen",
    )

    # Optional: Command Mode Activation Event Handler
    activate_twist_mode = ExecuteProcess(
        cmd=[
            "ros2", "service", "call",
            f"/{namespace}/servo_node/switch_command_type",
            "moveit_msgs/srv/ServoCommandType",
            "{command_type: 1}"
        ],
        output="screen"
    )

    servo_start_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=servo_node,
            on_start=[activate_twist_mode],
        )
    )

    # Sim only (use_sim_time): MoveIt aborts a move it thinks overran (generated moveit.yaml: 1.2 x the planned
    # duration + 0.5 s). In the sim, moveit_sim_bridge plays the trajectory on sim time and reports done once the
    # arm settles (its settle_timeout, 10 s), while data through the fleet's shared zenoh router can stall for
    # seconds when sessions come and go -- a move then timed out although the arm got there. The margin above the
    # bridge's settle_timeout leaves the decision to the bridge. Real robots keep the generated values.
    # A file scoped like moveit.yaml (<namespace>/move_group): a parameters dict goes to a `/**` file, and rcl lets
    # moveit.yaml's node-specific value win over that whatever the order.
    # Every robot: OMPL's default collision-check spacing (0.5 % of the joint space's extent) let paths through the
    # 2 cm basket walls with the cutter EE; MoveIt's own validation then rejected them, and a drop failed all 3
    # attempts (j100_0921, 2026-10-30).
    overrides = {'ompl': {'arm_0': {'longest_valid_segment_fraction': 0.0005}}}
    if use_sim_time.perform(context).lower() == 'true':
        overrides['trajectory_execution'] = {'allowed_goal_duration_margin': 12.0}
    # Per real robot (config/moveit_robots.yaml, keyed by namespace): j100_0921's faster joint limits. Not in the
    # sim, whose arm drives are slower (stow_arm_cpp robots/j100_0921.yaml's speed scales).
    robots_file = os.path.join(get_package_share_directory('mtu32_bringup'), 'config', 'moveit_robots.yaml')
    if use_sim_time.perform(context).lower() != 'true' and os.path.isfile(robots_file):
        with open(robots_file) as f:
            mine = (yaml.safe_load(f) or {}).get(namespace) or {}

        def merge(a, b):
            return {**a, **{k: merge(a[k], v) if isinstance(v, dict) and isinstance(a.get(k), dict) else v
                            for k, v in b.items()}}
        overrides = merge(overrides, mine)
    sim_execution = [os.path.join(tempfile.gettempdir(), f'moveit_overrides_{namespace}.yaml')]
    with open(sim_execution[0], 'w') as f:
        yaml.safe_dump({namespace: {'move_group': {'ros__parameters': overrides}}}, f)

    return [
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='log',
            namespace=namespace,
            # MoveIt 2.12.4 segfaulted when two goals met at its start (j100_0921, 2026-10-21): without a respawn
            # every later arm goal failed until the whole stack was relaunched
            respawn=True,
            respawn_delay=2.0,
            parameters=[
                moveit_yaml,
                *sim_execution,
                robot_description,
                robot_description_semantic,
                {'use_sim_time': use_sim_time},
            ],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('joint_states', 'platform/joint_states'),
            ]
        ),
        servo_node,
        servo_start_handler
    ]


def generate_launch_description():
    arg_setup_path = DeclareLaunchArgument(
        'setup_path',
        default_value='/etc/clearpath/',
        description='Clearpath setup path'
    )
    arg_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        choices=['true', 'false'],
        description='use_sim_time'
    )
    ld = LaunchDescription()
    ld.add_action(arg_setup_path)
    ld.add_action(arg_use_sim_time)
    ld.add_action(OpaqueFunction(function=launch_setup))
    return ld
