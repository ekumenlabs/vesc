# Copyright 2026 Ekumen, Inc.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Ekumen, Inc. nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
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

"""Launch the VESC hardware interface against a two-joint test robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch ros2_control with the selected forward controller and a joint state broadcaster."""
    declared_arguments = [
        DeclareLaunchArgument(
            'device',
            default_value='/dev/ttyACM0',
            description='Serial port the VESC is connected to.',
        ),
        DeclareLaunchArgument(
            'control_interface',
            default_value='velocity',
            choices=['position', 'velocity'],
            description='Command interface used to drive the motor joint.',
        ),
        DeclareLaunchArgument(
            'pole_pairs',
            default_value='2',
            description='Number of motor pole pairs (Velineon 3500 motor).',
        ),
        DeclareLaunchArgument(
            'gear_ratio',
            default_value='11.82',
            description='Gear ratio between the motor and the output shaft (Traxxas 4WD).',
        ),
    ]

    robot_description = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name='xacro')]),
                ' ',
                PathJoinSubstitution(
                    [
                        FindPackageShare('vesc_hardware_testbench'),
                        'urdf',
                        'vesc_hardware_testbench.urdf.xacro',
                    ]
                ),
                ' ',
                'device:=',
                LaunchConfiguration('device'),
                ' ',
                'control_interface:=',
                LaunchConfiguration('control_interface'),
                ' ',
                'pole_pairs:=',
                LaunchConfiguration('pole_pairs'),
                ' ',
                'gear_ratio:=',
                LaunchConfiguration('gear_ratio'),
            ]
        ),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            PathJoinSubstitution(
                [FindPackageShare('vesc_hardware_testbench'), 'config', 'controllers.yaml']
            ),
        ],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    controllers_file = PathJoinSubstitution(
        [FindPackageShare('vesc_hardware_testbench'), 'config', 'forward_controllers.yaml']
    )
    sensors_file = PathJoinSubstitution(
        [FindPackageShare('vesc_hardware_testbench'), 'config', 'sensors.yaml']
    )
    control_interface = LaunchConfiguration('control_interface')

    forward_position_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_position_controller', '--param-file', controllers_file],
        condition=IfCondition(
            PythonExpression(["'", control_interface, "' == 'position'"])
        ),
        output='screen',
    )

    forward_velocity_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_velocity_controller', '--param-file', controllers_file],
        condition=IfCondition(
            PythonExpression(["'", control_interface, "' == 'velocity'"])
        ),
        output='screen',
    )

    servo_forward_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['servo_forward_controller', '--param-file', controllers_file],
        output='screen',
    )

    imu_sensor_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_sensor_broadcaster', '--param-file', sensors_file],
        output='screen',
    )

    magnetometer_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['magnetometer_broadcaster', '--param-file', sensors_file],
        output='screen',
    )

    return LaunchDescription(
        declared_arguments
        + [
            robot_state_publisher,
            control_node,
            joint_state_broadcaster_spawner,
            forward_position_controller_spawner,
            forward_velocity_controller_spawner,
            servo_forward_controller_spawner,
            imu_sensor_broadcaster_spawner,
            magnetometer_broadcaster_spawner,
        ]
    )
