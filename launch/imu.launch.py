# SPDX-License-Identifier: Apache-2.0
"""The IMU driver (imu/data_raw) and Madgwick fusion (imu/data, orientation).

    ros2 launch pico_lsm6ds3_ros2 imu.launch.py [device:=/dev/input/by-id/...]
        [frame_id:=imu_link] [publish_tf:=false] [fixed_frame:=odom]
        [stationary_source:=imu|odom|both] [namespace:=] [container:=] [driver:=cpp|python]

Both nodes are components, and run in one process with intra-process communication: in the
container named by `container`, which must be running, or else in one of their own. With
driver:=python the driver is a separate process, and only Madgwick goes into `container`; without
`container`, Madgwick is then a separate process too.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import (ComposableNodeContainer, LoadComposableNodes, Node,
                                PushRosNamespace)
from launch_ros.descriptions import ComposableNode, ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import to_parameters_list


def nodes(context):
    lc = LaunchConfiguration
    container = lc('container').perform(context)
    namespace = lc('namespace').perform(context).strip('/')
    python_driver = lc('driver').perform(context) == 'python'

    def parameters(argument, node, overrides):
        # The files name the nodes without a namespace, which matches only in the root namespace.
        # In another one, pass what they hold for the node in the root namespace too.
        path = lc(argument).perform(context)
        root = {p.name: p.value for p in to_parameters_list(context, node, '', [Path(path)])}
        return ([root] if namespace and root else []) + [path, overrides]

    driver = {
        'package': 'pico_lsm6ds3_ros2',
        'name': 'pico_lsm6ds3_driver',
        'parameters': parameters('driver_params', 'pico_lsm6ds3_driver', {
            'device': ParameterValue(lc('device'), value_type=str),
            'frame_id': lc('frame_id'),
            'stationary_source': lc('stationary_source'),
        }),
    }
    fusion = {
        'package': 'imu_filter_madgwick',
        'name': 'imu_filter',
        'parameters': parameters('madgwick_params', 'imu_filter', {
            'publish_tf': ParameterValue(lc('publish_tf'), value_type=bool),
            'fixed_frame': lc('fixed_frame'),
        }),
    }

    intra_process = {'extra_arguments': [{'use_intra_process_comms': True}]}
    actions = []
    components = []
    if python_driver:
        actions.append(Node(executable='driver', output='screen', **driver))
    else:
        components.append(ComposableNode(
            plugin='pico_lsm6ds3_ros2::ImuDriver', **driver, **intra_process))
    if python_driver and not container:
        actions.append(Node(executable='imu_filter_madgwick_node', output='screen', **fusion))
    else:
        components.append(ComposableNode(
            plugin='ImuFilterMadgwickRos', **fusion, **intra_process))

    if components and container:
        actions.append(LoadComposableNodes(
            target_container=container, composable_node_descriptions=components))
    elif components:
        # Single-threaded: the driver reads in a thread of its own, so the executor only has
        # Madgwick's callback and the diagnostics.
        actions.append(ComposableNodeContainer(
            package='rclcpp_components', executable='component_container', name='imu_container',
            namespace='', output='screen', composable_node_descriptions=components))
    return [GroupAction([PushRosNamespace(namespace), *actions])]


def generate_launch_description():
    config = PathJoinSubstitution([FindPackageShare('pico_lsm6ds3_ros2'), 'config'])
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='',
                              description='evdev node of the IMU; empty: the first '
                                          '/dev/input/by-id/usb-2e8a_LSM6DS3*-event-*'),
        DeclareLaunchArgument('frame_id', default_value='imu_link'),
        DeclareLaunchArgument('publish_tf', default_value='false',
                              description='Madgwick publishes fixed_frame -> frame_id. true '
                                          'for standalone validation; false on the robot, where '
                                          'robot_localization owns TF'),
        DeclareLaunchArgument('fixed_frame', default_value='odom',
                              description='parent frame of the Madgwick TF (publish_tf)'),
        DeclareLaunchArgument('stationary_source', default_value='imu',
                              description='what decides "at rest" for the gyro bias: imu, '
                                          'odom (the wheel odometry) or both'),
        DeclareLaunchArgument('driver_params', default_value=PathJoinSubstitution(
            [config, 'driver.yaml'])),
        DeclareLaunchArgument('madgwick_params', default_value=PathJoinSubstitution(
            [config, 'madgwick.yaml'])),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('container', default_value='',
                              description='full name of a running component container to load '
                                          'the nodes into, e.g. /sensors; empty: start one, '
                                          'imu_container'),
        DeclareLaunchArgument('driver', default_value='cpp', choices=['cpp', 'python'],
                              description='cpp: the component; python: the Python driver, as a '
                                          'separate process'),
        OpaqueFunction(function=nodes),
    ])
