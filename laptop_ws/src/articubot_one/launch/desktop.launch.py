import atexit
import fcntl
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    domain = os.getenv('ROS_DOMAIN_ID', '0')
    fd = os.open(f'/tmp/cc_desktop_{os.getuid()}_{domain}.lock',
                 os.O_CREAT | os.O_RDWR, 0o600)
    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    atexit.register(os.close, fd)
    share = get_package_share_directory('articubot_one')

    def cfg(filename):
        return os.path.join(share, 'config', filename)

    def enabled(key):
        return LaunchConfiguration(key).perform(context) == 'true'

    clock = {'use_sim_time': enabled('use_sim_time')}
    description = xacro.process_file(
        os.path.join(share, 'description', 'robot.hardware.urdf.xacro'),
        mappings={'device': LaunchConfiguration('device').perform(context)},
    ).toxml()
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}, clock]),
        Node(package='cc_wheel_odometry', executable='wheel_odom_tf.py',
             parameters=[clock]),
        Node(package='twist_mux', executable='twist_mux',
             parameters=[cfg('mux.yaml'), clock],
             remappings=[('cmd_vel_out', '/diff_cont/cmd_vel_unstamped')]),
    ]
    if enabled('slam'):
        nodes.append(Node(
            package='cc_slam', executable='async_slam_node', name='slam_toolbox',
            parameters=[LaunchConfiguration('slam_params_file'), clock]))
    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(
                reason='Essential desktop process exited.'))],
        )) for node in nodes
    ]
    nodes.append(Node(
        package='cc_wheel_odometry', executable='tf_to_pose.py',
        parameters=[clock, {'publish_rate': ParameterValue(
            LaunchConfiguration('pose_publish_rate'), value_type=float)}]))
    if enabled('joy'):
        nodes.extend([
            Node(package='joy', executable='joy_node', parameters=[cfg('joy.yaml')]),
            Node(package='teleop_twist_joy', executable='teleop_node',
                 name='teleop_twist_joy_node', parameters=[cfg('joy.yaml')],
                 remappings=[('cmd_vel', '/cmd_vel_joy')]),
        ])
    if enabled('rviz'):
        nodes.append(Node(package='rviz2', executable='rviz2',
                          parameters=[clock], arguments=['-d', cfg('robot.rviz')]))
    if enabled('matlab'):
        model = os.path.join(share, 'matlab', 'configure_and_open.m')
        nodes.append(ExecuteProcess(cmd=['matlab', '-desktop', '-r', f"run('{model}')"]))
    return handlers + nodes


def generate_launch_description():
    share = get_package_share_directory('articubot_one')
    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
        DeclareLaunchArgument('device', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument(
            'slam_params_file', default_value=os.path.join(share, 'config', 'slam.yaml'),
            description='SLAM tuning file; restart the launch after changing parameters.'),
        DeclareLaunchArgument(
            'pose_publish_rate', default_value='30.0',
            description='Maximum /robot_pose rate; actual rate follows fresh TF availability.'),
        *[DeclareLaunchArgument(key, default_value=value, choices=['true', 'false'])
          for key, value in [('joy', 'true'), ('slam', 'true'), ('rviz', 'true'),
                             ('matlab', 'false'), ('use_sim_time', 'false')]],
        OpaqueFunction(function=setup),
    ])
