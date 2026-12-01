import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WEEK1_PKG = 'up_week1'
WEEK1_LAUNCH = 'week1.launch.py'
WORLD_NAME = 'up_maze'
VEHICLE = 'auv_hex'

# TODO: up_week2'nin dim dunyasindaki gunes degeriyle esitle
DIM_SUN_DIFFUSE = '0.12 0.12 0.12 1'

# maze -> varsayilan baslangic (x, y, yaw); launch argumanlariyla ezilir
START = {'a': (-5.0, -5.0, 0.0), 'b': (-5.0, -5.0, 0.0)}

BRIDGE_ARGS = [
    '/model/%s/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist' % VEHICLE,
    '/imu/data_raw@sensor_msgs/msg/Imu[ignition.msgs.IMU',
    '/imu/mag@sensor_msgs/msg/MagneticField[ignition.msgs.Magnetometer',
    '/acoustic/front@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
    '/acoustic/left@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
    '/acoustic/right@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
    '/acoustic/bottom@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
    # Asagidaki ikisi SADECE degerlendirme araci icin (fuzyon/kesif kullanmaz)
    '/auv/contact@ros_gz_interfaces/msg/Contacts[ignition.msgs.Contacts',
    '/ground_truth/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
]


def _make_world(share, maze, lighting):
    src = os.path.join(share, 'worlds', 'maze_%s.sdf' % maze)
    if not os.path.isfile(src):
        raise RuntimeError('world not found: %s' % src)
    if lighting == 'normal':
        return src
    with open(src) as f:
        text = f.read()

    def _dim(match):
        return re.sub(r'<diffuse>[^<]*</diffuse>',
                      '<diffuse>%s</diffuse>' % DIM_SUN_DIFFUSE,
                      match.group(0), count=1)

    text, n = re.subn(r'<light type="directional" name="sun">.*?</light>',
                      _dim, text, flags=re.S)
    if n != 1:
        raise RuntimeError('sun light block not found in %s' % src)
    out = os.path.join(tempfile.gettempdir(), 'maze_%s_dim.sdf' % maze)
    with open(out, 'w') as f:
        f.write(text)
    return out


def _setup(context, *args, **kwargs):
    share = get_package_share_directory('up_week3')
    w2_share = get_package_share_directory('up_week2')
    maze = LaunchConfiguration('maze').perform(context)
    lighting = LaunchConfiguration('lighting').perform(context)
    if maze not in START:
        raise RuntimeError("maze must be 'a' or 'b'")
    if lighting not in ('normal', 'dim'):
        raise RuntimeError("lighting must be 'normal' or 'dim'")

    dx, dy, dyaw = START[maze]
    x = LaunchConfiguration('x').perform(context) or str(dx)
    y = LaunchConfiguration('y').perform(context) or str(dy)
    yaw = LaunchConfiguration('yaw').perform(context) or str(dyaw)
    z = LaunchConfiguration('z').perform(context)
    delay = float(LaunchConfiguration('spawn_delay').perform(context))

    params = LaunchConfiguration('params_file').perform(context)
    if not params:
        params = os.path.join(
            w2_share, 'config',
            'detector.yaml' if lighting == 'normal' else 'detector_dim.yaml')

    world = _make_world(share, maze, lighting)
    sensors_yaml = os.path.join(share, 'config', 'sensors.yaml')
    estimator_yaml = os.path.join(share, 'config', 'estimator.yaml')
    estimator_yaml = os.path.join(share, 'config', 'estimator.yaml')

    spawn = Node(
        package='ros_gz_sim', executable='create', name='spawn_auv',
        arguments=['-world', WORLD_NAME,
                   '-file', os.path.join(share, 'models', VEHICLE, 'model.sdf'),
                   '-name', VEHICLE,
                   '-x', x, '-y', y, '-z', z, '-Y', yaw],
        output='screen')

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory(WEEK1_PKG), 'launch', WEEK1_LAUNCH)),
            launch_arguments={'world': world}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='clock_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
             output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             name='vehicle_bridge', arguments=BRIDGE_ARGS,
             remappings=[('/model/%s/cmd_vel' % VEHICLE, '/cmd_vel')],
             output='screen'),
        TimerAction(period=delay, actions=[spawn]),
        Node(package='up_week2', executable='red_target_detector',
             name='red_target_detector', parameters=[params], output='screen'),
        Node(package='up_week3', executable='range_sim', name='range_sim',
             parameters=[sensors_yaml], output='screen'),
        Node(package='up_week3', executable='dvl_sim', name='dvl_sim',
             parameters=[sensors_yaml], output='screen'),
        Node(package='up_week3', executable='raw_odometry',
             name='raw_odometry', parameters=[sensors_yaml],
             output='screen'),
        Node(package='up_week3', executable='state_estimator',
             name='state_estimator', parameters=[estimator_yaml],
             output='screen'),
        Node(package='up_week3', executable='state_estimator',
             name='state_estimator', parameters=[estimator_yaml],
             output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('maze', default_value='a', description='a | b'),
        DeclareLaunchArgument('lighting', default_value='normal',
                              description='normal | dim'),
        DeclareLaunchArgument('x', default_value='', description='start x [m]'),
        DeclareLaunchArgument('y', default_value='', description='start y [m]'),
        DeclareLaunchArgument('yaw', default_value='',
                              description='start yaw [rad]'),
        DeclareLaunchArgument('z', default_value='-1.0',
                              description='cruise depth [m]'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='detector params (default: per lighting)'),
        DeclareLaunchArgument('spawn_delay', default_value='6.0',
                              description='seconds to wait before spawning the AUV'),
        OpaqueFunction(function=_setup),
    ])
