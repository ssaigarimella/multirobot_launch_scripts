# thermal_maponly.launch.py - camera + dense mapper WITHOUT visual odometry.
#
# Only for the bench study of thermal_bench.sh ("mapping only" row): the
# vehicle stands still, so the pose the mapper needs is a fixed transform
# (camera pitched 20 deg down) instead of the visual odometry's. Same camera
# driver, splitter, mapper configuration and two containers as tab 1 of the
# flight stack (realsense_example.launch.py); the visual SLAM node and
# odom_correction are simply not started. Never use this to fly.
from isaac_ros_launch_utils.all_types import *
import isaac_ros_launch_utils as lu

from nvblox_ros_python_utils.nvblox_launch_utils import NvbloxMode, NvbloxCamera
from nvblox_ros_python_utils.nvblox_constants import NVBLOX_CONTAINER_NAME

VSLAM_CONTAINER_NAME = 'vslam_container'


def generate_launch_description() -> LaunchDescription:
    actions = []
    actions.append(
        lu.include(
            'nvblox_examples_bringup',
            'launch/sensors/realsense.launch.py',
            launch_arguments={
                'container_name': VSLAM_CONTAINER_NAME,
                'camera_serial_numbers': '',
                'num_cameras': '1',
            },
            scoped=True))
    actions.append(
        lu.include(
            'nvblox_examples_bringup',
            'launch/perception/nvblox.launch.py',
            launch_arguments={
                'container_name': NVBLOX_CONTAINER_NAME,
                'mode': str(NvbloxMode.static),
                'camera': str(NvbloxCamera.realsense),
                'num_cameras': '1',
            }))
    actions.append(
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='thermal_fixed_pose',
            arguments=['--x', '0', '--y', '0', '--z', '0',
                       '--roll', '0', '--pitch', '0.349', '--yaw', '0',
                       '--frame-id', 'odom', '--child-frame-id', 'camera0_link']))
    actions.append(lu.component_container(VSLAM_CONTAINER_NAME))
    actions.append(
        Node(
            name=NVBLOX_CONTAINER_NAME,
            package='rclcpp_components',
            executable='component_container_mt',
            arguments=['--ros-args', '--log-level', 'info'],
            output='screen'))
    return LaunchDescription(actions)
