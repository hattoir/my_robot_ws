import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('my_robot_bringup')

    return LaunchDescription([
        # 1. YDLidar X2L 起動 (ケーブル後ろ向き)
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_node',
            parameters=[{
                'port': '/dev/ttyUSB0',
                'baudrate': 115200,
                'frame_id': 'base_scan',
                'reversion': False, # 後ろ向き設置ならFalseで前が0度
            }]
        ),

        # 2. 静的座標変換 (TF) - 前5cm、上5cm
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0.05', '0', '0.05', '0', '0', '0', 'base_link', 'base_scan']
        ),

        # 3. RF2O Laser Odometry (エンコーダー代わり)
        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            parameters=[{
                'laser_scan_topic': '/scan',
                'odom_topic': '/odom',
                'publish_tf': True,
                'base_frame_id': 'base_link',
                'odom_frame_id': 'odom',
            }]
        ),

        # 4. micro-ROS Agent (ESPr-S3用)
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            name='micro_ros_agent',
            arguments=['serial', '--dev', '/dev/ttyACM0']
        ),
    ])