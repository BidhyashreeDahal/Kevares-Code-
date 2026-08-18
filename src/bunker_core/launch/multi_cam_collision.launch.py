from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # Top Right RealSense
        Node(
            package='bunker_core',
            executable='realsense_top_right_publisher_node',
            name='realsense_top_right_publisher',
            output='screen'
        ),

        # Top Left RealSense
        Node(
            package='bunker_core',
            executable='realsense_top_left_publisher_node',
            name='realsense_top_left_publisher',
            output='screen'
        ),

        # # Rear Right RealSense
        # Node(
        #     package='bunker_core',
        #     executable='realsense_rear_right_publisher_node',
        #     name='realsense_rear_right_publisher',
        #     output='screen'
        # ),

        # # Rear Left RealSense
        # Node(
        #     package='bunker_core',
        #     executable='realsense_rear_left_publisher_node',
        #     name='realsense_rear_left_publisher',
        #     output='screen'
        # ),

        # Front / Default RealSense
        Node(
            package='bunker_core',
            executable='realsense_publisher_node',
            name='realsense_front_publisher',
            output='screen'
        ),

        Node(
            package='bunker_core',
            executable='realsense_trailer_rear_publisher_node',
            name='realsense_trailer_rear_publisher_node',
            output='screen'
        ),

        Node(
            package='bunker_core',
            executable='multi_cam_collision_avoidance',
            name='multi_cam_collision_avoidance',
            output='screen'
        ),
    ])