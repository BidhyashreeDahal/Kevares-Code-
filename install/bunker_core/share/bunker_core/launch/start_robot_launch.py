#!/usr/bin/env python3

import launch
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'bunker_core'  

    # Node for the realsense publisher 
    realsense_node = Node(
        package=package_name,
        executable='realsense_publisher_node',
        name='realsense_publisher_node',
        output='screen'
    )

    realsense_left_node = Node(
        package=package_name,
        executable='realsense_left_publisher_node',
        name='realsense_left_publisher_node',
        output='screen'
    )

    realsense_right_node = Node(
        package=package_name,
        executable='realsense_right_publisher_node',
        name='realsense_right_publisher_node',
        output='screen'
    )

    # Node for GPS data
    gps_node = Node(
        package=package_name,
        executable='gps_node',
        name='gps_node',
        output='screen'
    )

    # Node for robot controller
    robot_controller_node = Node(
        package=package_name,
        executable='robot_controller_node',
        name='robot_controller_node',
        output='screen'
    )
    dodging_node = Node(
        package=package_name,
        executable='dodging_node',
        name='dodging_node',
        output='screen'
    )

    discord_zigzag_test_node = Node(
        package=package_name,
        executable='discord_zigzag_test_node',
        name='discord_zigzag_test_node',
        output='screen'
    )
    
    path_perimeter_node= Node(
        package=package_name,
        executable='path_perimeter_node',
        name='path_perimeter_node',
        output='screen'
    )

   
    path_generator_node= Node(
        package=package_name,
        executable='path_generator_node',
        name='path_generator_node',
        output='screen'
    )

  

    stanlynavigation_node= Node(
        package=package_name,
        executable='stanlynavigation_node',
        name='stanlynavigation_node',
        output='screen'
    )

    stanlynavigation_node_dodging= Node(
        package=package_name,
        executable='stanlynavigation_node_dodging',
        name='stanlynavigation_node_dodging',
        output='screen'
    )
    stanlynavigation_node_original_abd= Node(
        package=package_name,
        executable='stanlynavigation_node_original_abd',
        name='stanlynavigation_node_original_abd',
        output='screen'
    )
    collision_avoidance_node= Node(
        package=package_name,
        executable='collision_avoidance_node',
        name='collision_avoidance_node',
        output='screen'
    )

    obstacle_stop_node=Node(
        package=package_name,
        executable='obstacle_stop_node',
        name='obstacle_stop_node',
        output='screen'
    )

    can_feedback_node=Node(
        package=package_name,
        executable='can_feedback_node',
        name='can_feedback_node',
        output='screen'
    )
    # Added===============================================================
    cargo_path_perimeter_node= Node(
        package=package_name,
        executable='cargo_path_perimeter_node',
        name='cargo_path_perimeter_node',
        output='screen'
    )

    #### Added==============================================
    cargohauling_navigation_node= Node(
        package=package_name,
        executable='cargohauling_navigation_node',
        name='cargohauling_navigation_node',
        output='screen'
    )
    #### GPS Logger ================================================
    gps_logger_node= Node(
        package=package_name,
        executable='gps_logger_node',
        name='gps_logger_node',
        output='screen'
    )




    object_detection_node = Node(
        package=package_name,
        executable='object_detection_node',
        name='object_detection_node',
        output='screen'
    )

    return LaunchDescription([
        realsense_node,
        realsense_left_node,
        realsense_right_node,
        gps_node,
        # imu_node,
        robot_controller_node,
        #dodging_node,
        discord_zigzag_test_node,
        path_perimeter_node,
        path_generator_node,
        stanlynavigation_node,
        can_feedback_node,
        cargo_path_perimeter_node,
        cargohauling_navigation_node,
        gps_logger_node,
        object_detection_node,

        # stanlynavigation_node_dodging,
        # collision_avoidance_node,
        # stanlynavigation_node_original_abd,
        #obstacle_stop_node,
    ])

