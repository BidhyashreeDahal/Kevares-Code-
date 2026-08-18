# from build.bunker_core.build.lib.tests import cargohauling_navigation_node
from setuptools import find_packages, setup

package_name = 'bunker_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ekf.launch.py']),  # Include launch files
        ('share/' + package_name + '/launch', ['launch/start_robot_launch.py']),
        ('share/' + package_name + '/launch', ['launch/cargo_record.launch.py']),
        ('share/' + package_name + '/launch', ['launch/multi_cam_collision.launch.py']),
        ('share/' + package_name + '/config', ['config/ekf.yaml']),  # Include config files
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'gps_subscriber_node = bunker_core.gps_subscriber_node:main',
            'path_perimeter_node = bunker_core.path_perimeter_node:main',
            'path_planning_node = bunker_core.path_planning_node:main',
            'robot_teleop_node = bunker_core.robot_teleop_node:main',
            'path_generator_node = bunker_core.path_generator_node:main',
            'navigation_node = bunker_core.navigation_node:main',
            'pose_calculator_node = bunker_core.pose_calculator_node:main',
            'IMU_node = bunker_core.IMU_node:main',
            'gps_node = bunker_core.gps_node:main',
            'robot_controller_node = bunker_core.robot_controller_node:main',
            'realsense_publisher_node = bunker_core.realsense_publisher_node:main',
            'realsense_left_publisher_node = bunker_core.realsense_left_publisher_node:main',
            'realsense_right_publisher_node = bunker_core.realsense_right_publisher_node:main',
            'realsense_top_right_publisher_node = bunker_core.realsense_top_right_publisher_node:main',
            'realsense_top_left_publisher_node = bunker_core.realsense_top_left_publisher_node:main',
            'realsense_rear_right_publisher_node = bunker_core.realsense_rear_right_publisher_node:main',
            'realsense_rear_left_publisher_node = bunker_core.realsense_rear_left_publisher_node:main',
            'realsense_trailer_rear_publisher_node = bunker_core.realsense_trailer_rear_publisher_node:main',
            'multi_cam_collision_avoidance = bunker_core.multi_cam_collision_avoidance:main',
            'dodging_node = bunker_core.dodging_node:main',
            'stanlynavigation_node = bunker_core.stanlynavigation_node:main',
            'stanlynavigation_node_original = bunker_core.stanlynavigation_node_original:main',
            'stanlynavigation_node_dodging = bunker_core.stanlynavigation_node_dodging:main',
            'discord_zigzag_test_node = bunker_core.discord_zigzag_test_node:main',
            'discord_status_test_node = bunker_core.discord_status_test_node:main',  # ✅ NEW LINE
            'path_generator_node_original = bunker_core.path_generator_node_original:main',
            'path_generator_node_abd = bunker_core.path_generator_node_abd:main',
            'collision_avoidance_node = bunker_core.collision_avoidance_node:main',
            'collision_avoidance_node_abd = bunker_core.collision_avoidance_node_abd:main',
            'stanlynavigation_node_original_abd = bunker_core.stanlynavigation_node_original_abd:main',
            'obstacle_stop_node = bunker_core.obstacle_stop_node:main',
            'can_feedback_node = bunker_core.can_feedback_node:main',
            'cargo_path_perimeter_node = bunker_core.cargo_path_perimeter_node:main',
            'cargohauling_navigation_node = bunker_core.cargohauling_navigation_node:main',
            'gps_logger_node = bunker_core.gps_logger_node:main',
            'object_detection_node = bunker_core.object_detection_node:main'
        
            # 'bash_script_node = bunker_core.bash_script_node:main',
            
        ],
    },
)

