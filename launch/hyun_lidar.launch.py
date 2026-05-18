#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_share = get_package_share_directory('hyun_lidar')

    

    use_sim_time_arg = DeclareLaunchArgument(

        'use_sim_time',

        default_value='false',

        description='Use simulation (Gazebo) clock if true'

    )

    

    map_file_arg = DeclareLaunchArgument(

        'map_file',

        default_value=os.path.join(pkg_share, 'maps', 'my_environment.yaml'),

        description='Path to map YAML file'

    )

    

    rviz_config = os.path.join(pkg_share, 'config', 'config_local.rviz')

    

    return LaunchDescription([

        use_sim_time_arg,

        map_file_arg,

        

        # Map Loader

        Node(

            package='hyun_lidar',

            executable='map_loader',

            name='map_loader',

            output='screen',

            parameters=[{

                'map_file': LaunchConfiguration('map_file'),

                'use_sim_time': LaunchConfiguration('use_sim_time')

            }]

        ),

        

        # Initial Pose Publisher

        Node(

            package='hyun_lidar',

            executable='initial_pose_publisher',

            name='initial_pose_publisher',

            output='screen',

            parameters=[{

                'initial_x': -2.2863,

                'initial_y': 0.52757,

                'initial_theta': -1.0,

                'std_x': 0.25,

                'std_y': 0.25,

                'std_theta': 0.1,

                'use_sim_time': LaunchConfiguration('use_sim_time')

            }]

        ),

        

        # Goal Position Publisher

        Node(

            package='hyun_lidar',

            executable='goal_position_publisher',

            name='goal_position_publisher',

            output='screen',

            parameters=[{

                'goal_x': -0.434911,

                'goal_y': 0.41079,

                'goal_theta': 0.8,

                'use_sim_time': LaunchConfiguration('use_sim_time')

            }]

        ),

        

        # Particle Filter Localizer

        Node(

            package='hyun_lidar',

            executable='hyun_lidar_node',

            name='localizer',

            output='screen',

            parameters=[{

                'num_particles': 2500,  # 1000 → 2000으로 증가 (정확도 향상)

                'resample_interval': 10,

                'use_sim_time': LaunchConfiguration('use_sim_time')

            }]

        ),

        

        # Path Planner

        Node(

            package='hyun_lidar',

            executable='a_star',

            name='planner',

            output='screen',

            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]

        ),

        

        # Controller

        Node(

            package='hyun_lidar',

            executable='controller',

            name='controller',

            output='screen',

            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]

        ),

        

        # Static TF, base_footprint to base_link

        Node(

            package='tf2_ros',

            executable='static_transform_publisher',

            arguments=['0', '0', '0.05', '0', '0', '0', 'base_footprint', 'base_link'],

            output='screen',

            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]

        ),

        

        # RViz

        Node(

        package='rviz2',

        executable='rviz2',

        name='rviz2',

        arguments=['-d', rviz_config],

        output='screen',

        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]

         ),

        

    ])