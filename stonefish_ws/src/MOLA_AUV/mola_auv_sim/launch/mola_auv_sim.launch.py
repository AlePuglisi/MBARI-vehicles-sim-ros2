import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # description_path = get_package_share_directory('ricketts_sim')
    # xacro_path = os.path.join(description_path, "urdf", "ricketts.urdf.xacro")
    # robot_description_command = Command(['xacro ', xacro_path])

    # Declare launch arguments
    # robot_name_arg = DeclareLaunchArgument(
    #     'robot_name',
    #     default_value='bluerov',
    #     description='Name of the robot'
    # )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='ocean',
        description='World name in ocean_sim/scenarios/worlds (or path to a world .scn)'
    )

    # Group action with namespace
    namespace_action = GroupAction(
        actions=[
            # Shared ocean_sim world + this robot (robot_position, rendering_quality, ...
            # can be overridden from the CLI)
            IncludeLaunchDescription(
                PathJoinSubstitution([
                    FindPackageShare('ocean_sim'), 'launch', 'ocean_sim.launch.py'
                ]),
                launch_arguments={
                    'world': LaunchConfiguration('world'),
                    'robot_scenario': PathJoinSubstitution([
                        FindPackageShare('mola_auv_sim'), 'scenarios', 'mola_auv.scn'
                    ]),
                }.items()
            ),
        ]
    )

    # odom2tf_node = Node(
    #         package='bluerov2_control',
    #         executable='odom2tf',
    #         output='screen',
    #     )
    
    # static_tf_node = Node(
    #         package="tf2_ros",
    #         executable="static_transform_publisher",
    #         output="screen" ,
    #         arguments=["0", "0", "0", "-1.57", "0", "-1.57", "odom", "base_visual"]
    #     )  
    
    joy_node = Node(
            package='joy',
            executable='joy_node',
            output='screen',
        )  
    
    # robot_state_publisher_node = Node(
    #     package='robot_state_publisher',
    #     executable='robot_state_publisher',
    #     parameters=[{'robot_description': robot_description_command}]
    # )   

    rviz_node =  Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            # arguments=['-d' + os.path.join(get_package_share_directory('ricketts_sim'), 'cfg', 'bluerriov2_rviz.rviz')]
        )
    
    return LaunchDescription([
        # robot_name_arg,
        world_arg,
        namespace_action,

        # odom2tf_node, 
        joy_node,
        # static_tf_node,
        # rviz_node, 

        # TimerAction(
        #     period=5.0,
        #     actions=[robot_state_publisher_node],
        # )
    
        ])