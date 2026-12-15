import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import Command
from ament_index_python.packages import get_package_share_directory
import xacro 

def generate_launch_description():
    description_path = get_package_share_directory('ricketts_sim')
    xacro_path_estim = os.path.join(description_path, "urdf", "ricketts.urdf.xacro")
    robot_description = xacro.process_file(xacro_path_estim).toxml()


    #Declare launch arguments
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='ricketts',
        description='Name of the robot'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='midwater_calm',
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
                        FindPackageShare('ricketts_sim'), 'scenarios', 'ricketts_simple.scn'
                    ]),
                }.items()
            ),
        ]
    )

    odom2tf_node = Node(
            package='ricketts_control',
            executable='odom2tf',
            output='screen',
        )
    
    static_tf_node = Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            output="screen" ,
            arguments=["0", "0", "0", "0.0", "0", "0.0", "odom", "ricketts_frame"]
        )  
    
    joy_node = Node(
            package='joy',
            executable='joy_node',
            output='screen',
        )  
    
    ricketts_joy_teleop_node = Node(
            package='ricketts_control',
            executable='ricketts_joy_teleop',
            output='screen'
        )
    
    robot_state_publisher_gt_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher_gt',
        namespace='ground_truth',
        parameters=[{'robot_description': robot_description}],
        remappings=[
            ('/ground_truth/robot_description', '/robot_description_gt'),
            ('/ground_truth/joint_states', '/joint_states')
        ]
    )   

    ricketts_joint_states_node = Node(
            package='ricketts_control',
            executable='ricketts_joint_states',
            output='screen'
        )

    rviz_node =  Node(
            package='rviz2',
            namespace='',
            executable='rviz2',
            name='rviz2',
            arguments=['-d' + os.path.join(get_package_share_directory('ricketts_sim'), 'cfg', 'ricketts.rviz')]
        )
    
    return LaunchDescription([
        robot_name_arg,
        world_arg,
        namespace_action,

        odom2tf_node, 
        joy_node,
        ricketts_joy_teleop_node,
        static_tf_node,
        rviz_node, 
        ricketts_joint_states_node,

        TimerAction(
            period=5.0,
            actions=[robot_state_publisher_gt_node],
        )
    
        ])