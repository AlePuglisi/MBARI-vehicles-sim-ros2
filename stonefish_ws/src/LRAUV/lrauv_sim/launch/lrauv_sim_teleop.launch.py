import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_name_arg = DeclareLaunchArgument(
        'robot_name', default_value='lrauv', description='Name of the robot')

    world_arg = DeclareLaunchArgument(
        'world', default_value='open_water',
        description='World name in ocean_sim/scenarios/worlds (or path to a world .scn)')

    control_arg = DeclareLaunchArgument(
        'control', default_value='keyboard',
        description="Teleop input: 'joy' or 'keyboard'")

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
                        FindPackageShare('lrauv_sim'), 'scenarios', 'lrauv.scn'
                    ]),
                }.items()
            ),
        ]
    )

    odom2tf_node = Node(
        package='lrauv_control',
        executable='odom2tf',
        output='screen',
    )

    use_joy = IfCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'joy'"]))
    use_keyboard = IfCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'keyboard'"]))

    # ---- joystick path ----
    joy_node = Node(
        package='joy',
        executable='joy_node',
        parameters=[{
            'deadzone': 0.1,
            'autorepeat_rate': 5.0,
            'sticky_buttons': False,
            'coalesce_interval_ms': 1,
        }],
        output='screen',
        condition=use_joy,
    )

    lrauv_joy_teleop_node = Node(
        package='lrauv_control',
        executable='lrauv_joy_teleop',
        output='screen',
        condition=use_joy,
    )

    # ---- keyboard path: needs a real terminal, so run it inside xterm ----
    lrauv_keyboard_teleop_node = Node(
        package='lrauv_control',
        executable='lrauv_keyboard_teleop',
        output='screen',
        prefix='xterm -title LRAUV_teleop -e',
        # parameters=[{'yaw_sign': 1.0, 'pitch_sign': 1.0, 'thrust_sign': 1.0}],
        condition=use_keyboard,
    )

    return LaunchDescription([
        robot_name_arg,
        world_arg,
        control_arg,
        namespace_action,
        odom2tf_node,
        joy_node,
        lrauv_joy_teleop_node,
        lrauv_keyboard_teleop_node,
    ])