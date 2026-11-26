import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    description_path = get_package_share_directory('mola_auv_sim')
    xacro_path_gt = os.path.join(description_path, "urdf", "mola_auv_gt.urdf.xacro")
    robot_description_gt = xacro.process_file(xacro_path_gt).toxml()

    xacro_path_estim = os.path.join(description_path, "urdf", "mola_auv.urdf.xacro")
    robot_description_estim = xacro.process_file(xacro_path_estim).toxml()

    # ---- Launch arguments ----
    robot_name_arg = DeclareLaunchArgument(
        'robot_name', default_value='mola_auv', description='Name of the robot')

    scenario_arg = DeclareLaunchArgument(
        'scenario', default_value='ocean', description='Name of the Simulation Scenario')

    control_arg = DeclareLaunchArgument(
        'control', default_value='keyboard',
        description="Teleop input: 'joy' or 'keyboard'")

    use_joy = IfCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'joy'"]))
    use_keyboard = IfCondition(PythonExpression(["'", LaunchConfiguration('control'), "' == 'keyboard'"]))

    # ---- Simulator ----
    namespace_action = GroupAction(
        actions=[
            IncludeLaunchDescription(
                PathJoinSubstitution([
                    FindPackageShare('stonefish_ros2'), 'launch', 'stonefish_simulator.launch.py'
                ]),
                launch_arguments={
                    'simulation_data': PathJoinSubstitution([
                        FindPackageShare('mola_auv_sim'), 'data'
                    ]),
                    'scenario_desc': PathJoinSubstitution([
                        FindPackageShare('mola_auv_sim'), 'scenarios',
                        PythonExpression(["'", LaunchConfiguration('scenario'), "' + '.scn'"])
                    ]),
                    'simulation_rate': '100.0',
                    'window_res_x': '1200',
                    'window_res_y': '800',
                    'rendering_quality': 'high'
                }.items()
            ),
        ]
    )

    odom2tf_node = Node(
        package='mola_auv_control',
        executable='odom2tf',
        output='screen',
    )

    # ---- Joystick teleop (only when control:=joy) ----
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

    mola_auv_joy_teleop_node = Node(
        package='mola_auv_control',
        executable='mola_auv_joy_teleop',
        output='screen',
        condition=use_joy,
    )

    # ---- Keyboard teleop (only when control:=keyboard) ----
    # Needs a real TTY, so it runs inside its own xterm window.
    mola_auv_keyboard_teleop_node = Node(
        package='mola_auv_control',
        executable='mola_auv_keyboard_teleop',
        output='screen',
        prefix='xterm -title MOLA_teleop -e',
        # parameters=[{'step': 0.05, 'servo_step': 0.1}],
        condition=use_keyboard,
    )

    # ---- TF / state publishers ----
    static_tf_node_gt = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "odom", "mola_auv_base_gt"]
    )

    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "odom", "mola_auv_base"]
    )

    mola_auv_joint_states_node = Node(
        package='mola_auv_control',
        executable='mola_auv_joint_states_simple',
        output='screen'
    )

    robot_state_publisher_gt_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher_gt',
        namespace='ground_truth',
        parameters=[{'robot_description': robot_description_gt}],
        remappings=[
            ('/ground_truth/robot_description', '/robot_description_gt'),
            ('/ground_truth/joint_states', '/joint_states')
        ]
    )

    robot_state_publisher_estim_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher_estim',
        namespace='estimated',
        parameters=[{'robot_description': robot_description_estim}],
        remappings=[
            ('/estimated/robot_description', '/robot_description_estim'),
            ('/estimated/joint_states', '/joint_states')
        ]
    )

    rviz_node = Node(
        package='rviz2',
        namespace='',
        executable='rviz2',
        name='rviz2',
        arguments=['-d' + os.path.join(
            get_package_share_directory('mola_auv_sim'), 'cfg', 'mola_auv_sim_stereo.rviz')]
    )

    return LaunchDescription([
        robot_name_arg,
        scenario_arg,
        control_arg,
        namespace_action,

        odom2tf_node,
        joy_node,
        mola_auv_joy_teleop_node,
        mola_auv_keyboard_teleop_node,
        static_tf_node_gt,
        static_tf_node,
        rviz_node,
        mola_auv_joint_states_node,
        TimerAction(period=2.0, actions=[robot_state_publisher_gt_node]),
        TimerAction(period=2.0, actions=[robot_state_publisher_estim_node]),
    ])