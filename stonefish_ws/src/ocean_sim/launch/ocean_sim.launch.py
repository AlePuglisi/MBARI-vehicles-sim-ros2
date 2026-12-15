"""Start the Stonefish simulator with an ocean_sim world and, optionally, one robot.

The world is picked by name from ocean_sim/scenarios/worlds (or given as a path to any .scn).
The robot is any robot .scn exposing the $(arg position) / $(arg orientation) spawn pose.
Both are combined by ocean_sim/scenarios/simulation.scn through stonefish_ros2 $(param ...)
substitution, so no per-robot copy of a world is needed.

Examples:
    # Preview a world without any robot
    ros2 launch ocean_sim ocean_sim.launch.py world:=tank
    # Any robot in any world (robot packages wrap this in their own launch files)
    ros2 launch ocean_sim ocean_sim.launch.py world:=coral_reef \
        robot_scenario:=$(ros2 pkg prefix mola_auv_sim)/share/mola_auv_sim/scenarios/mola_auv.scn \
        robot_position:="0.0 0.0 5.0"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

OCEAN_SIM_SHARE = get_package_share_directory('ocean_sim')
WORLDS_DIR = os.path.join(OCEAN_SIM_SHARE, 'scenarios', 'worlds')

LAUNCH_ARGS = {
    'world': ('ocean',
              'World name in ocean_sim/scenarios/worlds (e.g. ocean, coral_reef, tank) '
              'or a path to a world .scn'),
    'robot_scenario': ('',
                       'Absolute path of the robot .scn to spawn. Empty: world only'),
    'robot_position': ('0.0 0.0 2.0', 'Robot spawn position "x y z", world NED [m]'),
    'robot_orientation': ('0.0 0.0 0.0', 'Robot spawn orientation "roll pitch yaw" [rad]'),
    'simulation_rate': ('100.0', 'Physics update rate [Hz]'),
    'window_res_x': ('1200', 'Window width [px]'),
    'window_res_y': ('800', 'Window height [px]'),
    'rendering_quality': ('high', 'low, medium or high'),
}


def _available_worlds():
    return sorted(f[:-len('.scn')] for f in os.listdir(WORLDS_DIR) if f.endswith('.scn'))


def _resolve_world(world):
    if world.endswith('.scn') or os.sep in world:
        path = os.path.abspath(os.path.expanduser(world))
    else:
        path = os.path.join(WORLDS_DIR, world + '.scn')
    if not os.path.isfile(path):
        raise RuntimeError(
            f"ocean_sim: world '{world}' not found ({path}). "
            f"Available worlds: {', '.join(_available_worlds())}")
    return path


def _launch_simulator(context):
    cfg = {name: LaunchConfiguration(name).perform(context) for name in LAUNCH_ARGS}

    world = _resolve_world(cfg['world'])
    robot = cfg['robot_scenario']
    if robot:
        robot = os.path.abspath(os.path.expanduser(robot))
        if not os.path.isfile(robot):
            raise RuntimeError(f'ocean_sim: robot scenario not found: {robot}')
        scenario = os.path.join(OCEAN_SIM_SHARE, 'scenarios', 'simulation.scn')
    else:
        scenario = world  # a world is a complete scenario on its own

    # Read by simulation.scn via $(param ...); forced to str so "2" is not typed as int.
    params = {
        'world_scenario': world,
        'robot_scenario': robot,
        'robot_position': cfg['robot_position'],
        'robot_orientation': cfg['robot_orientation'],
    }

    return [Node(
        package='stonefish_ros2',
        executable='stonefish_simulator',
        namespace='stonefish_ros2',
        name='stonefish_simulator',
        # Every asset path in the scenarios is absolute ($(find <pkg>)/...), so the data
        # directory is only the fallback for relative paths.
        arguments=[os.path.join(OCEAN_SIM_SHARE, 'data'), scenario, cfg['simulation_rate'],
                   cfg['window_res_x'], cfg['window_res_y'], cfg['rendering_quality']],
        parameters=[{k: ParameterValue(v, value_type=str) for k, v in params.items()}],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description)
         for name, (default, description) in LAUNCH_ARGS.items()]
        + [OpaqueFunction(function=_launch_simulator)])
