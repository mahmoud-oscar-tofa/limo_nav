"""Navigation services for the commissioned classroom base; the supervisor owns hardware bring-up."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from pathlib import Path
import yaml


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package))/'launch'/filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments=arguments.items())


def generate_launch_description():
    if not Path('/course/nav2.yaml').is_file():
        raise FileNotFoundError('Mount the prepared private course overlay at /course')
    settings = yaml.safe_load(Path('/course/nav2.yaml').read_text())
    costmap = settings['global_costmap']['global_costmap']['ros__parameters']
    mapper = Path(get_package_share_directory('limo_mapping'))/'config/mapping.yaml'
    slam = yaml.safe_load(mapper.read_text())['slam_toolbox']['ros__parameters']
    if (slam['mode'] != 'mapping' or slam.get('map_file_name')
            or costmap['static_layer']['map_topic'] != '/map_live'
            or costmap['track_unknown_space'] is not True
            or settings['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is not False):
        raise ValueError('Prepare a new online mapping overlay with unknown travel disabled')
    # Each Jazzy behavior creates its own velocity publisher. The course BT
    # requires only Wait and Spin. Do not expose backup or drive-on-heading.
    settings['behavior_server']['ros__parameters']['behavior_plugins'] = ['spin', 'wait']
    # At 0.30 rad/s even an unobstructed half turn takes over ten seconds.
    settings['controller_server']['ros__parameters']['progress_checker']['movement_time_allowance'] = 18.0
    import tempfile
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as config:
        yaml.safe_dump(settings, config)
    return LaunchDescription([
        ExecuteProcess(cmd=['/usr/bin/python3','-B',str(Path(__file__).with_name('speed_gate.py'))],
                       output='screen'),
        include('limo_safety','safety.launch.py'),
        include('limo_mapping','mapping.launch.py'),
        # Only the Nav2 group sees this remap. Automatic bump recovery cannot send
        # reverse commands into the physical mux. The independent obstacle monitor stays active.
        GroupAction([
            SetRemap(src='/nav/recovery_cmd_vel',dst='/course/unrouted_recovery'),
            include('limo_nav2','nav2.launch.py',params_file=config.name,cmd_vel='/course/smoothed'),
        ]),
    ])
