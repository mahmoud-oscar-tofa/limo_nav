"""Navigation services for the commissioned classroom base; the supervisor owns hardware bring-up."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from pathlib import Path


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package))/'launch'/filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments=arguments.items())


def generate_launch_description():
    if not Path('/course/nav2.yaml').is_file():
        raise FileNotFoundError('Mount the prepared private course overlay at /course')
    return LaunchDescription([
        include('limo_safety','safety.launch.py'),
        include('limo_mapping','mapping.launch.py'),
        # Only the Nav2 group sees this remap. Automatic bump recovery cannot send
        # reverse commands into the physical mux. The independent obstacle monitor stays active.
        GroupAction([
            SetRemap(src='/nav/recovery_cmd_vel',dst='/course/unrouted_recovery'),
            include('limo_nav2','nav2.launch.py',params_file='/course/nav2.yaml'),
        ]),
    ])
