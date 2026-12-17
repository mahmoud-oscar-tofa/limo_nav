"""YOLO26 detection: ros2 launch object_detection detection.launch.py [model:=yolo26s.onnx] [use_sim_time:=true]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='yolo26n-seg.onnx',
                              description='file in $LIMO_MODELS, or a path (.onnx, .pt or .engine)'),
        DeclareLaunchArgument('conf', default_value='0.4'),
        DeclareLaunchArgument('target_conf', default_value='0.25',
                              description='threshold for the class a mission looks for'),
        DeclareLaunchArgument('threads', default_value='4', description='CPU threads for onnxruntime'),
        DeclareLaunchArgument('imgsz', default_value='416'),
        DeclareLaunchArgument('max_rate', default_value='10.0'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='object_detection', executable='object_detection', output='screen',
             prefix='nice -n 5',        # SLAM and Nav2 go first
             parameters=[{'model_path': arg('model'),
                          'conf': ParameterValue(arg('conf'), value_type=float),
                          'target_conf': ParameterValue(arg('target_conf'), value_type=float),
                          'threads': ParameterValue(arg('threads'), value_type=int),
                          'imgsz': ParameterValue(arg('imgsz'), value_type=int),
                          'max_rate': ParameterValue(arg('max_rate'), value_type=float),
                          'use_sim_time': ParameterValue(arg('use_sim_time'), value_type=bool)}]),
    ])
