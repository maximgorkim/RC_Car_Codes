from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def _vref_node(context):
    path_file = LaunchConfiguration('path_file').perform(context)
    if path_file:   # path_file:=/abs/yeni_pist.csv -> new track (Foxy: no node-name yaml, it would win)
        params = [{'path_file': path_file, 'speed_from_path': False}]
    else:           # default: config/path_params.yaml (old track)
        params = [PathJoinSubstitution([FindPackageShare('v_ref_gen'), 'config', 'path_params.yaml'])]
    return [Node(package='v_ref_gen', executable='v_ref_gen', name='v_ref_gen', output='screen', parameters=params)]


def generate_launch_description():

    vref_params = PathJoinSubstitution([
        FindPackageShare('v_ref_gen'),
        'config',
        'path_params.yaml'
    ])

    speed_params = PathJoinSubstitution([
        FindPackageShare('v_ref_gen'),
        'config',
        'params.yaml'
    ])

    return LaunchDescription([

        DeclareLaunchArgument('path_file', default_value='',
                              description='CSV path (absolute); empty = config/path_params.yaml'),
        OpaqueFunction(function=_vref_node),

        Node(
            package='v_ref_gen',
            executable='desired_speed_pub',
            name='desired_speed_pub',
            output='screen',
            parameters=[speed_params],
        )
    ])
