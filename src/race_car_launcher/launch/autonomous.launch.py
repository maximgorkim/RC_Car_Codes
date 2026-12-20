from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    vref_dir = get_package_share_directory('v_ref_gen')
    pf_dir = get_package_share_directory('particle_filter')
    controller_dir = get_package_share_directory('race_car_controller')
    lattice_dir = get_package_share_directory('lattice_planner_pkg')


    ld = LaunchDescription([
        DeclareLaunchArgument('path_file', default_value='',
                              description='new track CSV (absolute path); empty = old track (path_params.yaml)'),
        # -------------------------
        # CLASSIC CONTROLLER
        # -------------------------
    #    IncludeLaunchDescription(
    #        PythonLaunchDescriptionSource(
    #            os.path.join(controller_dir, 'launch', 'launcher.launch.py')
    #        )
    #    ),

        # -------------------------
        # V REF + PATH + SPEED
        # -------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(vref_dir, 'launch', 'path_pub_desired_speed_pub.launch.py')
            ),
            launch_arguments={'path_file': LaunchConfiguration('path_file')}.items()
        ),

        # # -------------------------
        # # LOCALIZATION (PF)
        # # -------------------------
        # IncludeLaunchDescription(
        #    PythonLaunchDescriptionSource(
        #        os.path.join(pf_dir, 'launch', 'localize_launch.py')
        #    )
        # ),

        # -------------------------
        # OBSTACLE AVOIDANCE (LATTICE)
        # scan_to_grid + mission_planner + lattice_planner
        # -------------------------
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lattice_dir, 'launch', 'lattice_planner.launch.py')
            )
        ),
    ])
    return ld
