"""Brings up the rover (kridtbot, without active suspension), the arm's software
(robot_arm_description/arm_bringup) and the weeding mission: the arm looks ahead, the rover drives
slowly until green_spotter sees green on the arm camera, stops, and the arm runs its sweep
(see main_weeding/mission.py).

Needs both workspaces sourced, the arm's first:
  source ~/robot_arm_ws/install/setup.bash
  source ~/kridtbot_ws/install/setup.bash
  ros2 launch kridtbot main.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    fake_hardware = LaunchConfiguration('fake_hardware')
    detector = LaunchConfiguration('detector')

    kridtbot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('kridtbot'), 'launch', 'launch_kridtbot.launch.py'])),
        launch_arguments={'use_odrive': 'false'}.items(),
    )

    arm = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('robot_arm_description'), 'launch', 'arm_bringup.launch.py'])),
        launch_arguments={'fake_hardware': fake_hardware, 'detector': detector}.items(),
    )

    # Green on the arm camera = stop here and run the arm's sweep. Needs the real camera.
    green_spotter = Node(
        package='main_weeding',
        executable='green_spotter',
        name='green_spotter',
        output='screen',
        parameters=[{'min_fraction': ParameterValue(LaunchConfiguration('green_fraction'), value_type=float)}],
        remappings=[('/image', '/oak_arm/rgb/image_rect'),
                    ('/camera_info', '/oak_arm/rgb/camera_info'),
                    ('/range', '/arm/range')],
        condition=IfCondition(PythonExpression(["'", fake_hardware, "' != 'true'"])),
    )

    # The node waits by itself for odom, the arm (action + joint states) and the green spotter, so no
    # start delay is needed.
    mission = Node(
        package='main_weeding',
        executable='mission',
        name='mission',
        output='screen',
        parameters=[{
            'clear_distance': ParameterValue(LaunchConfiguration('clear_distance'), value_type=float),
            'forward_axis': LaunchConfiguration('forward_axis'),
            'approach_offset': ParameterValue(LaunchConfiguration('approach_offset'), value_type=float),
            'max_search_distance': ParameterValue(LaunchConfiguration('max_search_distance'), value_type=float),
            'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
            'search_timeout': ParameterValue(LaunchConfiguration('search_timeout'), value_type=float),
            'max_stops': ParameterValue(LaunchConfiguration('max_stops'), value_type=int),
        }],
    )

    # Live camera view with the detector's boxes, in a browser: http://<rover IP>:8080 (the URL is
    # printed at start-up). A browser rather than an rqt window, because nobody is logged in on the
    # rover PC's desktop. Shows whichever detector runs: the HSV (green) detector's overlay, or the
    # YOLO node's annotated image.
    camera_view = Node(
        package='spatial_detector',
        executable='image_stream',
        name='camera_view',
        output='screen',
        parameters=[{'port': ParameterValue(LaunchConfiguration('camera_view_port'), value_type=int)}],
        remappings=[('/image', PythonExpression([
            "'/arm/orange_tracker/detection_overlay' if '", detector, "' == 'hsv' "
            "else '/oak_arm/nn/image_annotated'"]))],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('camera_view'), "' == 'true' and '", fake_hardware, "' != 'true'"])),
    )

    return LaunchDescription([
        # 0.8: a missed plant is below the camera centre after a stop and leaves the view only after
        # ~0.63 m (half the image's 1.26 m ground length along the driving direction) plus its own size.
        DeclareLaunchArgument('clear_distance', default_value='0.8',
                              description='Distance [m] driven after a stop before green can trigger the next one'),
        # 'right': measured 2026-11-20, the floor moves left in the image when driving forward.
        DeclareLaunchArgument('forward_axis', default_value='right', choices=['up', 'down', 'left', 'right'],
                              description="Image direction that points to the rover's front (on the arm camera in the look pose)"),
        DeclareLaunchArgument('approach_offset', default_value='0.0',
                              description='Added to the computed approach distance [m]; tune if the rover stops short or long'),
        # 2 m: little room for testing (2026-11-20).
        DeclareLaunchArgument('max_search_distance', default_value='2.0',
                              description='Mission ends after driving this far [m] without spotting green'),
        # 0.1%: a small weed rosette covered 0.27% of the image from the look pose (2026-11-20).
        DeclareLaunchArgument('green_fraction', default_value='0.001',
                              description='Share of the arm camera image that must be green to stop (0.001 = 0.1%)'),
        DeclareLaunchArgument('speed', default_value='0.1',
                              description='Driving speed [m/s] while searching for green; negative drives backwards'),
        DeclareLaunchArgument('search_timeout', default_value='0.0',
                              description="Arm search timeout [s] per stop; 0 = the arm's default (20 s)"),
        DeclareLaunchArgument('max_stops', default_value='0',
                              description='Number of arm cycles before the mission ends; 0 = unlimited'),
        DeclareLaunchArgument('fake_hardware', default_value='false',
                              description='Passed to arm_bringup: fake arm instead of camera + Pi'),
        # hsv (green colour) by default: the YOLO weed network was not reliable enough (2026-11-20).
        DeclareLaunchArgument('detector', default_value='hsv', choices=['hsv', 'yolo'],
                              description='Passed to arm_bringup: perception chain (hsv = green objects, yolo = weed network)'),
        DeclareLaunchArgument('camera_view', default_value='true', choices=['true', 'false'],
                              description='Serve the camera with detection boxes at http://<rover IP>:camera_view_port'),
        DeclareLaunchArgument('camera_view_port', default_value='8080'),
        kridtbot,
        arm,
        green_spotter,
        mission,
        camera_view,
    ])
