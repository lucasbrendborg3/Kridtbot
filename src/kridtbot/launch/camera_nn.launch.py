"""OAK-D S2 camera with the weed detector running on the camera.

  ros2 launch kridtbot camera_nn.launch.py

Detections (with XYZ from stereo depth): /oak/nn/spatial_detections
Frame the network saw:                    /oak/nn/passthrough/image_raw
Model and thresholds: config/camera_nn.yaml and config/nn/weeds_yolo11n.json; the blob goes in
models/ (see models/README.md).

This is the OAK-D S2 the arm uses (robot_arm_ws arm_bringup.launch.py, camera name oak_arm). It is a
standalone test of the detector: don't run it while arm_bringup has the camera.
"""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def check_blob(context, *args, **kwargs):
    """Stop with a clear message if the model blob is missing; the driver itself just crashes."""
    config = os.path.join(get_package_share_directory('kridtbot'), 'config', 'nn', 'weeds_yolo11n.json')
    with open(config) as f:
        blob = json.load(f)['model']['model_name']
    if not os.path.isfile(blob):
        raise RuntimeError(f'Weed detector blob not found: {blob}. See src/kridtbot/models/README.md '
                           'for how to make it, then rebuild kridtbot.')
    return []


def generate_launch_description():
    kridtbot = get_package_share_directory('kridtbot')
    depthai = get_package_share_directory('depthai_ros_driver')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(depthai, 'launch', 'camera.launch.py')),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            # depthai_descriptions has no OAK-D S2 model; the OAK-D has the same stereo layout
            'camera_model': 'OAK-D',
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(kridtbot, 'config', 'camera_nn.yaml'),
                              description='depthai_ros_driver parameters (model, NN type)'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        OpaqueFunction(function=check_blob),
        camera,
    ])
