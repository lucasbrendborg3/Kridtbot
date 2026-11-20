# kridtbot ROS 2 workspace

Software for **kridtbot**, a four-wheeled weeding rover with an active (height-adjustable) suspension
and a 5-DOF weeding arm. ROS 2 **Jazzy**, built with colcon. This machine (`gunnar-MP200`, 192.168.1.101)
is the rover's on-board computer: the CAN interfaces are real hardware, so launching things moves motors.

## Build and run

```bash
source /opt/ros/jazzy/setup.bash
cd ~/kridtbot_ws && colcon build --symlink-install --packages-select <pkg>   # build only what you changed
source install/setup.bash
ros2 launch kridtbot launch_kridtbot.launch.py use_odrive:=true          # rover with suspension
```

Full weeding run (rover + arm + mission), arm workspace sourced **first**:

```bash
source ~/robot_arm_ws/install/setup.bash
source ~/kridtbot_ws/install/setup.bash
ros2 launch kridtbot main.launch.py max_stops:=1      # drop max_stops to run until 2 m without green
```

Before launching `main.launch.py`: joystick connected (`/dev/input/js0`), arm OAK-D on USB (`lsusb | grep 03e7`),
`can_l` / `can_r` up, and the Pi's arm launch running on ROS_DOMAIN_ID 42 (`/arm/joint_states` and `/arm/range`
visible). Without the Pi the mission waits forever for `/arm/remove_weed`. It launches the rover with
`use_odrive:=false` (no suspension, no calibration needed). Holding the joystick's enable button overrides
the mission's driving; Ctrl+C stops everything.

Camera view while it runs: `http://192.168.1.101:8080` in a browser (nobody is logged in on this PC's desktop, so
an rqt window would have nowhere to show).

## Packages in `src/`

Own code (edit freely):
- **kridtbot**: robot description, launch files, controller config, helper nodes and scripts. The main package.
- **main_weeding**: the weeding mission (`mission`) and its green trigger (`green_spotter`). See "Weeding mission" below.
- **suspension_controller**: ros2_control controller plugin that levels the chassis from the IMU (PID/LQR/IK modes, `control_mode` in `controller_manager.yaml`). Upstream: nich1157/suspension_controller (teammate).
- **bno055_hardware_interface**: ros2_control hardware plugin for the BNO055 IMU.
- **linear_actuator_calibration**: older Python calibration sequence; superseded by `kridtbot/scripts/calibrate_suspension.py`.

Third-party, but locally modified (the commit "Kridtbot changes to third-party drivers" shows the diff against upstream):
- **ros_odrive**: ODrive CAN driver. `odrive_ros2_control/src/odrive_hardware_interface.cpp` is heavily modified (see Suspension below).
- **myactuator_rmd**, **myactuator_rmd_ros**: drivers and ros2_control hardware for the MyActuator RMD wheel motors. `myactuator_rmd_hardware_interface.cpp` catches failed CAN cycles (instead of crashing the controller manager) and, since 2026-11-20, only counts short failures (< 10 cycles in a row, e.g. `Could not read CAN frame: Resource temporarily unavailable`, which happen every few seconds on a healthy bus) and summarises them once a minute; 10+ in a row still warn at once.

Third-party, unmodified sensor / SLAM stack: `livox_ros_driver2` + `Livox-SDK2` (Livox MID-360 lidar), `lidarslam_ros2`, `pointcloud_to_laserscan`, `ros-imu-bno055`, `topic_tools`.

## kridtbot package layout

- `description/robot.urdf.xacro`: entry point. Includes `robot_core.xacro` (links/joints), sensors, and the ros2_control xacros below. Xacro args: `use_sim_system`, `active_suspension`, `use_odrive`, `mock_left_wheels`, `mock_right_wheels`.
- `description/ros2_control_myactuator.xacro`: the four wheels. `mock:=true` swaps a side for `mock_components/GenericSystem`.
- `description/ros2_control_odrive.xacro`: the four suspension legs (only when `use_odrive:=true`).
- `description/ros2_control_gz.xacro`: Gazebo version.
- `config/controller_manager.yaml`: all controllers (80 Hz).
- `launch/launch_kridtbot.launch.py`: main rover bring-up (robot_state_publisher via `rsp.launch.py`, ros2_control_node, spawners, joystick, twist_mux, twist_stamper). `use_mec_or_diff` is hard-coded to `'diff'` at the top.
- `launch/main.launch.py`: rover (`use_odrive:=false`) + arm (`robot_arm_description/arm_bringup.launch.py`) + `green_spotter` + `mission` + the browser camera view (`spatial_detector/image_stream`, `camera_view:=true`, port 8080). Its launch arguments set the mission defaults (table below).
- `nodes/`: C++ helper nodes. `linear_position_pub` (joystick height/tilt), `SwitchController` (L1 toggles joystick height control vs. suspension_controller).
- `scripts/calibrate_suspension.py`: installed as `ros2 run kridtbot calibrate_suspension`.
- `launch/camera_nn.launch.py` + `config/camera_nn.yaml`: standalone test of the YOLO weed network running **on** the OAK-D (640 blob, ~1.5 detections/s; see "Weed network" below). Not used by the mission. The blob goes in `models/` (see `models/README.md`); `config/nn/weeds_yolo11n.json.in` gets its absolute path from CMake, because depthai_ros_driver only takes it from the JSON (`"zoo": "path"`).
- `launch discarded/`: old launch files, not installed or used.

## Hardware

| Part | Bus | Details |
| --- | --- | --- |
| Wheels | `can_l`, `can_r` | MyActuator RMD. Right front ID 5, right rear 7 on `can_r`. Left front 4, left rear 6 on `can_l` (direction -1). |
| Suspension legs | `can_odrive` | ODrive, CANSimple. Node 0 left_front, 1 left_rear, 2 right_rear, 3 right_front `_linear`. Ball screw 5 mm per motor turn. |
| IMU | | BNO055, published on `/imu_sensor_broadcaster/imu`. |
| Lidar | Ethernet | Livox MID-360. |
| Arm | Pi (network, ROS_DOMAIN_ID 42) | 5 joints + gripper, run by a Raspberry Pi (namespace `/arm`). ToF distance sensor next to the camera on `/arm/range`. |
| Arm camera | USB | OAK-D S2, MXID 19443010B186F81200, driver name `oak_arm` (topics `/oak_arm/...`). Pinned by MXID in robot_arm_ws `camera_yolo8s.yaml`. |

## Driving

- `diff_cont` (DiffDriveController) drives the wheels. `mecanum_drive_controller` is configured but unused.
- Velocity goes through twist_mux: `/cmd_vel_joy` (joystick, priority 100) beats `/cmd_vel` (navigation and mission, priority 10). Then twist_stamper feeds `/diff_cont/cmd_vel`.
- Joystick (`config/joy_params.yaml`): enable button 6, turbo 7. Driving requires holding enable.
- Odometry may under-read: on 2026-11-20, 0.121 m of `/diff_cont/odom` moved the floor 0.137 m in the arm camera (~12%). Not yet checked with a tape measure (wheel radius in the controller config?).

## Weeding mission (main_weeding, status 2026-11-20)

Sequence (`mission.py`, states in brackets):
1. [LOOK] Arm to the look pose: TCP target on `/arm/desired_tcp_pose_euler` (live_ik_streamer does the IK, as for the task controller's scan pose), arrival checked with robot_arm_control's forward kinematics on `/arm/joint_states` (1 cm, 15 s timeout). The task controller publishes nothing while idle, so they never fight.
2. [SEARCHING] Drive at `speed` until `/green_spotted` is true for `spot_frames` (3) frames in a row.
3. [ENTERING] Keep driving until the plant's box is `edge_margin` (5% of the image) clear of the image's leading edge, so it isn't cut off (`enter_max` 0.6 m, then measure anyway).
4. [MEASURING] Stop, wait `measure_settle` (0.5 s), average the plant's forward offset over `measure_samples` (10) new frames.
5. [APPROACH] Drive that distance (+ `approach_offset`, capped at `approach_max` 0.9 m): the camera ends up above the plant.
6. [SETTLING, ARM_BUSY] Settle 1 s, call `/arm/remove_weed` (the arm's sweep + pick). Zero velocity is published throughout.
7. Back to 1. Green is ignored until `clear_distance` after the stop, or a missed plant (still below the camera) would re-trigger forever.

Ends (rover stopped) after `max_stops`, after `max_search_distance` without green, if the look pose isn't reached, on ARM_FAULT, or if the arm rejects goals 3 times. At the end the arm is left where the last cycle put it (the scan pose); there is no home/rest pose yet.

`green_spotter.py`: HSV threshold on `/oak_arm/rgb/image_rect`, downscaled to 320 px. Publishes `/green_spotted` (Bool), `/green_fraction` (Float32, for tuning) and, while green is seen, `/green_target` (Float32MultiArray for the largest patch: `[right_m, down_m, ground_m, left, top, right, bottom]` = centre offset from below the image centre in metres on the ground, the height used, and its box as 0..1 fractions; one message so position and box come from the same frame). Ground height = ToF `/arm/range` (agrees with the camera depth: 0.964 vs 0.955 m), else the `ground_distance` parameter.

Geometry, measured 2026-11-20:
- From the look pose the camera is ~0.96 m above the floor and sees ~1.26 m (driving direction) x 0.71 m of ground, so a plant is spotted up to ~0.63 m ahead.
- `forward_axis` = `right`: driving forward, the floor and a plant move **left** in the image (logged run: plant right +0.58 m -> +0.43 m over 0.12 m, its up/down offset unchanged). The first guess `up` (from the gripper showing at the image top) made the mission drive the plant's sideways offset (0.12 m) instead of the forward one (0.58 m).
- The rover's frame shows at the image's left edge; the gripper at its top.
- Plants raised above the floor (soil in a tray, ~10 cm) read ~12% too far, because offsets are computed for the ToF/floor height.
- The look pose (0.5, 0, 0.10) in the arm base frame is the middle of the task controller's sweep arc (radius 0.5 m, -30..+30 deg, z 0.10), so the arm reaches it (IK in limits: joints 0, 0.227, -1.316, 0, -1.598) and what's seen there is inside the sweep.

HSV range (the same in `green_spotter` and robot_arm_ws `orange_detections`): H 30-85, S >= 50, V >= 40. Measured on small weeds in a tray indoors: leaves H 27-44, S 126-255, V 25-96 (median 63, dark). The older range 35-85 / 100 / 100 caught 0% of them. The orange arm parts and the blue floor tape stay outside. A rosette of a few cm covered 0.27% of the image, hence the 0.1% trigger (`green_fraction` launch arg); specks ~0.02%.

`main.launch.py` arguments: `speed` 0.1, `clear_distance` 0.8, `max_search_distance` 2.0, `forward_axis` right, `approach_offset` 0, `green_fraction` 0.001, `search_timeout` 0 (arm default 20 s), `max_stops` 0 (unlimited), `detector` hsv, `camera_view` true, `camera_view_port` 8080, `fake_hardware` false. Other mission settings (`edge_margin`, `measure_samples`, `look_x/y/z`, ...) are node parameters only.

Testing without motors (dry run): use an isolated domain so nothing reaches the Pi or the wheels, e.g. `ROS_DOMAIN_ID=77`, `ros2 launch robot_arm_description arm_bringup.launch.py fake_hardware:=true` (fake_arm stands in for the Pi and camera and the real task controller runs), plus a small script that integrates `/cmd_vel` into `/diff_cont/odom` and publishes `/green_spotted` / `/green_target` for fake plants, then `ros2 run main_weeding mission`. `main.launch.py fake_hardware:=true` alone does not work for the mission: there is no camera, so `green_spotter` isn't started and the mission waits forever.

## The arm (robot_arm_ws)

`~/robot_arm_ws` is a separate git repo, mostly Benjamin-Hedeby's (no CLAUDE.md there): **tell him before pushing** changes to it. `main.launch.py` includes its `robot_arm_description/arm_bringup.launch.py`, which starts the OAK-D driver, the detector chain, the task controller (`/arm/remove_weed` action, `task_controllerV2.py`) and `live_ik_streamer`.

- `detector:=hsv` (default): `orange_detections` (despite the name it filters **green**) -> `detections_republish_orange` -> `/arm/weed_location_cam_frame`. x/y from the camera, z = ToF - 0.019 m, +-0.3 m x/y outlier filter. Overlay image `/arm/orange_tracker/detection_overlay` (what the camera view shows).
- `detector:=yolo`: the weed network on this PC (`spatial_detector/yolo_detector.py`) -> `detections_republish` -> same topic. Not reliable enough in practice (2026-11-20), kept as an option; see "Weed network".
- The task controller has no home pose: every cycle ends at the scan pose (sweep start, radius 0.5 m at -30 deg, z 0.10), also after NO_WEED_FOUND.

Uncommitted changes there (2026-11-20):
- `orange_detections.py`: HSV range as ROS parameters with the measured defaults (above); depth = median over the box's middle half instead of the single centre pixel (often no depth on thin leaves); depth-1 image subscriptions.
- `spatial_detector`: new `yolo_detector.py` and `image_stream.py` (MJPEG browser view, stdlib only); `spatial_overlay` accepts a non-numeric class_id.
- `detections_republish.py` (YOLO chain): same z/offset/outlier rules as the HSV chain.
- `arm_bringup.launch.py`: `detector:=yolo` runs the host YOLO node (venv interpreter via `prefix`, `yolo_python` arg); `camera_yolo8s.yaml`: the on-camera `nn:` block commented out (`i_nn_type` was already `none`).
- `robot_arm_description/models/weeds_yolo11n_832_openvino_model/` (11 MB), installed with the package.

## Weed network (YOLO11n, shelved 2026-11-20)

Trained on Kaggle at 832 px, 47 OPPD species (all weeds). Not used by default any more: not reliable enough on the real plants. Still runnable with `detector:=yolo` (published as one class `weed`, class-agnostic NMS).

Files outside the repos: `~/results_kaggle/` (training run; stopped at epoch 78/150 while still improving, mAP50 0.644, mAP50-95 0.451; resuming from `last.pt` may help), `~/results_blob_832/` and `~/results_blob_640/` (on-camera blobs), `~/results_openvino/` (OpenVINO exports for this PC and `bench.py`).

Findings worth keeping:
- On the camera (RVC2): the 832 blob crashes (`'softMaxNClasses' 'CMX memory is not enough!'`, also with 8 or 10 shaves); the 640 blob runs at only ~1.5 detections/s. depthai-ros 2.12.2 takes the blob path only from the JSON, and inputs over 640 need `nn.i_disable_resize: true`, the preview at the network size and `rgb.i_set_isp_scale: false`.
- On this PC (i9-11900H, CPU only for OpenVINO), Ultralytics pipeline at 832: ~40 FPS with one camera, ~19 per camera with two. The node runs at its 10/s cap.
- `~/kridtbot_ws/.venv` (git- and colcon-ignored, `--system-site-packages`) holds torch, ultralytics, openvino, pinned to `numpy<2` + `opencv-python<4.11`: numpy 2 broke ROS `cv_bridge` (`KeyError: 16`). Don't let a `pip install` upgrade numpy again.
- `src/kridtbot/models/weeds_yolo11n_640_openvino_2022.1_5shave.blob` is committed; `config/camera_nn.yaml` still says "~6 detections/s" (that was the YOLOv8s stand-in; this model does ~1.5/s).

## Conventions and gotchas

- `robot_description` is passed as a plain string (`ParameterValue(..., value_type=str)`), because a `: ` in the URDF breaks YAML parsing.
- `suspension_controller` crashes the controller manager if its joints are missing, so it is only spawned when the ODrives are present.
- Subscribe to the camera images (`/oak_arm/rgb/image_rect`, `/oak_arm/stereo/image_raw`, annotated images) with **RELIABLE** QoS, depth 1-2. With best effort (sensor_data), a 1280x720 image loses a UDP fragment and is dropped whole: a stream got 0.4 of 10 frames/s. The OAK driver publishes reliable.
- Never write a find-pkg-share substitution in a comment of a depthai params file: it is evaluated there too.
- robot_arm_ws: `robot_arm_interfaces` is built **without** `--symlink-install`; a full `colcon build --symlink-install` there fails on it (`existing path cannot be removed: Is a directory`). Build it alone without the flag, the rest with `--packages-skip robot_arm_interfaces`, or delete its `build/` and `install/` folders first.
- `pkill -f <pattern>` also matches the shell running it when the pattern appears in the same command line; use a bracket pattern (`pkill -f "[y]olo_detector --ros"`) or a separate command.
- Comments in this workspace explain *why* (measured torques, observed failures). Keep that style when editing.
- The whole workspace is one git repo (`~/kridtbot_ws`, GitHub lucasbrendborg3/Kridtbot, public). Third-party packages are vendored as plain folders. Their upstream commits are in `THIRD_PARTY.md`. Keep that table up to date when a driver is updated from upstream.
- Old SLAM maps are only in git history, under the tag `maps-archive`.

## Open points (2026-11-20)

1. Test the mission with `forward_axis` right on the real rover: the camera should end up above the plant and the sweep should find it.
2. Check the odometry distance with a tape measure (~12% short?).
3. Confirm the look pose really looks in front of the rover; set `look_x` / `look_y` if not.
4. Arm home/rest pose at the end of a mission (none exists; needs the joint values of the folded pose and a decision: only at the end, or also before each drive).
5. Everything is committed locally (2026-11-20), **not pushed**: kridtbot on branch `weeding-mission` (merge into `main` when tested), robot_arm_ws on `action-server` (two commits, authored lucasbrendborg3; tell Benjamin before pushing). The task controller's CSV logs (`weed_locations_base_frame_*.csv`) were left out.
6. Second (look-ahead) OAK-D: not connected yet. Pin each camera by MXID (`camera.i_mx_id`) once it is.

Other loose ends: `~/ros_ws_git_backup/` (old package .git dirs and a copy of the maps, about 650 MB) can be deleted once the GitHub repo is confirmed good.
