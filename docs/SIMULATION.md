# Simulation: ABB IRB 1100 workcell in RViz2 and Gazebo

Status: **v0.1, runs in RViz2 and Gazebo (WSL, ROS 2 Jazzy).**
PDF copy (older, still shows the removed camera stand): [`SIMULATION.pdf`](SIMULATION.pdf). Package: [`simulation/irb1100_vision`](../simulation/irb1100_vision) (ROS 2 Jazzy, Gazebo Harmonic).
Purpose: show the robot, the table and the wrist camera, so the camera view can be checked before the real setup is built.

## 1. What is in the scene

| Item | Source | Notes |
|---|---|---|
| Table | measured by the team | `cell:=plan`: the real 120 x 96 cm table, robot in the centre ([`table/`](table/README.md)). `cell:=sim` (default): the older 1.1 m x 1.1 m test table. **Top height 0.75 m is an assumption.** |
| Robot ABB IRB 1100-4/0.58, OmniCore | ABB official CAD (STEP, rev04), downloaded from [ABB's IRB 1100 page](https://new.abb.com/products/robotics/nl/onze-robots/articulated-robots/irb-1100); credit: ABB | Base at (0.20, 0.00) on the table. Link shapes, joint axes and joint positions come from the CAD. |
| Gripper Zimmer LWR50L-23-00006-A | Zimmer CAD (STEP) + datasheet | Looks: the real CAD mesh. Collision and mass: simple shapes from the datasheet. Jaws move 0 to 10 mm each (`gripper_controller`); closing on a box attaches it. |
| Cam 3 (wrist) | designed here (`zed_wrist/`) | ZED Mini on the 3D-printed wrist mount, about 80 mm beside the gripper axis. Tilted 25 deg towards the gripper (the printed wedge, default) so it sees the box between the 80 mm fingers; `cam_tilt:=0` = parallel to the gripper. The only camera: view cone in RViz2, stereo pictures in Gazebo. |
| Pallet | assumed 300 x 200 x 20 mm | |
| Boxes | 25 mm cubes, 20 g | red and blue beside the pallet, green further back. Their poses are published on `/sim/box_*/pose`. |
| Checkerboard | 9 x 6 squares of 20 mm | parked on the table; `handeye_calib.py` moves it onto the pallet. |
| ArUco square (`cell:=sim` only) | 18 x 18 cm, 5 markers (IDs 0-4, DICT_4X4_50, 40 / 45 mm), older test setup; the real cell uses the 9 cm start sheet with 4 markers (IDs 0-3, 36 mm) | lies on the pallet (visual only, boxes go through it); `aruco_locate.py` finds the camera from it. Same layout as `docs/print/aruco_square18.pdf`. |
| ArUco check markers | IDs 5-8, 100 mm | fixed on the table at (-0.22, +-0.36) and (0.36, +-0.36), all within reach; `config/aruco_corners.yaml` |

Not modelled: OmniCore E10 controller box, the 3D-printed gripper adapter, gripper fingers, cables.

![gripper](img/sim_gripper_views.png)
![gripper on arm](img/sim_gripper_on_arm.png)

## 2. Robot model

- Six revolute joints with the ABB IRB 1100 axis limits (axis 1 +-230 deg, 2 -115..113, 3 -205..55, 4 +-230, 5 -125..120, 6 +-400).
- Zero pose: upper arm vertical, forearm horizontal. Flange at x = 0.364 m, z = 0.617 m from axis 1 (matches ABB's spec).
- Tool point (TCP): the jaw end face, 0.1275 m from the gripper mating face and 0.1428 m from the robot flange (the LWR50F head adds 15.3 mm, matching WP1's tooldata). Add the finger length for the fingertip.
- Jaws open along the tool Y axis (left-right at the zero pose).
- **Estimated, not from ABB:** link masses and inertia (21.1 kg total), torque limits, positive rotation directions (ABB convention, check on the real robot).

## 3. Cameras

| Camera | Topics (Gazebo) | Frame |
|---|---|---|
| Wrist ZED Mini (cam3) | `/cam3/left/image_raw`, `/cam3/right/image_raw` (+ `camera_info`), depth `/cam3/depth/image_raw`, point cloud `/cam3/points` | `cam3_left_optical_frame`, `cam3_right_optical_frame`, cloud in `cam3_left_cloud_frame` |

Camera stand with Cam 1 and Cam 2 removed on 22 Nov 2026 (still in the git history). Gazebo picture of the left eye, gripper over the pallet:

![cam3](img/sim_cam3_wrist_view.png)

## 4. How to run (WSL Ubuntu 24.04, ROS 2 Jazzy)

```bash
sudo apt install -y ros-jazzy-rviz2 ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui python3-colcon-common-extensions
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
cp -r <repo>/simulation/irb1100_vision .
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --packages-select irb1100_vision && source install/setup.bash

ros2 launch irb1100_vision display.launch.py     # RViz2 + joint sliders
```

Gazebo (extra packages `ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-control ros-jazzy-ros2-controllers`):

```bash
ros2 launch irb1100_vision gazebo.launch.py
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
 "{joint_names: [joint_1,joint_2,joint_3,joint_4,joint_5,joint_6], points: [{positions: [0.0,0.4,0.3,0.0,0.6,0.0], time_from_start: {sec: 4}}]}"
```

## 5. Known limits and open items

- Gazebo launch is untested on a real install; camera rendering in WSL may need `wsl --update`.
- Real table height, pallet position, cam 1 model, base variant (STD vs BTM) and robot variant (0.58 assumed) still need confirming.
- No inverse kinematics or motion planning (MoveIt not set up). Joints are commanded directly.
- Gripping is a Gazebo joint that snaps the box on; grip force and slipping are not simulated.
- No connection to the OmniCore controller; this is a visual and kinematic model only.

## 6. Where things are

| What | File |
|---|---|
| Whole scene, table, pallet, camera positions | `simulation/irb1100_vision/urdf/workcell.urdf.xacro` |
| Arm (CAD meshes, joints, limits) | `.../urdf/irb1100.xacro` |
| Gripper | `.../urdf/zimmer_lwr50l.xacro` |
| Cameras | `.../urdf/cameras.xacro` |
| Launch files | `.../launch/display.launch.py`, `gazebo.launch.py` |
