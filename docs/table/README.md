# Real cell table (120 × 96 cm)

The table the IRB 1100 stands on, as measured in Dec 2026. The robot is in the centre and faces the front 120 cm edge (our side). Fixed on it: the start sheet (calibration) and the touch pin (TCP touch test). Pallet and conveyor are not fixed; the robot finds them in the scan.

- 3D model: [`table_120x96.stl`](table_120x96.stl) (GitHub shows it in 3D; mm, origin = table centre on the floor). Made by [`make_table.py`](make_table.py).
- In the simulation: `ros2 launch irb1100_vision gazebo.launch.py cell:=plan` (add `pin:=true` for the spike finger of the TCP test).

| Top view with the robot's reach | Gazebo (top) | Gazebo (view) |
|---|---|---|
| ![reach](table_reach.png) | ![top](gazebo_top.png) | ![view](gazebo_view.png) |

## Numbers

| | |
|---|---|
| Table size | 120 × 96 cm, area 1.152 m² |
| Table height | 75 cm in the simulation; measure the real one |
| Robot centre | 60 cm from left and right, 48 cm from front and back |
| Robot centre to each corner | 76.8 cm, outside the 58 cm reach |
| Table area within reach | 84 % (0.968 m²) |
| Start sheet | 9 × 9 cm, centre 30 cm in front of the robot, paper edge 13.5 cm from the front, centred left-right |
| Touch pin | Ø2 cm, 16 cm cylinder + 4 cm sharp cone (tip 20 cm above the table); 20 cm from the left edge, centred front-back; 40 cm from the robot centre, 50 cm from the sheet centre |
| Gripper spike (touch test) | printed spike finger on the finger A jaw, finger B off, jaws fully closed: tip on the gripper axis at finger-tip height (80 mm below the jaw tips) |
| Touch test reach | spike to spike works straight down and tilted 30° from all four sides; from the outer side joint 5 needs 115°, past the camera-box clearance (about 100°), so use down + robot side, back and front. Check: `scripts/check_touch_reach.py` |

### Distance to each edge (cm, straight across; bold = closest edge)

| From | front edge | back edge | left edge | right edge |
|---|---|---|---|---|
| Robot centre | **48** | **48** | 60 | 60 |
| Touch pin | 48 | 48 | **20** | 100 |
| Start sheet centre | **18** | 78 | 60 | 60 |

For gluing the paper: its edge is 13.5 cm from the front and 55.5 cm from the left and the right. The drawing measures the pin to the back edge and the sheet to the right edge (same numbers as front and left) so no line crosses another object.

Touch pin lines go to the pin's centre (Ø2 cm, so its side is 1 cm closer).

### ArUco marker centres on the start sheet (cm)

| Marker (3.6 cm) | from left edge | from front edge | robot x (forward) | robot y (to our right) |
|---|---|---|---|---|
| ID 0 | 57.6 | 20.4 | 27.6 | -2.4 |
| ID 1 | 62.4 | 20.4 | 27.6 | +2.4 |
| ID 2 | 57.6 | 15.6 | 32.4 | -2.4 |
| ID 3 | 62.4 | 15.6 | 32.4 | +2.4 |

Marker centres are 4.8 cm apart. Robot x/y are from the robot centre, x towards the front edge.

Between the fixed objects: robot centre to start sheet 30 cm, robot centre to touch pin 40 cm, touch pin to start sheet 50 cm.

The 58 cm is the IRB 1100-4/0.58's maximum reach (wrist centre). Close to the table surface and with the gripper pointing down the usable radius is smaller, so keep the pallet and conveyor well inside the green circle. Gluing positions in cm: [`../aruco_placement_cm.png`](../aruco_placement_cm.png).
