# ZED Mini wrist mount (3D printed)

Holds the ZED Mini camera on the Zimmer LWR50L-23-00006-A gripper. It clamps onto the gripper itself:
the upper ring locks into the two side slots of the gripper head, the lower ring keys into the two sensor slots of the body,
and a collar joins both rings. The wedge on the collar carries the camera box. The files are printed at `TILT_DEG = 25`, the same
as the simulation (`cam_tilt:=25`): the camera is turned towards the gripper axis so it sees the box between the 80 mm fingers.
The box has an open bottom without lips, so the camera slides in from below; two M3 set screws in bosses on the outer wall hold it.
For another angle change `TILT_DEG` in `zed_wrist_parts.py`, run it, and reprint the wedge (0 = a flat 5 mm spacer, camera straight).

What the camera sees at 25 deg (ZED Mini sees about +-30 deg in this direction): jaw tips 15 deg off the lens axis, the tips of the
80 mm fingers on the lens axis (189 mm away), a box 30 cm below the jaws 14 deg off. So the fingers are always in the lower half of the
picture: put scan and calibration targets in the upper half.

![exploded view](drawings/exploded_assembly.png)

In the simulation (RViz2) the mount and the camera sit on the real gripper model as Cam 3, with its view cone (purple):

![Cam 3 in RViz2](drawings/rviz_cam3_on_gripper.png)

Wrist clearance (simulation, gripper mounted straight on the flange, measured with the straight camera; not rechecked for the 25 deg box): the camera box stays clear of the forearm for
joint_5 between about -90 and +100 deg at any joint_6 angle. Past that it can touch the forearm at some joint_6 angles
(the bare gripper alone is clear to about +-110 deg). The real LWR50F head moves everything further out, so the real limit is a bit wider.

## Parts

| Part | Files | Print orientation | Support |
|---|---|---|---|
| Upper ring half A | `upper_ring_half_A.stl/.step` | tongue side down | built-in break-away block under the lap tab (0.2 mm gap, needs 0.2 mm layers) |
| Upper ring half B | `upper_ring_half_B.stl/.step` | tongue side down | none |
| Lower ring half A | `lower_ring_half_A.stl/.step` | flat end down | none |
| Lower ring half B | `lower_ring_half_B.stl/.step` | flat end down | none |
| Collar | `collar.stl/.step` | on a large flat side | none |
| Tilt wedge (25 deg) | `tilt_wedge.stl/.step` | collar side down | none |
| ZED box (open bottom, no lips, 2 set-screw bosses) | `zed_box.stl/.step` | upside down, top on the bed | none |
| Finger A and B (80 mm) | `finger_A/B.stl/.step` | on its side | none |
| Spike finger (TCP test) | `spike_finger.stl/.step` | on its side | a little under the spike |

The STL files are already laid flat for the slicer. The STEP files are in the assembled position (gripper coordinates, Y = gripper axis).
`gripper_with_zed_wrist_parts.step` is the whole assembly: Zimmer gripper, the seven parts and a ZED Mini outline. Open it in Fusion to see the fit.
`plate_all_parts.3mf` has all seven on one 220 x 220 mm bed as separate objects. Print the two upper ring halves first and check the fit
in the head slots before printing the rest.

## Printed material

First print of the mount parts on one plate: 3 h 2 min, 79 g of filament.

![Printed mount parts on the print bed](printed_material.jpg)

## Screws and inserts (all M3, no nuts, nothing longer than 12 mm)

| Joint | Screw | Qty | Into |
|---|---|---|---|
| Ring ear joints | M3 x 12 | 3 | brass insert in half A |
| Upper ring lap joint | M3 x 12 | 2 | the plastic (pilot hole) |
| Collar to upper ring (counterbored, heads sit under the box) | M3 x 8 | 2 | brass insert in the ring boss |
| Collar to lower ring | M3 x 10 | 2 | brass insert in the ring boss |
| Wedge to collar (counterbored, heads sit under the box) | M3 x 6 | 2 | the plastic (pilot hole) |
| Box to wedge, from inside the box | M3 x 8 countersunk | 2 | the plastic (pilot hole) |
| Camera set screws (press on the camera's side, tighten gently) | M3 x 10 set screw, plastic tip or a printed pad | 2 | brass insert in the box boss |
| Fingers to jaws | M4 x 12 (the jaws are threaded M4), plus the Ø3 dowel | 4 | the jaw |

Total: 5 x M3x12, 2 x M3x10, 2 x M3x8, 2 x M3x6, 2 x M3x8 countersunk, 2 x M3x10 set screws, 4 x M4x12, and 9 melt-in M3 x 5.7
brass inserts (Ruthex style, 3 in the ear joints, 4 in the ring bosses for the collar, 2 in the box bosses).

Holes: 3.4 mm = clearance, 2.5 mm = pilot for an M3 screw cut into the plastic, 4.0 mm x 6.5 deep = insert
(check the hole size on your insert's data sheet; change `M3_INSERT` in `zed_wrist_parts.py` if it differs).
Melt the inserts in with a soldering iron and an insert tip before assembly: the ear inserts go in from the
joint face of half A, the boss inserts from the face the collar sits on. The lap joint and the wedge stay on
pilot holes because the plastic there is too thin around a 4 mm insert hole.

## Assembly

1. Upper ring: half A from the camera side, half B from the other side, tongues into the head slots. Ear screw, then the two lap screws.
2. Lower ring: both halves around the body, keys in the sensor slots, then the two ear screws.
3. Collar onto both ring bosses.
4. Wedge onto the collar, thin edge down (towards the jaws), two screws in its counterbores.
5. Box onto the wedge (screws from inside the box).
6. Camera in from below, then the two set screws through the box bosses, just snug (2.5 mm side play).
7. Fingers onto the jaws: each sits on the jaw's outer face over its two Ø7 bosses, 2 x M4 through the counterbores, dowel in the middle hole.

## Blueprints

First-angle projection (ISO E / DIN), one scale per sheet, all mm.

| | |
|---|---|
| ![upper ring A](blueprints/upper_ring_half_A.png) | ![upper ring B](blueprints/upper_ring_half_B.png) |
| ![lower ring A](blueprints/lower_ring_half_A.png) | ![lower ring B](blueprints/lower_ring_half_B.png) |
| ![collar](blueprints/collar.png) | ![tilt wedge](blueprints/tilt_wedge.png) |
| ![ZED box](blueprints/zed_box.png) | |

## Fingers and spike finger

`fingers.py` builds both from the gripper CAD and checks them against it.

- **Fingers:** 80 mm below the jaw tips (Zimmer's maximum finger length). The tips are 10 mm wide and 4 mm thick and drop into the 18 mm side slots of the team's boxes. With the jaws open the tips are 45 mm apart, 2.5 mm each side of a 40 mm box. On a box the tips close to the slot bottoms (31 mm apart), which uses 7 of the 10 mm stroke per jaw. Each finger is about 14 g of PLA (Zimmer allows 0.1 kg).
- **Grip test (`grip_test.py`):** our fingers against the team's box40 and box80 STL. A straight box is gripped in the slots when the gripper is up to 4 mm off along the slot and 4 mm along the jaws (an off-centre box is pushed to the middle as the jaws close). A box turned 5° still works up to 2 mm off along the slot. Gazebo can't test this: its box collision is a plain block without slots.
- **Spike finger (TCP touch test):** the same finger, same mount and same 80 mm, with a foot and a Ø8 spike (12 mm point) instead of the thin tip. It goes on the finger A jaw, finger B comes off, and the jaws close fully (end stop). The spike tip is then on the gripper axis at finger-tip height (222.8 mm from the robot flange including the 15.3 mm LWR50F head), so the TCP the touch test measures is the gripping TCP. The foot sits 30 mm above the point; `fingers.py` checks that the table spike clears it and the bare jaw straight and tilted 30 deg in all four directions.
- `gripper_with_fingers.step` (normal fingers) and `gripper_with_spike_finger.step` (TCP test, jaws closed) are the whole tool for a look in Fusion.

Not test-printed yet: print one finger first and check it on the jaw (boss seats, M4 holes, dowel).

## Rebuild

Needs `pip install build123d==0.13.0 trimesh matplotlib` (newer build123d no longer ships OCP). The scripts read the gripper CAD `LWR50L-23-00006-A.stp` in this folder
(Zimmer Group, see credits below). Then:

```bash
python3 zed_wrist_parts.py   # parts (STEP + print-ready STL), collision checks against the gripper, camera view angles
python3 blueprint.py         # blueprints/*.png
python3 drawings.py          # drawings/*.png incl. exploded view
python3 plate.py             # plate_all_parts.3mf / .stl
python3 fingers.py           # 80 mm fingers + spike finger (STEP + STL), checks against the gripper and the table spike
python3 export_sim_meshes.py # gripper, mount, finger and spike meshes for the ROS simulation (Cam 3 in RViz2)
```

## Known limits

- Head slot height is an assumption (slot bottom 1 mm above the seam under the head, `SLOT_YC` in `zed_wrist_parts.py`). Test-print the upper ring first.
- Not test-printed yet. No strap slots. The lower boss insert holes leave about 1.5 mm of wall towards the jaw end.

## Credits

- **Zimmer Group**: CAD model of the MATCH gripper LWR50L-23-00006-A (`LWR50L-23-00006-A.stp`, also inside `gripper_with_zed_wrist_parts.step`),
  downloaded from zimmer-group.com. All rights to the gripper and its CAD model belong to Zimmer Group. It is included only so the mount can be
  checked and rebuilt against the real gripper.
- **Stereolabs**: ZED Mini dimensions (camera outline in the assembly). All rights belong to Stereolabs.
- Mount design and scripts: this project (HSRW IP12, Pham Anh Hoang).
