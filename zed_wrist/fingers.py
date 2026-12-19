"""80 mm printed fingers for the Zimmer LWR50L-23-00006-A and the calibration spike they hold.
Gripper STEP coordinates: Y = gripper axis (jaws toward -Y, jaw tips at Y -109.5), jaws move along Z.
In the STEP the jaws are fully open: jaw inner faces at Z +-16.4 (gap 32.8), stroke 10 mm per jaw.
Each finger bolts to the outer face of its jaw (Z +-26.9) with 2 M4 screws through the jaw's two Ø7 centring bosses
and reaches 80 mm below the jaw tip (Zimmer allows 80 mm, 0.1 kg per finger).
Finger tips: 14 wide, 4 thick, 13 long; they drop into the 18 mm side slots of the team's boxes (meshes/box40.stl, box80.stl).
Open: tip inner faces at Z +-20.5, outside a 40 mm box. Closed on a box: tips at Z +-15.5 (slot bottoms), jaw gap 22.8 (mid stroke).
Spike: a 40 x 40 x 20 block with the same side slots (the fingers hold it exactly like a box) and a Ø10 spike with a
15 mm cone under it, tip 67 mm below the finger tips (147 mm below the jaw tips). Used against the table spike for the TCP touch test.
Run: pip install build123d==0.13.0 && python fingers.py  -> finger_A/B and calibration_spike as STEP + STL"""
from build123d import *

JAW_FACE, JAW_TIP, JAW_TOP = 26.9, -109.5, -89.5       # jaw outer face (Z), jaw tip (Y), top of the finger plate (Y)
LENGTH, W = 80.0, 14.0                                  # below the jaw tip; finger width along X
OPEN_IN, TIP_T, TIP_L = 20.5, 4.0, 13.0                 # tip inner face when open, tip thickness and length
PLATE_T = 6.0
BOSS_Y, PIN_Y = (-94.0, -105.0), -99.5                  # jaw holes (M4 thread) and the Ø3 dowel hole

def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)

def finger():   # +Z jaw
    out = JAW_FACE + PLATE_T
    tip_y = JAW_TIP - LENGTH
    side = Plane.YZ * Polygon((JAW_TIP, OPEN_IN), (tip_y, OPEN_IN), (tip_y, OPEN_IN + TIP_T), (tip_y + TIP_L, OPEN_IN + TIP_T),
                              (tip_y + TIP_L + 8, out), (JAW_TOP, out), (JAW_TOP, JAW_FACE), (JAW_TIP, JAW_FACE), align=None)
    f = extrude(side, W / 2, both=True)
    for y in BOSS_Y:
        f -= Pos(0, y, JAW_FACE) * Cylinder(3.8, 3.2)                                   # seat for the jaw's Ø7 boss (1.4 high)
        f -= Pos(0, y, out) * Cylinder(2.25, 2 * PLATE_T + 2)                           # M4 clearance
        f -= Pos(0, y, out) * Cylinder(4.0, 7.0)                                        # head counterbore, 3.5 deep
    f -= Pos(0, PIN_Y, JAW_FACE) * Cylinder(1.55, 8.0)                                   # Ø3 dowel, 4 deep
    return f

def spike():    # held between the finger tips, top 13 mm above the tips
    top = JAW_TIP - LENGTH + TIP_L
    b = box(-20, 20, top - 20, top, -20, 20)
    for s in (1, -1):
        b -= box(-9, 9, top - 14, top + 1, *sorted((s * 15.5, s * 21)))                 # slots the fingers sit in (Z sides)
        b -= box(*sorted((s * 15.5, s * 21)), top - 14, top + 1, -9, 9)                 # same on the X sides, like the boxes
    b += Pos(0, top - 20 - 22.5, 0) * Rot(90, 0, 0) * Cylinder(5, 45)
    b += Pos(0, top - 65, 0) * Rot(90, 0, 0) * Cone(5, 0, 15, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return b

fa = finger(); fb = mirror(fa, Plane.XY)                 # -Z jaw
sp = spike()
# ---- checks against the real gripper (jaws open, as in the STEP)
grip = import_step("LWR50L-23-00006-A.stp").solids()
jaws = sorted([s for s in grip if s.bounding_box().min.Y < -105], key=lambda s: s.bounding_box().center().Z)
for f, j, n in ((fb, jaws[0], "finger B"), (fa, jaws[1], "finger A")):
    assert f.is_valid and len(f.solids()) == 1, n
    hit = f & j
    assert hit is None or abs(hit.volume) < 1.0, f"{n} overlaps its jaw by {hit.volume:.1f} mm3"
    assert f.distance_to(j) < 0.01, f"{n} must sit on its jaw"
    for g in grip:
        fb_, gb = f.bounding_box(), g.bounding_box()
        if g is j or any(tuple(fb_.min)[k] > tuple(gb.max)[k] or tuple(gb.min)[k] > tuple(fb_.max)[k] for k in range(3)):
            continue   # bounding boxes apart (some STEP solids are inside-out, so only test nearby ones)
        h = f & g
        assert h is None or abs(h.volume) < 0.5, f"{n} hits the gripper body"
tip = JAW_TIP - LENGTH
print(f"finger tips at Y {tip:.1f} ({LENGTH:.0f} mm below the jaws); open gap {2 * OPEN_IN:.1f} mm, a 40 mm box fits between")
print(f"closed on a box (tips at Z +-15.5): each jaw moves {OPEN_IN - 15.5:.1f} mm of its 10 mm stroke")
sp_tip = sp.bounding_box().min.Y
print(f"spike tip at Y {sp_tip:.1f}: {tip - sp_tip:.0f} mm below the finger tips, {JAW_TIP - sp_tip:.0f} mm below the jaw tips")
# a 40 mm box (same slots as the spike block) gripped: fingers moved 5 mm in, nothing may overlap
for f, s_ in ((fa, -1), (fb, 1)):
    h = (Pos(0, 0, s_ * (OPEN_IN - 15.5)) * f) & sp
    assert h is None or abs(h.volume) < 0.5, "closed finger overlaps the box/spike block"
print("closed fingers sit in the slots without overlapping the block: ok")
print(f"finger {fa.volume / 1000:.1f} cm3 (~{fa.volume * 1.24e-3:.0f} g PLA solid), spike {sp.volume / 1000:.1f} cm3")
for name, p, lie in (("finger_A", fa, Rot(0, 90, 0)), ("finger_B", fb, Rot(0, 90, 0)), ("calibration_spike", sp, Rot(-90, 0, 0))):
    export_step(p, f"{name}.step")
    bb = (lie * p).bounding_box(); q = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * lie * p
    export_stl(q, f"{name}.stl"); print(f"print {name}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
# whole tool for a look in Fusion: gripper + ZED wrist (from zed_wrist_parts.py) + fingers + spike
asm = import_step("gripper_with_zed_wrist_parts.step")
for p, n in ((fa, "finger_A"), (fb, "finger_B"), (sp, "calibration_spike")):
    p.label = n
export_step(Compound(children=[*asm.children, fa, fb, sp], label="gripper, ZED wrist, 80 mm fingers, calibration spike"), "gripper_with_fingers_and_spike.step")
