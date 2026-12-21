"""80 mm printed fingers for the Zimmer LWR50L-23-00006-A and the spike finger for the TCP touch test.
Gripper STEP coordinates: Y = gripper axis (jaws toward -Y, jaw tips at Y -109.5), jaws move along Z.
In the STEP the jaws are fully open: jaw inner faces at Z +-16.4 (gap 32.8), stroke 10 mm per jaw.
Each finger bolts to the outer face of its jaw (Z +-26.9) with 2 M4 screws through the jaw's two Ø7 centring bosses
and reaches 80 mm below the jaw tip (Zimmer allows 80 mm, 0.1 kg per finger).
Finger tips: 10 wide, 4 thick, 13 long; they drop into the 18 mm side slots of the team's boxes (meshes/box40.stl, box80.stl),
so the gripper may be +-4 mm off along the slot (grip_test.py checks the position and turn errors).
Open: tip inner faces at Z +-22.5 (gap 45, 2.5 mm each side of a 40 mm box). Closed on a box: tips at Z +-15.5 (slot bottoms),
each jaw 7 of its 10 mm stroke.
Spike finger: the same finger (same mount, same 80 mm) with a foot and a Ø8 spike instead of the thin tip. It goes on the
finger A jaw for the TCP test, finger B comes off, and the jaws close fully (end stop): the spike tip is then on the gripper
axis, exactly at finger-tip height. So the TCP the touch test measures IS the gripping TCP (centre between the finger tips).
Run: pip install build123d==0.13.0 && python fingers.py  -> finger_A/B and spike_finger as STEP + STL"""
from build123d import *

JAW_FACE, JAW_TIP, JAW_TOP = 26.9, -109.5, -89.5       # jaw outer face (Z), jaw tip (Y), top of the finger plate (Y)
LENGTH, W = 80.0, 14.0                                  # below the jaw tip; finger width along X
OPEN_IN, TIP_T, TIP_L = 22.5, 4.0, 13.0                 # tip inner face when open, tip thickness and length
TIP_W = 10.0                                            # tip width (slot is 18)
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
    for s in (-1, 1):                                                                    # narrow tip, only the part that enters the slot
        f -= box(*sorted((s * TIP_W / 2, s * (W / 2 + 1))), tip_y - 1, tip_y + TIP_L, OPEN_IN - 1, OPEN_IN + TIP_T + 1)
    return f

STROKE = 10.0                                           # jaw travel open -> fully closed (end stop)

def spike_finger():   # replaces finger A (+Z jaw) for the TCP test; tip on the gripper axis when the jaws are fully closed
    out = JAW_FACE + PLATE_T
    tip_y = JAW_TIP - LENGTH                            # spike apex = finger-tip height
    foot_lo, foot_hi = tip_y + 30, tip_y + 38           # foot 30 mm above the apex keeps it clear of the table spike
    side = Plane.YZ * Polygon((JAW_TIP, OPEN_IN), (foot_hi, OPEN_IN), (foot_hi, STROKE - 6), (foot_lo, STROKE - 6),
                              (foot_lo, out), (JAW_TOP, out), (JAW_TOP, JAW_FACE), (JAW_TIP, JAW_FACE), align=None)
    f = extrude(side, W / 2, both=True)
    for y in BOSS_Y:
        f -= Pos(0, y, JAW_FACE) * Cylinder(3.8, 3.2)
        f -= Pos(0, y, out) * Cylinder(2.25, 2 * PLATE_T + 2)
        f -= Pos(0, y, out) * Cylinder(4.0, 7.0)
    f -= Pos(0, PIN_Y, JAW_FACE) * Cylinder(1.55, 8.0)
    f += Pos(0, (foot_lo + tip_y + 12) / 2, STROKE) * Rot(90, 0, 0) * Cylinder(4, foot_lo - tip_y - 12)          # Ø8 shaft
    f += Pos(0, tip_y + 12, STROKE) * Rot(90, 0, 0) * Cone(4, 0, 12, align=(Align.CENTER, Align.CENTER, Align.MIN))  # 12 mm point
    return f

def box_block():   # a 40 x 40 box with the slots, where a box sits when gripped (top 13 mm above the tips)
    top = JAW_TIP - LENGTH + TIP_L
    b = box(-20, 20, top - 20, top, -20, 20)
    for s in (1, -1):
        b -= box(-9, 9, top - 14, top + 1, *sorted((s * 15.5, s * 21)))
        b -= box(*sorted((s * 15.5, s * 21)), top - 14, top + 1, -9, 9)
    return b

fa = finger(); fb = mirror(fa, Plane.XY)                 # -Z jaw
sp = spike_finger()
bx = box_block()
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
for f, s_ in ((fa, -1), (fb, 1)):   # a 40 mm box gripped: fingers 5 mm in, nothing may overlap
    h = (Pos(0, 0, s_ * (OPEN_IN - 15.5)) * f) & bx
    assert h is None or abs(h.volume) < 0.5, "closed finger overlaps the box"
print("closed fingers sit in the box slots without overlapping it: ok")
# ---- spike finger: on the finger A jaw, jaws fully closed, finger B off
assert sp.is_valid and len(sp.solids()) == 1
h = sp & jaws[1]; assert h is None or abs(h.volume) < 1.0, "spike finger overlaps its jaw"
assert sp.distance_to(jaws[1]) < 0.01, "spike finger must sit on its jaw"
spc = Pos(0, 0, -STROKE) * sp; jb = Pos(0, 0, STROKE) * jaws[0]          # both jaws at the closed end stop
apex = spc.vertices().sort_by(Axis.Y)[0]
assert abs(apex.X) < 0.01 and abs(apex.Z) < 0.01 and abs(apex.Y - tip) < 0.01, f"spike tip at {apex.to_tuple()}"
h = spc & jb; assert h is None or abs(h.volume) < 0.5, "spike finger hits the other jaw when closed"
print(f"spike finger: tip on the gripper axis at Y {apex.Y:.1f} = finger-tip height, when the jaws are fully closed")
# touch test clearance: the table spike (Ø20, 160 + 40 mm cone) tip to tip, straight and tilted 30 deg four ways
table = Pos(0, -40, 0) * Rot(90, 0, 0) * Cylinder(10, 160, align=(Align.CENTER, Align.CENTER, Align.MIN)) \
        + Rot(90, 0, 0) * Cone(0, 10, 40, align=(Align.CENTER, Align.CENTER, Align.MIN))      # tip at the origin, body down (-Y)
near = Pos(0, tip, 0) * Sphere(3)                                          # the touching tips themselves
for name, r in (("straight", Rot(0, 0, 0)), ("+X 30", Rot(0, 0, 30)), ("-X 30", Rot(0, 0, -30)), ("+Z 30", Rot(30, 0, 0)), ("-Z 30", Rot(-30, 0, 0))):
    t = Pos(0, tip, 0) * r * table
    for part, n in ((spc, "spike finger"), (jb, "other jaw")):
        h = part & t
        v = 0.0 if h is None or not h.solids() else abs((h - near).volume) if (h - near).solids() else 0.0
        assert v < 1.0, f"table spike hits the {n} ({name}): {v:.1f} mm3"
print("touch test: the table spike clears the spike finger and the other jaw straight and tilted 30 deg four ways")
print(f"finger {fa.volume / 1000:.1f} cm3 (~{fa.volume * 1.24e-3:.0f} g PLA solid), spike {sp.volume / 1000:.1f} cm3")
for name, p, lie in (("finger_A", fa, Rot(0, 90, 0)), ("finger_B", fb, Rot(0, 90, 0)), ("spike_finger", sp, Rot(0, 90, 0))):
    export_step(p, f"{name}.step")
    bb = (lie * p).bounding_box(); q = Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * lie * p
    export_stl(q, f"{name}.stl"); print(f"print {name}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f} mm")
# whole tool for a look in Fusion: gripper + ZED wrist (from zed_wrist_parts.py) + fingers + spike
asm = import_step("gripper_with_zed_wrist_parts.step")
for p, n in ((fa, "finger_A"), (fb, "finger_B"), (sp, "spike_finger")):
    p.label = n
export_step(Compound(children=[*asm.children, fa, fb], label="gripper, ZED wrist, 80 mm fingers"), "gripper_with_fingers.step")
# TCP-test tool with both jaws at the closed end stop (finger B off) so the spike sits where it will in use
closed = [Pos(0, 0, STROKE) * g if g is jaws[0] else Pos(0, 0, -STROKE) * g if g is jaws[1] else g for g in grip]
mount = [import_step(f"{n}.step") for n in ("upper_ring_half_A", "upper_ring_half_B", "lower_ring_half_A", "lower_ring_half_B", "collar", "tilt_wedge", "zed_box")]
export_step(Compound(children=[Compound(closed, label="LWR50L, jaws closed"), *mount, spc], label="gripper, ZED wrist, spike finger (jaws closed, finger B off)"),
            "gripper_with_spike_finger.step")
