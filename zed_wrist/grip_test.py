"""Grip test with the real CAD: our 80 mm fingers (fingers.py) on the team's boxes (meshes/box40.stl, box80.stl).
For each position error of the gripper over the box (dx along the slot width, dz along the jaw axis, yaw):
 1. descend: the open fingers go down until the box top is 13 mm above the tips -> do they hit the box?
 2. close: both jaws move in together (parallel gripper; a box that is off-centre is pushed to the middle)
    -> jaw travel at contact: 5.0 = tips on the slot bottoms (good grip), 0.5 = on the outer wall (not in the slots).
Gazebo cannot do this: its box collision is a plain block without slots, and holding uses an attach joint.
Run: python grip_test.py [open_in]   (open_in = tip inner face when open, default from fingers.py)"""
import sys, tempfile, numpy as np, trimesh
from build123d import export_stl, mirror, Plane
import fingers as F

OPEN_IN = float(sys.argv[1]) if len(sys.argv) > 1 else F.OPEN_IN
SHIFT = OPEN_IN - F.OPEN_IN                      # a wider gap = the same finger moved out
TIP_Y = F.JAW_TIP - F.LENGTH
BOX_TOP = TIP_Y + F.TIP_L                        # grip height: box top 13 mm above the tips
STROKE = F.STROKE

def to_mesh(part):
    with tempfile.NamedTemporaryFile(suffix=".stl") as f:
        export_stl(part, f.name, tolerance=0.01)
        return trimesh.load(f.name)

fa = to_mesh(F.fa); fb = to_mesh(F.fb)
fa.apply_translation((0, 0, SHIFT)); fb.apply_translation((0, 0, -SHIFT))
# keep only the part that can reach the box (below the box top + 1 mm): the jaws and plate never come near it
def low(m):
    return m.slice_plane((0, BOX_TOP + 1, 0), (0, -1, 0), cap=True)


def box_mesh(name, dx, dz, yaw):
    m = trimesh.load(f"../simulation/irb1100_vision/meshes/{name}.stl")
    # box frame: x along the box, y across (jaw axis), z up  ->  STEP: X, Z, -Y (down)
    T = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)  # box z up -> STEP +Y
    m.apply_transform(T)                                      # now box top at Y = 20
    m.apply_translation((0, BOX_TOP - 20, 0))
    m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(yaw), (0, 1, 0), (0, 0, 0)))
    m.apply_translation((dx, 0, dz))
    return m

def hit(a, b):
    i = trimesh.boolean.intersection([a, b], engine="manifold")
    return i.volume if len(i.faces) else 0.0

def contact_travel(name, dx, yaw):
    """box pushed to the middle (dz = 0); both jaws move in by s: first s with overlap."""
    bx = box_mesh(name, dx, 0, yaw)
    for s in np.arange(0, STROKE + 0.01, 0.1):
        a = fa.copy(); a.apply_translation((0, 0, -s)); b = fb.copy(); b.apply_translation((0, 0, s))
        if hit(a, bx) > 1e-3 or hit(b, bx) > 1e-3:
            return round(s - 0.1, 1)
    return None

def run(name):
    print(f"\n{name}  (tips open at +-{OPEN_IN:.1f} mm, box half-width 20, slot bottoms at 15.5)")
    print(" yaw  dx \\ dz:" + "".join(f"{d:>6.1f}" for d in DZ) + "   | close travel (box pushed to centre)")
    rows = {}
    for yaw in YAW:
        for dx in DX:
            line = []
            for dz in DZ:
                bx = box_mesh(name, dx, dz, yaw)
                line.append("  hit " if hit(fa, bx) > 1e-3 or hit(fb, bx) > 1e-3 else "   ok ")
            s = contact_travel(name, dx, yaw)
            # in the slots: contact within 1 mm of the slot bottom (a turned box touches with a tip corner first, then turns straight)
            where = "in the slots" if s is not None and s >= OPEN_IN - 15.5 - 1.0 else "on the outer wall, not in the slots"
            print(f" {yaw:>3}° {dx:>4.1f}    " + "".join(line) + f"   | {s} mm -> {where}")
            rows[(yaw, dx)] = (line, s, where)
    return rows

DZ = [-4, -3, -2, -1, -0.5, 0, 0.5, 1, 2, 3, 4]
DX = [0, 1, 2, 3, 4, 5]
YAW = [0, 2, 5]
if __name__ == "__main__":
    for n in ("box40", "box80"):
        r = run(n)
        for dx in (0, 1, 2, 3, 4):   # straight box, up to 4 mm off along the slot and 4 mm along the jaws: must grip in the slots
            line, s, where = r[(0, dx)]
            assert "  hit " not in line and where == "in the slots", f"{n}: grip fails at dx {dx} mm"
    print("ok: straight boxes are gripped in the slots up to 4 mm off in both directions")
