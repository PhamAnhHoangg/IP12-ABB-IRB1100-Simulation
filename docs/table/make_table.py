"""Real cell table: 3D model (STL, GitHub shows it in 3D), top-view drawing with the robot's reach, and the numbers.
   python3 make_table.py   ->  table_120x96.stl, table_reach.png, numbers printed (copied into README.md)"""
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

W, D, H, TOP, LEG = 1200, 960, 750, 25, 40      # mm; height 750 is the simulation value, measure the real one
ROBOT = (0, 0)                                  # table centre
SHEET = (0, -300)                               # start sheet centre, 30 cm in front of the robot
PIN = (-W/2 + 200, 0)                           # touch pin, 20 cm from the left edge, centred front-back
REACH = 580                                     # IRB 1100-4/0.58 max reach (axis 5 centre), mm

# ---- STL: table top, 4 legs, touch pin (cylinder 160 + cone 40, Ø20), origin = table centre on the floor
tris = []
def box(cx, cy, z0, sx, sy, sz):
    x, y = [cx - sx/2, cx + sx/2], [cy - sy/2, cy + sy/2]; z = [z0, z0 + sz]
    v = lambda i, j, k: (x[i], y[j], z[k])
    for a, b, c, d in [((0,0,0),(1,0,0),(1,1,0),(0,1,0)), ((0,0,1),(0,1,1),(1,1,1),(1,0,1)), ((0,0,0),(0,0,1),(1,0,1),(1,0,0)),
                       ((0,1,0),(1,1,0),(1,1,1),(0,1,1)), ((0,0,0),(0,1,0),(0,1,1),(0,0,1)), ((1,0,0),(1,0,1),(1,1,1),(1,1,0))]:
        tris.extend([(v(*a), v(*b), v(*c)), (v(*a), v(*c), v(*d))])
box(0, 0, H - TOP, W, D, TOP)
for sx in (-1, 1):
    for sy in (-1, 1): box(sx*(W/2 - 30), sy*(D/2 - 30), 0, LEG, LEG, H - TOP)
n, r, a = 32, 10, np.linspace(0, 2*np.pi, 33)
for i in range(n):
    p = lambda ang, z: (PIN[0] + r*np.cos(ang), PIN[1] + r*np.sin(ang), z)
    tris += [(p(a[i], H), p(a[i+1], H), p(a[i+1], H+160)), (p(a[i], H), p(a[i+1], H+160), p(a[i], H+160)),
             (p(a[i], H+160), p(a[i+1], H+160), (PIN[0], PIN[1], H+200))]
with open("table_120x96.stl", "w") as f:
    f.write("solid table_120x96\n")
    for t in tris:
        t = np.array(t, float); nn = np.cross(t[1]-t[0], t[2]-t[0]); nn /= np.linalg.norm(nn) or 1
        f.write(f" facet normal {nn[0]:.4f} {nn[1]:.4f} {nn[2]:.4f}\n  outer loop\n" + "".join(f"   vertex {p[0]:.2f} {p[1]:.2f} {p[2]:.2f}\n" for p in t) + "  endloop\n endfacet\n")
    f.write("endsolid table_120x96\n")

# ---- numbers
gx, gy = np.meshgrid(np.arange(-W/2, W/2, 2) + 1, np.arange(-D/2, D/2, 2) + 1)
inside = np.hypot(gx, gy) <= REACH
d = lambda p: np.hypot(*np.subtract(p, ROBOT))
stats = [("Table size", f"{W/10:.0f} x {D/10:.0f} cm, area {W*D/1e6:.3f} m²"),
         ("Table height (sim, measure the real one)", f"{H/10:.0f} cm"),
         ("Robot centre", f"{W/20:.0f} cm from left and right, {D/20:.0f} cm from front and back"),
         ("Robot centre to front / back edge", f"{D/20:.0f} cm"),
         ("Robot centre to left / right edge", f"{W/20:.0f} cm"),
         ("Robot centre to each corner", f"{np.hypot(W/2, D/2)/10:.1f} cm (out of the {REACH/10:.0f} cm reach)"),
         ("Table area within reach", f"{inside.mean()*100:.0f} % ({inside.mean()*W*D/1e6:.3f} m²)"),
         ("Start sheet centre", f"{d(SHEET)/10:.0f} cm in front of the robot, paper edge {(D/2 + SHEET[1] - 45)/10:.1f} cm from the front"),
         ("Touch pin", f"{d(PIN)/10:.0f} cm left of the robot centre, tip {200/10:.0f} cm above the table, {np.hypot(*np.subtract(PIN, SHEET))/10:.0f} cm from the sheet centre"),
         ("Touch pin size", "Ø2 cm, 16 cm cylinder + 4 cm sharp cone")]
for k, v in stats: print(f"| {k} | {v} |")

# ---- top view with the reach circle
fig, ax = plt.subplots(figsize=(9, 7.6), dpi=170); ax.set_aspect("equal"); ax.axis("off")
ax.add_patch(Rectangle((-W/2, -D/2), W, D, fc="#E9ECEB", ec="#6B7570", lw=1.6))
tbl = Rectangle((-W/2, -D/2), W, D, fc="none", ec="none"); ax.add_patch(tbl)
reach = Circle(ROBOT, REACH, fc="#1D9E75", alpha=0.13, ec="#0B7A54", lw=1.4, ls="--"); ax.add_patch(reach); reach.set_clip_path(tbl)
for sx in (-1, 1):
    for sy in (-1, 1): ax.text(sx*(W/2 - 50), sy*(D/2 - 85), "out of\nreach", ha="center", va="center", fontsize=8, color="#B4442C")
ax.add_patch(Rectangle((-90, -90), 180, 180, fc="white", ec="#5F5E5A", zorder=3)); ax.text(0, 0, "robot", ha="center", va="center", fontsize=9, zorder=4)
ax.add_patch(Rectangle((SHEET[0]-45, SHEET[1]-45), 90, 90, fc="white", ec="#0F6E56", lw=1.4, zorder=3)); ax.text(SHEET[0], SHEET[1]-70, "start sheet", ha="center", va="top", fontsize=8.5)
ax.add_patch(Circle(PIN, 10, fc="#9AA0A6", ec="#3A3F44", zorder=4)); ax.text(PIN[0], PIN[1]+35, "touch pin", ha="center", fontsize=8.5)
for p, lab in [((W/2, D/2), f"{np.hypot(W/2, D/2)/10:.1f} cm"), (PIN, f"{d(PIN)/10:.0f} cm"), (SHEET, f"{d(SHEET)/10:.0f} cm")]:
    ax.annotate("", xy=p, xytext=ROBOT, arrowprops=dict(arrowstyle="->", color="#D85A30", lw=1.1), zorder=5)
    ax.text(p[0]*0.55, p[1]*0.55 + 22, lab, color="#D85A30", fontsize=9, ha="center", bbox=dict(fc="white", ec="none", pad=0.5), zorder=6)
ax.text(-REACH*0.87 + 20, REACH*0.5, f"reach {REACH/10:.0f} cm", color="#0B7A54", fontsize=9, ha="left", va="center")
ax.text(0, -D/2 - 40, "FRONT EDGE (120 cm, our side)", ha="center", va="top", fontsize=9, color="#5F5E5A")
ax.text(-W/2 - 20, 0, "LEFT (96 cm)", rotation=90, ha="right", va="center", fontsize=9, color="#5F5E5A")
ax.set_xlim(-W/2 - 70, W/2 + 30); ax.set_ylim(-D/2 - 90, D/2 + 30)
ax.set_title(f"Real table {W/10:.0f} x {D/10:.0f} cm: {inside.mean()*100:.0f} % of it is within the robot's {REACH/10:.0f} cm reach", fontsize=11.5, loc="left", color="#1F2A30")
fig.savefig("table_reach.png", bbox_inches="tight", facecolor="white")
