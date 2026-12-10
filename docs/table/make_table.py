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
CORNERS = {"front-left": (-W/2, -D/2), "front-right": (W/2, -D/2), "back-left": (-W/2, D/2), "back-right": (W/2, D/2)}
OBJ = {"Robot centre": ROBOT, "Touch pin": PIN, "Start sheet centre": SHEET}
def edges(p): return {"front": p[1] + D/2, "back": D/2 - p[1], "left": p[0] + W/2, "right": W/2 - p[0]}
DIST = [[name] + [f"{v/10:.0f}" for v in edges(p).values()] for name, p in OBJ.items()]
HEAD = ["cm", "front edge", "back edge", "left edge", "right edge"]
print("| " + " | ".join(HEAD) + " |"); [print("| " + " | ".join(row) + " |") for row in DIST]

# ---- top view with the reach circle
fig = plt.figure(figsize=(15, 7.6), dpi=170); ax = fig.add_axes([0.0, 0.0, 0.58, 0.92]); ax.set_aspect("equal"); ax.axis("off")
ax.add_patch(Rectangle((-W/2, -D/2), W, D, fc="#E9ECEB", ec="#6B7570", lw=1.6))
tbl = Rectangle((-W/2, -D/2), W, D, fc="none", ec="none"); ax.add_patch(tbl)
reach = Circle(ROBOT, REACH, fc="#1D9E75", alpha=0.13, ec="#0B7A54", lw=1.4, ls="--"); ax.add_patch(reach); reach.set_clip_path(tbl)
for sx in (-1, 1):
    for sy in (-1, 1): ax.text(sx*(W/2 - 50), sy*(D/2 - 85), "out of\nreach", ha="center", va="center", fontsize=8, color="#B4442C")
ax.add_patch(Rectangle((-90, -90), 180, 180, fc="white", ec="#5F5E5A", zorder=3)); ax.text(0, -45, "robot\ncentre", ha="center", va="center", fontsize=9, zorder=4)
ax.add_patch(Rectangle((SHEET[0]-45, SHEET[1]-45), 90, 90, fc="white", ec="#0F6E56", lw=1.4, zorder=3)); ax.text(SHEET[0]-60, SHEET[1], "start sheet", ha="right", va="center", fontsize=8.5)
ax.add_patch(Circle(PIN, 10, fc="#9AA0A6", ec="#3A3F44", zorder=4)); ax.text(PIN[0]+20, PIN[1]-30, "touch pin", ha="left", va="top", fontsize=8.5)
def dimline(x0, y0, x1, y1, txt, col, off):
    ax.annotate("", xy=(x1, y1), xytext=(x0, y0), arrowprops=dict(arrowstyle="<->", color=col, lw=1.2, shrinkA=0, shrinkB=0), zorder=5)
    ax.text((x0+x1)/2 + off[0], (y0+y1)/2 + off[1], txt, color=col, fontsize=9.5, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.5), zorder=6)
# each fixed object to its closest edges, straight across and straight down
dimline(-W/2, PIN[1], PIN[0] - 10, PIN[1], f"{(PIN[0] + W/2)/10:.0f} cm", "#6a5fd6", (0, -28))
dimline(PIN[0], PIN[1] + 10, PIN[0], D/2, f"{(D/2 - PIN[1])/10:.0f} cm", "#6a5fd6", (-55, 0))   # to the back edge (same 48), so it crosses nothing
dimline(SHEET[0], SHEET[1] - 45, SHEET[0], -D/2, f"{(SHEET[1] - 45 + D/2)/10:.1f} cm to the paper", "#0F6E56", (110, 0))   # gluing uses the paper edge
dimline(SHEET[0] + 45, SHEET[1], W/2, SHEET[1], f"{(W/2 - SHEET[0] - 45)/10:.1f} cm to the paper", "#0F6E56", (0, -28))   # to the right edge (same 55.5)
# robot centre straight to the back and right edges (free sides), like the pin and the sheet: no maths needed
dimline(ROBOT[0], ROBOT[1], ROBOT[0], D/2, f"{(D/2 - ROBOT[1])/10:.0f} cm", "#D85A30", (55, 0))
dimline(ROBOT[0], ROBOT[1], W/2, ROBOT[1], f"{(W/2 - ROBOT[0])/10:.0f} cm", "#D85A30", (0, 28))
ax.plot(*ROBOT, "+", color="#D85A30", ms=10, mew=1.5, zorder=5)
ax.text(REACH*0.45, REACH*0.72, f"reach {REACH/10:.0f} cm", color="#0B7A54", fontsize=9, ha="left", va="center")
ax.text(0, -D/2 - 40, "FRONT EDGE (120 cm, our side)", ha="center", va="top", fontsize=9, color="#5F5E5A")
ax.text(-W/2 - 20, 0, "LEFT (96 cm)", rotation=90, ha="right", va="center", fontsize=9, color="#5F5E5A")
ax.set_xlim(-W/2 - 70, W/2 + 30); ax.set_ylim(-D/2 - 90, D/2 + 30)
ax.set_title(f"Real table {W/10:.0f} x {D/10:.0f} cm: {inside.mean()*100:.0f} % of it is within the robot's {REACH/10:.0f} cm reach", fontsize=11.5, loc="left", color="#1F2A30")
ax2 = fig.add_axes([0.60, 0.40, 0.39, 0.45]); ax2.axis("off")
cols = ["cm", "front\nedge", "back\nedge", "left\nedge", "right\nedge"]
t = ax2.table(cellText=DIST, colLabels=cols, loc="upper center", cellLoc="center", colWidths=[0.32] + [0.17] * 4)
t.auto_set_font_size(False); t.set_fontsize(9); t.scale(1, 3.2)
for (rr, cc), cell in t.get_celld().items():
    cell.set_edgecolor("#C9D3CF")
    if rr == 0: cell.set_facecolor("#0E3B36"); cell.get_text().set_color("white"); cell.get_text().set_weight("bold")
    elif cc == 0: cell.get_text().set_weight("bold"); cell.get_text().set_ha("left"); cell.set_text_props(color=["#1F2A30", "#6a5fd6", "#0F6E56"][rr-1])
    elif min(float(x) for x in DIST[rr-1][1:]) == float(cell.get_text().get_text()): cell.get_text().set_weight("bold")   # closest edge
ax2.set_title("Distance to each edge (cm, straight across)", fontsize=11, loc="left", color="#1F2A30")
fig.text(0.605, 0.40, f"Table 120 x 96 cm, area {W*D/1e6:.3f} m², height {H/10:.0f} cm (sim value).\n{inside.mean()*100:.0f} % of the table is within the {REACH/10:.0f} cm reach; the corners are {np.hypot(W/2, D/2)/10:.1f} cm away.\nTouch pin: Ø2 cm, 16 cm + 4 cm cone, tip 20 cm high. Start sheet: 9 x 9 cm.\nTouch pin to sheet centre: {np.hypot(*np.subtract(PIN, SHEET))/10:.0f} cm. Bold = closest edge.\nSheet distances are to its centre; the paper edge is 4.5 cm closer.", fontsize=9.5, color="#5F5E5A", va="top")
fig.savefig("table_reach.png", facecolor="white")
