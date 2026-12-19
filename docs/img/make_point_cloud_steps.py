"""Point cloud -> box positions, 4 panels, from one Gazebo wrist picture (plan cell, straight camera, 30 cm over the conveyor).
   Input: conv_depth.npy + conv_pose.json from grab_wrist_picture.py (Gazebo running with cell:=plan), arm at joints 0.9056 -0.0927 0.4994 0 1.1641 -0.6652."""
import json, numpy as np, cv2, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation as Rot
from scipy import ndimage
D = np.load("conv_depth.npy"); P = json.load(open("conv_pose.json")); H, W = D.shape
f = (W / 2) / np.tan(np.pi / 4); TABLE = 0.75
v, u = np.mgrid[0:H, 0:W]; ok = np.isfinite(D) & (D > 0.1)
z = D[ok]; pc = np.stack([(u[ok] - W / 2) / f * z, (v[ok] - H / 2) / f * z, z], 1)
R = Rot.from_quat(P["q"]).as_matrix(); pw = pc @ R.T + np.array(P["t"])
hgt = (pw[:, 2] - TABLE) * 1000                                   # mm above the table
on = hgt > -20; pw, hgt = pw[on], hgt[on]                          # drop the floor seen past the table edge
fig, ax = plt.subplots(2, 2, figsize=(13, 10), dpi=130)
a = ax[0, 0]; im = a.imshow(np.where(ok, D, np.nan), cmap="magma_r"); a.set_title("1. ZED depth: a distance for every pixel", loc="left", fontsize=11); a.axis("off")
fig.colorbar(im, ax=a, fraction=0.03, label="distance from the camera (m)")
def top(a, m, title, cmap="turbo"):
    s = a.scatter(pw[m, 1] * 1000, pw[m, 0] * 1000, c=np.clip(hgt[m], 0, 80), s=0.4, cmap=cmap, vmin=0, vmax=80, rasterized=True)
    a.set_aspect("equal"); a.invert_xaxis(); a.set_xlabel("world y (mm)"); a.set_ylabel("world x (mm)"); a.set_title(title, loc="left", fontsize=11); return s
s = top(ax[0, 1], np.ones(len(pw), bool), "2. Each pixel becomes a 3D point, moved into\n    robot coordinates with TF (seen from above)")
fig.colorbar(s, ax=ax[0, 1], fraction=0.04, label="height above the table (mm)")
base = np.hypot(pw[:, 0], pw[:, 1] - 0.14) < 0.12                 # robot base footprint (robot at world 0, 0.14)
keep = (hgt > 4) & ~base
s = top(ax[1, 0], keep, "3. Drop the table (below 4 mm) and the robot\n    base: only what sticks up is left")
ax[1, 0].scatter(pw[base & (hgt > 4), 1] * 1000, pw[base & (hgt > 4), 0] * 1000, c="0.75", s=0.4, rasterized=True)
fig.colorbar(s, ax=ax[1, 0], fraction=0.04, label="height above the table (mm)")
# 4. height map, 3 mm cells; a box top = a flat patch of 40 x 40 or 80 x 40 mm that stands above its surroundings
C = 0.003; x0, y0 = pw[keep, 0].min(), pw[keep, 1].min()
ix = ((pw[keep, 0] - x0) / C).astype(int); iy = ((pw[keep, 1] - y0) / C).astype(int)
hm = np.zeros((ix.max() + 1, iy.max() + 1)); np.maximum.at(hm, (ix, iy), hgt[keep])
s = top(ax[1, 1], keep, "4. Height map, 3 mm cells: a flat 40 x 40 or 80 x 40 mm patch\n    above the belt is a box top; centre, height and turn read off")
belt = np.median(hm[hm > 0]); top_mask = hm > belt + 10                # higher than the belt by more than 10 mm
lab, n = ndimage.label(ndimage.binary_opening(top_mask, iterations=1))
found = []
for k in range(1, n + 1):
    cells = np.argwhere(lab == k)
    if len(cells) < 30: continue
    pts = (cells * C + [x0, y0]).astype(np.float32)
    (cy, cx), (w, h), ang = cv2.minAreaRect(pts[:, ::-1])          # (y, x) order for the drawing
    size = (w + h) / 2 * 1000
    lo, hi = sorted((w * 1000, h * 1000))
    if not (30 < lo < 50 and 30 < hi < 95): continue
    found.append((cx, cy, size, ang, hm[lab == k].max()))
    box = cv2.boxPoints(((cy, cx), (w, h), ang)) * 1000
    ax[1, 1].fill(box[:, 0], box[:, 1], fill=False, ec="k", lw=1.5)
    yaw = (-ang) % 90; yaw = yaw - 90 if yaw > 45 else yaw; print(round(cx, 3), round(cy, 3), round(size), round(yaw))
    up = 1 if len(found) % 2 else -1
    ax[1, 1].annotate(f"box: {hi:.0f} x {lo:.0f} mm,\nturned {yaw:+.0f}\u00b0", (cy * 1000, cx * 1000), xytext=(cy * 1000, cx * 1000 + 90 * up),
                      ha="center", fontsize=8.5, arrowprops=dict(arrowstyle="-", lw=0.8), bbox=dict(fc="white", ec="none", pad=1))
ax[1, 1].text(0.5, 0.94, "conveyor belt: flat but 600 x 80 mm, not a box", transform=ax[1, 1].transAxes, ha="center", fontsize=8.5, bbox=dict(fc="white", ec="none", pad=1))
fig.colorbar(s, ax=ax[1, 1], fraction=0.04, label="height above the table (mm)")
for a in (ax[0, 1], ax[1, 0], ax[1, 1]):
    a.set_xlim(380, -360); a.set_ylim(40, 520)
fig.suptitle("Point cloud to box positions (Gazebo, real-table cell, wrist camera tilted 25 deg, scan pose over the conveyor)", fontsize=12, x=0.02, ha="left")
fig.tight_layout(); fig.savefig("sim_point_cloud_steps.png", facecolor="white"); print(len(found), [(round(c[2]), round(c[3] % 90)) for c in found])
