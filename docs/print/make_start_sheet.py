"""Print file for the start sheet: 9 x 9 cm paper, 4 ArUco markers (DICT_4X4_50, IDs 0-3, 36 mm black square) in its corners.
   python3 make_start_sheet.py -> aruco_start_sheet_9cm.pdf (A4, print at 100 %, then measure a marker: it must be 36.0 mm)"""
import cv2, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
MM = 1 / 25.4
D = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
fig = plt.figure(figsize=(210 * MM, 297 * MM)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 210); ax.set_ylim(0, 297); ax.axis("off")
cx, cy = 105, 160                                              # sheet centre on the A4 page (mm)
ax.add_patch(Rectangle((cx - 45, cy - 45), 90, 90, fill=False, lw=0.3, ls="--", ec="0.5"))   # cut line
for i, dx, dy in [(0, -24, 24), (1, 24, 24), (2, -24, -24), (3, 24, -24)]:   # same as aruco_locate.py layout start9 (ID 0/1 at the back)
    ax.imshow(cv2.aruco.generateImageMarker(D, i, 600), cmap="gray", extent=(cx + dx - 18, cx + dx + 18, cy + dy - 18, cy + dy + 18), interpolation="nearest")
    ax.text(cx + dx, cy + dy + (21 if dy > 0 else -24), f"ID {i}", ha="center", fontsize=6, color="0.4")
ax.text(cx, cy + 52, "BACK (robot side)", ha="center", fontsize=7, color="0.4")
ax.text(105, 40, "IP12 start sheet: cut on the dashed line (9 x 9 cm). Print at 100 % (no fit to page).\n"
        "Check: each black square must measure 36.0 mm. Glue flat, IDs 0/1 toward the robot,\n"
        "paper edge 13.5 cm from the front table edge, centred left-right.", ha="center", fontsize=8)
ax.plot([20, 120], [20, 20], "k", lw=0.6); ax.text(70, 22, "100 mm check line", ha="center", fontsize=7)
fig.savefig("aruco_start_sheet_9cm.pdf")
