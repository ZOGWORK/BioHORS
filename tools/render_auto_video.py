"""Render an auto video (animated GIF) from a V2AutoMatchTest trace.

    python tools/render_auto_video.py TeamCode/build/sim/v2-auto-red.trace.csv  out.gif

Needs matplotlib and Pillow. Reads the field (obstacles, zones) from
TeamCode/src/main/assets/autos/biobuzz.field.json. Everything is in the field frame: inches, origin
at the field centre, +X toward BLUE, +Y away from the audience, headings CCW from +X. The robot
outline is V2's frame (MEASURED FROM CAD): 9.89 in ahead of the drive centre, 7.02 behind, 6.61 to
each side; the flower bar, drawn when it is down, reaches 14.19 in ahead (APPROX, V1's bar).
"""
import csv
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon, Rectangle, Circle  # noqa: E402
from PIL import Image  # noqa: E402

FRONT, BACK, HALF_W = 9.89, 7.02, 6.61       # MEASURED FROM CAD
BAR_TIP = 14.19                               # APPROX
TURRET_X = -0.21                              # MEASURED FROM CAD
BAR_DOWN, BAR_STOWED = 0.0, 0.80             # servo positions, MechanismConstants (SET BY HAND)
WALL = 70.674
FPS = 12.5                                    # one frame every 4 ticks of 50 Hz: real time


def rect(x, y, h, fwd, back, half):
    c, s = math.cos(h), math.sin(h)
    pts = [(fwd, half), (fwd, -half), (-back, -half), (-back, half)]
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in pts]


def main(trace, out, field_path):
    rows = list(csv.DictReader(open(trace, encoding="utf-8")))
    field = json.load(open(field_path, encoding="utf-8"))
    alliance = "BLUE" if "blue" in os.path.basename(trace) else "RED"
    colour = "#2b6fd6" if alliance == "BLUE" else "#d63a2b"

    fig, ax = plt.subplots(figsize=(7.2, 7.8), dpi=90)
    fig.subplots_adjust(left=0.02, right=0.98, bottom=0.02, top=0.88)
    ax.set_xlim(-WALL - 2, WALL + 2)
    ax.set_ylim(-WALL - 2, WALL + 2)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.add_patch(Rectangle((-WALL, -WALL), 2 * WALL, 2 * WALL, fc="#e9e9e4", ec="#333", lw=2))
    tile = 2 * WALL / 6
    for i in range(1, 6):
        ax.plot([-WALL + i * tile] * 2, [-WALL, WALL], c="#cfcfc8", lw=0.8, zorder=0)
        ax.plot([-WALL, WALL], [-WALL + i * tile] * 2, c="#cfcfc8", lw=0.8, zorder=0)
    for z in field.get("zones", []):
        if z.get("kind") == "rect":
            ax.add_patch(Rectangle((z["minXIn"], z["minYIn"]), z["maxXIn"] - z["minXIn"], z["maxYIn"] - z["minYIn"],
                                   fc="#f4d35e", alpha=0.35, ec="none"))
    for o in field.get("obstacles", []):
        if o.get("kind") == "box" and "minXIn" in o:
            ax.add_patch(Rectangle((o["minXIn"], o["minYIn"]), o["maxXIn"] - o["minXIn"], o["maxYIn"] - o["minYIn"],
                                   fc="#8a8a80", alpha=0.55, ec="#555", lw=0.6))
    ax.text(0, -WALL - 1, "audience", ha="center", va="top", fontsize=8, color="#666")

    path_x, path_y = [float(r["x"]) for r in rows], [float(r["y"]) for r in rows]
    ax.plot(path_x, path_y, c=colour, lw=0.8, alpha=0.25, ls="--")
    trail, = ax.plot([], [], c=colour, lw=1.8, alpha=0.8)
    body = Polygon(rect(0, 0, 0, FRONT, BACK, HALF_W), closed=True, fc=colour, alpha=0.8, ec="k", lw=1.2, zorder=5)
    bar = Polygon(rect(0, 0, 0, BAR_TIP, -FRONT, HALF_W), closed=True, fc="#4caf50", alpha=0.85, ec="k", lw=0.8, zorder=5)
    ax.add_patch(body)
    ax.add_patch(bar)
    nose, = ax.plot([], [], c="white", lw=2.2, zorder=6)
    turret, = ax.plot([], [], c="#111", lw=3.0, solid_capstyle="round", zorder=7)
    pollen = ax.scatter([], [], s=[], c="#f2b705", ec="#7a5a00", lw=0.5, zorder=8)
    title = fig.text(0.5, 0.955, "", ha="center", fontsize=14, weight="bold")
    hud = fig.text(0.5, 0.905, "", ha="center", fontsize=10.5, family="monospace")

    frames = []
    step = max(1, round(50 / FPS))
    for i in range(0, len(rows), step):
        r = rows[i]
        x, y, h = float(r["x"]), float(r["y"]), float(r["h"])
        body.set_xy(rect(x, y, h, FRONT, BACK, HALF_W))
        # The bar swings out ahead of the frame as the servo goes from STOWED to DOWN.
        out_frac = min(1.0, max(0.0, (BAR_STOWED - float(r["barPos"])) / (BAR_STOWED - BAR_DOWN)))
        bar.set_visible(out_frac > 0.05)
        bar.set_xy(rect(x, y, h, FRONT + out_frac * (BAR_TIP - FRONT), -FRONT, HALF_W))
        c, s = math.cos(h), math.sin(h)
        nose.set_data([x + c * FRONT - s * HALF_W, x + c * FRONT + s * HALF_W],
                      [y + s * FRONT + c * HALF_W, y + s * FRONT - c * HALF_W])
        px, py = x + c * TURRET_X, y + s * TURRET_X
        ta = h + math.radians(float(r["turretDeg"]))
        turret.set_data([px, px + 9 * math.cos(ta)], [py, py + 9 * math.sin(ta)])
        turret.set_color("#e8590c" if r["gateOpen"] == "1" else "#111")
        trail.set_data(path_x[: i + 1], path_y[: i + 1])
        pts = [tuple(map(float, p.split(":"))) for p in r["pollen"].split()] if r["pollen"] else []
        if pts:
            pollen.set_offsets([(p[0], p[1]) for p in pts])
            pollen.set_sizes([18 + 1.2 * min(p[2], 70) for p in pts])
        else:
            pollen.set_offsets([[float("nan"), float("nan")]])
        title.set_text(f"V2 two-tip auto, {alliance}")
        title.set_color(colour)
        hud.set_text(f"t {float(r['t']):5.2f} s   {r['state'] or 'INIT':<15}  scored {r['scored']:>2}  tips {r['tips']}"
                     f"  held {r['held']}  up cell {'N' if r['upNorth'] == '1' else 'S'}")
        fig.canvas.draw()
        frames.append(Image.frombuffer("RGBA", fig.canvas.get_width_height(), fig.canvas.buffer_rgba()).convert("RGB")
                      .quantize(colors=96, method=Image.Quantize.MEDIANCUT))
    hold = [frames[-1]] * int(FPS * 2)   # two seconds on the last frame
    frames[0].save(out, save_all=True, append_images=frames[1:] + hold, duration=int(1000 / FPS), loop=0,
                   optimize=True)
    print(f"{out}: {len(frames)} frames, {os.path.getsize(out) / 1e6:.1f} MB")


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    main(sys.argv[1], sys.argv[2],
         sys.argv[3] if len(sys.argv) > 3 else os.path.join(root, "TeamCode/src/main/assets/autos/biobuzz.field.json"))
