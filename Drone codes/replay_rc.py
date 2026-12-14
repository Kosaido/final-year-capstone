#!/usr/bin/env python3
"""Replay of the RC approach test from the avoider's CSV log (NOT a Gazebo recording).

Usage:   python replay_rc.py avoider_log_20261020_031321.csv
Options: --step 2   use every 2nd log row (log is 10 Hz)
         --fps 30   frames per second of the video
         --out rc_replay.mp4   (falls back to .gif if ffmpeg is missing)
Needs:   pip install matplotlib numpy
"""
import argparse, csv, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter, PillowWriter

D_SENSE = 5.0
R_CRIT = D_SENSE / math.sqrt(3.0)

ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--step", type=int, default=2)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--out", default="rc_replay.mp4")
a = ap.parse_args()

def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None

rows = []
with open(a.csv, newline="") as fh:
    for r in csv.DictReader(fh):
        t, rel_e, rel_n = f(r["t_s"]), f(r["rel_e"]), f(r["rel_n"])
        if t is None or rel_e is None or rel_n is None:
            continue                         # no neighbour data in this row
        ur = math.hypot(f(r["u_rep_e"]) or 0.0, f(r["u_rep_n"]) or 0.0)
        rows.append((t, -rel_e, -rel_n, f(r["dist_h"]) or math.hypot(rel_e, rel_n), ur,
                     f(r["from_anchor_m"]) or 0.0))
rows = rows[::max(1, a.step)]
t = np.array([r[0] for r in rows]); ox = np.array([r[1] for r in rows]); oy = np.array([r[2] for r in rows])
dist = np.array([r[3] for r in rows]); push = np.array([r[4] for r in rows]); fa = np.array([r[5] for r in rows])
print(f"{len(rows)} frames, t = {t[0]:.1f} to {t[-1]:.1f} s, closest = {dist.min():.2f} m")

fig = plt.figure(figsize=(11, 5.5))
ax = fig.add_subplot(1, 2, 1)
ax2 = fig.add_subplot(1, 2, 2)
lim = max(7.0, float(np.abs(np.r_[ox, oy]).max()) + 1.0)
ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_aspect("equal")
ax.add_patch(plt.Circle((0, 0), D_SENSE, fill=False, ls="--", color="tab:orange", label=f"sensing radius {D_SENSE:.0f} m"))
ax.add_patch(plt.Circle((0, 0), R_CRIT, fill=False, ls="-", color="tab:red", label=f"critical radius {R_CRIT:.2f} m"))
ax.plot(0, 0, "o", color="tab:blue", ms=12, label="avoider (origin)")
ax.set_xlabel("East of avoider (m)"); ax.set_ylabel("North of avoider (m)")
ax.set_title("RC drone relative to the avoider"); ax.grid(alpha=.3); ax.legend(loc="upper right", fontsize=8)
trail, = ax.plot([], [], "-", color="tab:gray", lw=1)
rc, = ax.plot([], [], "s", color="tab:red", ms=10)
info = ax.text(0.02, 0.02, "", transform=ax.transAxes, fontsize=9, va="bottom",
               bbox=dict(boxstyle="round", fc="white", alpha=.85))
ax2.plot(t, dist, color="tab:blue", label="distance to RC drone")
ax2.axhline(D_SENSE, ls="--", color="tab:orange"); ax2.axhline(R_CRIT, color="tab:red")
ax2.set_xlabel("time (s)"); ax2.set_ylabel("distance (m)"); ax2.set_title("Distance over time")
ax2.grid(alpha=.3); ax2.legend(fontsize=8, loc="upper right")
cursor, = ax2.plot([], [], "o", color="k")
fig.text(0.5, 0.005, "Replay from avoider log data (not a Gazebo recording)", ha="center", fontsize=8, style="italic")
fig.tight_layout(rect=(0, 0.03, 1, 1))

def update(i):
    trail.set_data(ox[:i + 1], oy[:i + 1]); rc.set_data([ox[i]], [oy[i]])
    cursor.set_data([t[i]], [dist[i]])
    info.set_text(f"t = {t[i]:.1f} s\ndistance = {dist[i]:.2f} m\npush = {push[i]:.2f} m/s\nfrom hover spot = {fa[i]:.2f} m")
    return trail, rc, cursor, info

anim = FuncAnimation(fig, update, frames=len(t), blit=False)
out = a.out
try:
    anim.save(out, writer=FFMpegWriter(fps=a.fps, bitrate=2500))
except Exception as e:
    out = out.rsplit(".", 1)[0] + ".gif"
    print("ffmpeg not available, saving GIF instead:", e)
    anim.save(out, writer=PillowWriter(fps=min(a.fps, 20)))
print("saved", out)
