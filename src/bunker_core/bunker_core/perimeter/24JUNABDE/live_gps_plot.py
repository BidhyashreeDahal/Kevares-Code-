#!/usr/bin/env python3
"""
Live plot GPS points (Latitude, Longitude) one by one.

- Shows exactly one new point every STEP_INTERVAL_SEC seconds
- Useful for replaying a path slowly
"""

import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from pathlib import Path
import signal
import sys

# ========= USER SETTINGS =========
CSV_FILE = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/waypoints_5/waypoints.csv"
LAT_COL  = "lat" #Latitude
LON_COL  = "lon" #Longitude
STEP_INTERVAL_SEC = 0.1       # ⏱ show one new point every 2 seconds
POINT_MARKERS = True
TITLE = "GPS Track Replay"
# =================================

csv_path = Path(CSV_FILE)

# Graceful Ctrl+C
def _handle_sigint(sig, frame):
    plt.close("all")
    sys.exit(0)
signal.signal(signal.SIGINT, _handle_sigint)

fig, ax = plt.subplots()
(line,) = ax.plot([], [], lw=1.8, label="Path")
start_dot = ax.plot([], [], marker="o", ms=6, label="Start")[0]
cur_dot   = ax.plot([], [], marker="o", ms=6, label="Current")[0]

ax.set_xlabel("Longitude")
ax.set_ylabel("Latitude")
ax.set_title(TITLE)
ax.grid(True)
ax.set_aspect("equal", adjustable="datalim")
ax.legend(loc="best")

# Load all data once
try:
    df_all = pd.read_csv(csv_path, usecols=[LAT_COL, LON_COL]).dropna()
except Exception as e:
    print("Error reading CSV:", e)
    sys.exit(1)

lats_all = df_all[LAT_COL].to_numpy()
lons_all = df_all[LON_COL].to_numpy()
n_points = len(lats_all)

# Track how many points have been shown
idx = [0]  # wrap in list to allow modification inside animate()

def animate(_):
    if idx[0] >= n_points:
        return  # no more points to show

    idx[0] += 1  # reveal one more point
    lats = lats_all[:idx[0]]
    lons = lons_all[:idx[0]]

    line.set_data(lons, lats)

    if POINT_MARKERS:
        start_dot.set_data([lons[0]], [lats[0]])
        cur_dot.set_data([lons[-1]], [lats[-1]])

    ax.relim()
    ax.autoscale_view()

    ax.set_title(f"{TITLE} | showing {idx[0]}/{n_points} points")

# Interval = STEP_INTERVAL_SEC * 1000 ms
ani = FuncAnimation(fig, animate, interval=STEP_INTERVAL_SEC * 1000)

if __name__ == "__main__":
    plt.show()
