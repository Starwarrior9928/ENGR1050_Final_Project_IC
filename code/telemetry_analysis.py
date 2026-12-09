"""
telemetry_analysis.py: turns the GPS log into a speed report and plots.

Run:   python telemetry_analysis.py              (reads telemetry.csv)
       python telemetry_analysis.py mylog.csv
Needs: pandas, numpy, matplotlib  (pip install pandas numpy matplotlib)
Makes: telemetry_report.png and prints a summary.
"""

import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

EARTH_R = 6371000.0      # m
MIN_SATS = 5             # drop rows with a weak fix
MAX_HDOP = 3.0
MOVING_KMH = 2.0         # slower than this counts as standing still
SMOOTH_ROWS = 5          # 1 s of rows at 5 Hz, smooths GPS jitter before taking slopes


def load(path):
    df = pd.read_csv(path)
    raw = len(df)
    df = df[(df.sats >= MIN_SATS) & (df.hdop <= MAX_HDOP)].copy()
    df = df.drop_duplicates(subset="ms").sort_values("ms").reset_index(drop=True)
    df["t"] = (df.ms - df.ms.iloc[0]) / 1000.0
    print(f"Kept {len(df)} of {raw} rows (sats >= {MIN_SATS}, hdop <= {MAX_HDOP})")
    return df


def add_channels(df):
    lat = np.radians(df.lat.to_numpy())
    lon = np.radians(df.lon.to_numpy())

    # distance between rows (haversine)
    dlat = np.diff(lat)
    dlon = np.diff(lon)
    a = np.sin(dlat / 2) ** 2 + np.cos(lat[:-1]) * np.cos(lat[1:]) * np.sin(dlon / 2) ** 2
    step = 2 * EARTH_R * np.arcsin(np.sqrt(a))
    df["dist_m"] = np.concatenate([[0.0], np.cumsum(step)])

    # local x, y in meters for the track map
    lat0, lon0 = lat[0], lon[0]
    df["x_m"] = (lon - lon0) * np.cos(lat0) * EARTH_R
    df["y_m"] = (lat - lat0) * EARTH_R

    # acceleration from the GPS speed, smoothed first
    v = df.speed_kmh.rolling(SMOOTH_ROWS, center=True, min_periods=1).mean() / 3.6
    df["speed_smooth_kmh"] = v * 3.6
    df["accel_g"] = np.gradient(v, df.t) / 9.81
    return df


def summary(df):
    moving = df.speed_kmh > MOVING_KMH
    dt = np.diff(df.t, prepend=df.t.iloc[0])
    moving_time = dt[moving].sum()
    i_top = df.speed_smooth_kmh.idxmax()
    out = {
        "Run length (s)": df.t.iloc[-1],
        "Distance (m)": df.dist_m.iloc[-1],
        "Top speed (km/h)": df.speed_smooth_kmh.max(),
        "Top speed (mph)": df.speed_smooth_kmh.max() / 1.609,
        "Top speed at (s)": df.t[i_top],
        "Average moving speed (km/h)": df.speed_kmh[moving].mean() if moving.any() else 0.0,
        "Time moving (s)": moving_time,
        "Peak acceleration (g)": df.accel_g.max(),
        "Peak braking (g)": -df.accel_g.min(),
    }
    # 0 to 10 km/h time from the first standing start, if the run has one
    start = df.index[df.speed_smooth_kmh < MOVING_KMH]
    if len(start):
        after = df.loc[start[0]:]
        hit = after.index[after.speed_smooth_kmh >= 10]
        if len(hit):
            out["0 to 10 km/h (s)"] = df.t[hit[0]] - df.t[start[0]]
    return out


def plot(df, stats, path="telemetry_report.png"):
    fig = plt.figure(figsize=(11, 7.5))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.1])

    ax = fig.add_subplot(gs[0, :])
    ax.plot(df.t, df.speed_kmh, color="#b8c4dd", lw=1, label="raw GPS speed")
    ax.plot(df.t, df.speed_smooth_kmh, color="#1f3c88", lw=2, label="smoothed")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (km/h)")
    ax.set_title(f"Speed trace: top {stats['Top speed (km/h)']:.1f} km/h, "
                 f"{stats['Distance (m)']:.0f} m covered")
    ax.legend(frameon=False)

    ax = fig.add_subplot(gs[1, 0])
    sc = ax.scatter(df.x_m, df.y_m, c=df.speed_smooth_kmh, cmap="viridis", s=8)
    ax.plot(df.x_m.iloc[0], df.y_m.iloc[0], "o", color="#c0392b", ms=8, label="start")
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("East (m)")
    ax.set_ylabel("North (m)")
    ax.set_title("Track map, colored by speed")
    ax.legend(frameon=False, loc="best")
    fig.colorbar(sc, ax=ax, label="km/h")

    ax = fig.add_subplot(gs[1, 1])
    ax.plot(df.t, df.accel_g, color="#27ae60", lw=1.2)
    ax.axhline(0, color="#999", lw=0.8)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Longitudinal accel (g)")
    ax.set_title("Acceleration and braking")

    for a in fig.axes[:3]:
        a.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print("Saved", path)


if __name__ == "__main__":
    csv_path = sys.argv[1] if len(sys.argv) > 1 else "telemetry.csv"
    df = add_channels(load(csv_path))
    stats = summary(df)
    print()
    for k, v in stats.items():
        print(f"{k:30s} {v:8.2f}")
    plot(df, stats)
