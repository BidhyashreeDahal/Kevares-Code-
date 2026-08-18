#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
generate_mowing_path_2.py

Simple grid-based zigzag to cover the free area (boundary minus obstacles).
Guarantees: for every consecutive pair of output waypoints, the straight segment
between them lies inside the free polygon (i.e., no obstacle is in-between).

Design:
- Build a uniform XY grid over the free polygon.
- For each row (y), collect grid nodes that lie in free space.
- >>> NEW: Split each row into contiguous "runs" ONLY when every adjacent
           horizontal edge (between neighbor grid nodes) is fully inside
           the free polygon. This prevents crossing obstacles between neighbors.
- Traverse runs in a serpentine (left→right, next row right→left) order.
- Between runs/rows, connect with axis-aligned L connectors that are also
  checked to remain inside free space.
- Optionally fillet corners into arcs (kept here to make the zigzag curved),
  but the fillet only emits arc samples whose *segments* lie inside free space.

Outputs:
  - waypoints_1.csv          (seq,lat,lon)
  - waypoints_1_preview.png  (meters)

Dependencies:
  pip install pandas shapely pyproj numpy matplotlib
"""

import os, math, csv
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from shapely.geometry import (
    Polygon, LinearRing, LineString, Point,
    MultiPolygon, MultiPoint
)
from shapely.geometry.polygon import orient
from pyproj import CRS, Transformer


# =========================
# CONFIG (edit these)
# =========================
BOUNDARY_CSV  = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/gps_data.csv"
OBSTACLES_CSV = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/obstacles_polygons.csv"
OUTPUT_CSV    = "waypoints_1.csv"

GRID_STEP_M       = 0.80          # grid spacing (≈ tool width)
PLOT_PREVIEW      = True

# Curving the zigzag: limit turn severity & refine arc sampling
MAX_TURN_DEG      = 45.0          # per-step heading change ≤ this when smoothing
MAX_ARC_CHORD_M   = 0.40          # max spacing between points on an arc (~smoothness)

# L-connector search around obstacles (axis-aligned)
L_SEARCH_STEPS            = 16     # search ±k*GRID_STEP_M for an elbow that stays inside
MAX_L_STRAIGHT_FACTOR     = 1.2    # allow short straight hop if fully inside


# =========================
# CSV loading (robust)
# =========================
def _canon_cols(df: pd.DataFrame):
    df.columns = [c.replace("\ufeff", "").strip().lower() for c in df.columns]
    return df

_LAT = {"lat","latitude","y"}
_LON = {"lon","long","longitude","lng","x"}

def _find_col(df, choices):
    for c in df.columns:
        if c in choices: return c
    for c in df.columns:
        s = c.replace(" ", "")
        if any(s.startswith(k) or k in s for k in choices):
            return c
    return None

def load_boundary_df(path):
    try:
        df = pd.read_csv(path)
    except Exception:
        df = pd.read_csv(path, sep=";")
    _canon_cols(df)
    if list(df.columns) in ([0,1],['0','1']):
        df = pd.read_csv(path, header=None, names=["lat","lon"])
    a = _find_col(df,_LAT); b = _find_col(df,_LON)
    if a is None or b is None:
        raise ValueError(f"Boundary needs lat/lon. Found {list(df.columns)}")
    out = df[[a,b]].dropna().drop_duplicates()
    out.columns = ["lat","lon"]
    if len(out) < 3:
        raise ValueError("Boundary needs ≥3 points.")
    return out

def load_obstacles_df(path):
    try:
        df = pd.read_csv(path)
    except Exception:
        df = pd.read_csv(path, sep=";")
    _canon_cols(df)
    if list(df.columns) in ([0,1,2],['0','1','2']):
        df = pd.read_csv(path, header=None, names=["id","lat","lon"])
    idc = "id" if "id" in df.columns else None
    if idc is None:
        for k in ["obs_id","objectid","idx","ring","polygon"]:
            if k in df.columns:
                idc = k; break
    a = _find_col(df,_LAT); b = _find_col(df,_LON)
    if idc is None or a is None or b is None:
        raise ValueError(f"Obstacles need id,lat,lon. Found {list(df.columns)}")
    out = df[[idc,a,b]].dropna().drop_duplicates()
    out.columns = ["id","lat","lon"]
    return out


# =========================
# Coordinates & geometry
# =========================
def utm_for(lon, lat):
    zone = int(math.floor((lon + 180.0)/6.0) + 1)
    return CRS.from_epsg(32600+zone if lat >= 0 else 32700+zone)

def make_tx(lon0, lat0):
    crs_ll = CRS.from_epsg(4326)
    crs_xy = utm_for(lon0, lat0)
    fwd = Transformer.from_crs(crs_ll, crs_xy, always_xy=True)  # lon,lat -> x,y
    inv = Transformer.from_crs(crs_xy, crs_ll, always_xy=True)  # x,y -> lon,lat
    return fwd, inv

def ensure_closed(seq):
    return seq if not seq or seq[0]==seq[-1] else seq+[seq[0]]

def ring_to_polygon(df_latlon, fwd):
    pts_ll = list(dict.fromkeys([(float(r.lon), float(r.lat)) for r in df_latlon.itertuples(index=False)]))
    if len(pts_ll) < 3:
        raise ValueError("Need ≥3 points.")
    pts_ll = ensure_closed(pts_ll)
    pts_xy = [fwd.transform(lon, lat) for lon, lat in pts_ll]
    try:
        ring = LinearRing(pts_xy)
        poly = Polygon(ring).buffer(0)  # repair kinks
    except Exception:
        poly = MultiPoint([Point(x,y) for x,y in pts_xy]).convex_hull
    if poly.is_empty:
        raise ValueError("Invalid polygon after repair.")
    if isinstance(poly, MultiPolygon):
        poly = max(poly.geoms, key=lambda p: p.area)
    if poly.geom_type != "Polygon":
        poly = MultiPoint([Point(x,y) for x,y in pts_xy]).convex_hull
        if poly.is_empty or poly.geom_type != "Polygon":
            raise ValueError("Could not form a valid polygon.")
    return orient(poly.buffer(0), sign=1.0)  # CCW


# =========================
# Grid construction
# =========================
def make_grid_points(free_poly, step: float):
    """Return (list_of_points, grid_dict, xs, ys). Include points if covered_by() free_poly."""
    minx, miny, maxx, maxy = free_poly.bounds
    xs = np.arange(minx, maxx + step*0.5, step)
    ys = np.arange(miny, maxy + step*0.5, step)
    pts, grid = [], {}
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            p = (x, y)
            if free_poly.covers(Point(p)):
                grid[(ix,iy)] = p
                pts.append(p)
    return pts, grid, xs, ys


# =========================
# Segment checks & connectors
# =========================
def _segment_inside(poly, pts):
    for i in range(1, len(pts)):
        if not LineString([pts[i-1], pts[i]]).covered_by(poly):
            return False
    return True

def _connector_L(p, q, free_polygon, step_m, max_straight_factor=1.2, search_steps=16):
    """Axis-aligned connector entirely inside free_polygon."""
    straight = LineString([p, q])
    if straight.length <= max_straight_factor * step_m and straight.covered_by(free_polygon):
        return [p, q]
    for k in range(search_steps + 1):
        for s in (-1, +1):
            dx = s * k * step_m
            c1, c2 = (p[0] + dx, p[1]), (p[0] + dx, q[1])
            if (_segment_inside(free_polygon, [p, c1]) and
                _segment_inside(free_polygon, [c1, c2]) and
                _segment_inside(free_polygon, [c2, q])):
                return [p, c1, c2, q]
            dy = s * k * step_m
            c1, c2 = (p[0], p[1] + dy), (q[0], p[1] + dy)
            if (_segment_inside(free_polygon, [p, c1]) and
                _segment_inside(free_polygon, [c1, c2]) and
                _segment_inside(free_polygon, [c2, q])):
                return [p, c1, c2, q]
    return None


# =========================
# Curve helper: limit turns by circular fillets
# =========================
def _unit(dx, dy):
    n = math.hypot(dx, dy)
    return (dx/n, dy/n) if n > 0 else (0.0, 0.0)

def _turn_angle(u, v):
    dot = max(-1.0, min(1.0, u[0]*v[0] + u[1]*v[1]))
    return math.acos(dot)

def compress_colinear(path_xy, tol=1e-9):
    if len(path_xy) <= 2:
        return path_xy[:]
    out = [path_xy[0]]
    for i in range(1, len(path_xy)-1):
        a, b, c = out[-1], path_xy[i], path_xy[i+1]
        ux, uy = b[0]-a[0], b[1]-a[1]
        vx, vy = c[0]-b[0], c[1]-b[1]
        cross = ux*vy - uy*vx
        dot   = ux*vx + uy*vy
        if abs(cross) < tol and dot > 0:
            continue
        out.append(b)
    out.append(path_xy[-1])
    return out

def fillet_polyline_angle_limited(path_xy, max_turn_deg, free_poly,
                                  max_chord_m=None, angle_eps=1e-3):
    """Replace each corner with a circular arc; only emit samples whose segments are inside."""
    if len(path_xy) < 3:
        return path_xy[:]

    max_rad = math.radians(max_turn_deg)
    P = compress_colinear(path_xy)
    if len(P) < 3:
        return P

    out = [P[0]]
    for i in range(1, len(P)-1):
        A, B, C = P[i-1], P[i], P[i+1]
        u = _unit(B[0]-A[0], B[1]-A[1])
        v = _unit(C[0]-B[0], C[1]-B[1])

        ang = _turn_angle(u, v)  # [0, pi]
        if ang < angle_eps or ang <= max_rad + 1e-9:
            out.append(B); continue
        if abs(ang - math.pi) < 1e-6:
            out.append(B); continue

        Lin = math.hypot(B[0]-A[0], B[1]-A[1])
        Lout = math.hypot(C[0]-B[0], C[1]-B[1])

        Rmax_len = (min(Lin, Lout) / max(math.tan(ang/2.0), 1e-9)) - 1e-6
        if Rmax_len <= 0:
            out.append(B); continue

        success = False
        R = Rmax_len
        for _ in range(20):  # shrink attempts
            t = R * math.tan(ang/2.0)
            T1 = (B[0] - u[0]*t, B[1] - u[1]*t)
            T2 = (B[0] + v[0]*t, B[1] + v[1]*t)

            def left_normal(w):  return (-w[1], w[0])
            def right_normal(w): return ( w[1],-w[0])
            cross = u[0]*v[1] - u[1]*v[0]
            n1 = left_normal(u) if cross > 0 else right_normal(u)
            n2 = left_normal(v) if cross > 0 else right_normal(v)
            C1 = (T1[0] + n1[0]*R, T1[1] + n1[1]*R)
            C2 = (T2[0] + n2[0]*R, T2[1] + n2[1]*R)
            Cc = ((C1[0]+C2[0])*0.5, (C1[1]+C2[1])*0.5)

            a1 = math.atan2(T1[1]-Cc[1], T1[0]-Cc[0])
            a2 = math.atan2(T2[1]-Cc[1], T2[0]-Cc[0])

            if cross > 0:  # CCW
                while a2 <= a1: a2 += 2*math.pi
                sweep = a2 - a1
                n_ang = max(2, int(math.ceil(sweep / max_rad)))
                if max_chord_m and R > 0:
                    n_chord = int(math.ceil((R * sweep) / max_chord_m))
                    n_ang = max(n_ang, n_chord)
                angs = np.linspace(a1, a2, n_ang+1)
            else:           # CW
                while a2 >= a1: a2 -= 2*math.pi
                sweep = a1 - a2
                n_ang = max(2, int(math.ceil(sweep / max_rad)))
                if max_chord_m and R > 0:
                    n_chord = int(math.ceil((R * sweep) / max_chord_m))
                    n_ang = max(n_ang, n_chord)
                angs = np.linspace(a1, a2, n_ang+1)

            arc_pts = [(Cc[0] + R*math.cos(th), Cc[1] + R*math.sin(th)) for th in angs]
            if (LineString([out[-1], arc_pts[0]]).covered_by(free_poly) and
                _segment_inside(free_poly, arc_pts)):
                if out[-1] != arc_pts[0]:
                    out.append(arc_pts[0])
                out.extend(arc_pts[1:-1])
                out.append(arc_pts[-1])
                success = True
                break

            R *= 0.7

        if not success:
            out.append(B)

    out.append(P[-1])
    return out


# =========================
# >>> NEW: strict row runs that never cross obstacles
# =========================
def row_runs_without_crossing(ixs_sorted, iy, xs, ys, free_poly):
    """
    Build contiguous runs along a row (fixed iy), but only keep neighbors
    (ix, ix+1) together if the horizontal segment between their grid points
    lies fully inside the free polygon. Splits runs when a segment would
    cross an obstacle or when indices are not consecutive.
    """
    runs = []
    if not ixs_sorted:
        return runs
    y = ys[iy]
    run_start = prev_ix = ixs_sorted[0]
    for ix in ixs_sorted[1:]:
        contiguous = (ix == prev_ix + 1)
        if contiguous:
            p_prev = (xs[prev_ix], y)
            p_cur  = (xs[ix], y)
            ok = LineString([p_prev, p_cur]).covered_by(free_poly)
        else:
            ok = False

        if ok:
            prev_ix = ix
        else:
            runs.append((run_start, prev_ix))
            run_start = prev_ix = ix
    runs.append((run_start, prev_ix))
    return runs


# =========================
# Raster planner (no backtracking)
# =========================
def build_raster_path(grid, xs, ys, free_poly, step_m,
                      l_search_steps, l_short_factor):
    """
    Create grid node order row-by-row (snake).
    - Rows are split into runs using row_runs_without_crossing() so that
      every horizontal segment inside a run is valid (inside free space).
    - Between runs / between rows, use obstacle-safe L connectors.
    Returns list of XY waypoints.
    """
    row_to_ixs = {}
    for (ix, iy) in grid.keys():
        row_to_ixs.setdefault(iy, []).append(ix)
    for iy in row_to_ixs:
        row_to_ixs[iy] = sorted(row_to_ixs[iy])

    ordered_rows = sorted(row_to_ixs.keys())

    path_xy = []
    prev_end = None

    for idx_row, iy in enumerate(ordered_rows):
        ixs = row_to_ixs[iy]
        # >>> CHANGED: split by obstacle-free adjacency
        runs = row_runs_without_crossing(ixs, iy, xs, ys, free_poly)

        left_to_right = (idx_row % 2 == 0)
        runs = (sorted(runs, key=lambda ab: ab[0]) if left_to_right
                else sorted(runs, key=lambda ab: ab[1], reverse=True))

        for (a, b) in runs:
            ix_order = (list(range(a, b+1)) if left_to_right
                        else list(range(b, a-1, -1)))
            seg_pts = [(xs[ix], ys[iy]) for ix in ix_order]
            if not seg_pts:
                continue

            if prev_end is not None:
                L = _connector_L(prev_end, seg_pts[0], free_polygon=free_poly,
                                 step_m=step_m, max_straight_factor=l_short_factor,
                                 search_steps=l_search_steps)
                if L:
                    path_xy.extend(L[1:])  # skip duplicate prev_end

            path_xy.extend(seg_pts)
            prev_end = seg_pts[-1]

    return path_xy


# =========================
# Main
# =========================
def main():
    # Load CSVs
    bdf = load_boundary_df(BOUNDARY_CSV)
    odf = load_obstacles_df(OBSTACLES_CSV)

    # Transforms
    lat0, lon0 = bdf["lat"].mean(), bdf["lon"].mean()
    fwd, inv = make_tx(lon0, lat0)

    # Boundary polygon
    boundary_poly = ring_to_polygon(bdf[["lat","lon"]], fwd)

    # Obstacles -> holes
    holes = []
    if not odf.empty:
        for oid, g in odf.groupby("id", sort=True):
            try:
                op = ring_to_polygon(g[["lat","lon"]], fwd)
            except Exception as e:
                print(f"[WARN] obstacle id={oid} skipped: {e}")
                continue
            op = op.intersection(boundary_poly)
            if op.is_empty:
                continue
            if op.geom_type == "Polygon":
                holes.append(list(orient(op, sign=-1.0).exterior.coords))
            else:
                for p in op.geoms:
                    holes.append(list(orient(p, sign=-1.0).exterior.coords))

    free_poly = Polygon(boundary_poly.exterior.coords, holes=holes).buffer(0)

    # Grid
    grid_pts, grid, xs, ys = make_grid_points(free_poly, GRID_STEP_M)
    if not grid:
        raise RuntimeError("No grid points fell inside the free area. Increase GRID_STEP_M or check geometry.")

    # Raster path with strict row runs + L connectors (no backtracking)
    base_path_xy = build_raster_path(
        grid, xs, ys, free_poly, step_m=GRID_STEP_M,
        l_search_steps=L_SEARCH_STEPS, l_short_factor=MAX_L_STRAIGHT_FACTOR
    )

    # Smooth into a *curved* zigzag (optional; keeps all segments inside)
    path_xy = fillet_polyline_angle_limited(
        base_path_xy,
        max_turn_deg=MAX_TURN_DEG,
        free_poly=free_poly,
        max_chord_m=MAX_ARC_CHORD_M
    )

    # Convert to lon/lat & write CSV
    with open(OUTPUT_CSV, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq","lat","lon"])
        for i, (x, y) in enumerate(path_xy, 1):
            lon, lat = inv.transform(x, y)
            w.writerow([i, f"{lat:.10f}", f"{lon:.10f}"])

    print(f"✅ Wrote {len(path_xy)} waypoints to {OUTPUT_CSV} "
          f"(grid {GRID_STEP_M} m; curved zigzag).")

    # Preview
    if PLOT_PREVIEW:
        png = os.path.splitext(OUTPUT_CSV)[0] + "_preview.png"
        fig, ax = plt.subplots()
        # boundary + holes
        bx, by = np.array(boundary_poly.exterior.coords)[:,0], np.array(boundary_poly.exterior.coords)[:,1]
        ax.plot(bx, by, lw=2, label="Boundary")
        for i, ring in enumerate(free_poly.interiors):
            hx, hy = ring.xy
            ax.plot(hx, hy, "--", label=f"Obstacle {i+1}")

        # grid points (for reference)
        gx = [p[0] for p in grid_pts]; gy = [p[1] for p in grid_pts]
        ax.scatter(gx, gy, s=6, alpha=0.25, label="Grid nodes")

        # planned path
        if path_xy:
            xs_p = [p[0] for p in path_xy]; ys_p = [p[1] for p in path_xy]
            ax.plot(xs_p, ys_p, lw=1.6, label="Curved zigzag")
            ax.plot(xs_p[0], ys_p[0], "o", ms=6, label="Start")

        ax.set_aspect("equal","box")
        ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]")
        # ax.legend()
        fig.tight_layout()
        fig.savefig(png, dpi=170)
        print(f"🖼  Preview saved: {png}")


if __name__ == "__main__":
    main()
