#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
generate_mowing_path_2.py
Grid-based coverage with NO safety distance. Consecutive points are connected
only if their straight segment lies entirely inside the free area (boundary minus obstacles).

Outputs:
  - waypoints.csv        (seq,lat,lon)
  - waypoints_preview.png  (meters)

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
OUTPUT_CSV    = "waypoints.csv"

GRID_STEP_M       = 0.8 #0.60    # choose ≤ tool width to guarantee coverage
USE_8_CONNECTED   = True #False   # 4-neighbor (N,E,S,W). Set True to allow diagonals.
PLOT_PREVIEW      = True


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
def make_grid_points(free_poly: Polygon, step: float):
    """Return (list_of_points, grid_dict, xs, ys).
       Points are included if free_poly.covers(point) (on-boundary allowed)."""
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

def neighbor_dirs(use8=False):
    return ([(1,0),(-1,0),(0,1),(0,-1)] if not use8
            else [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)])

def build_adjacency(free_poly: Polygon, grid, use8=False):
    """Edge u->v exists iff the entire segment u-v is inside/on free_poly."""
    adj = {k: [] for k in grid}
    dirs = neighbor_dirs(use8)
    for (ix,iy), p in grid.items():
        for dx,dy in dirs:
            v_key = (ix+dx, iy+dy)
            q = grid.get(v_key)
            if q is None: 
                continue
            if free_poly.covers(LineString([p,q])):
                adj[(ix,iy)].append(v_key)
    return adj


# =========================
# Iterative DFS (no recursion)
# =========================
def dfs_iter_walk_from_seed(adj, seed, visited):
    """Return a depth-first *walk* path from seed; update visited set."""
    path = []
    stack = [(seed, iter(adj[seed]))]
    visited.add(seed)
    path.append(seed)
    while stack:
        u, nbr_it = stack[-1]
        try:
            v = next(nbr_it)
        except StopIteration:
            stack.pop()
            if stack:
                # backtrack to parent node (append parent's key)
                path.append(stack[-1][0])
            continue
        if v not in visited:
            visited.add(v)
            path.append(v)             # move to v
            stack.append((v, iter(adj[v])))
    return path

def walk_all_components(adj, preferred_start=None):
    """Cover *all* nodes (even if adjacency graph is disconnected)."""
    nodes = list(adj.keys())
    order = []
    if preferred_start in adj:
        order.append(preferred_start)
    order += [k for k in nodes if k != preferred_start]

    visited = set()
    full_path = []
    first = True
    for seed in order:
        if seed in visited:
            continue
        subpath = dfs_iter_walk_from_seed(adj, seed, visited)
        if not first:
            # separator between disconnected components (for plotting only)
            full_path.append(None)
        full_path.extend(subpath)
        first = False
    return full_path


# =========================
# Start selection
# =========================
def choose_start(grid, boundary_poly):
    bx, by = np.array(boundary_poly.exterior.coords)[:,0], np.array(boundary_poly.exterior.coords)[:,1]
    sw = (bx[np.argmin(bx+by)], by[np.argmin(bx+by)])
    best_key, best_d = None, 1e18
    for k, p in grid.items():
        d = math.hypot(p[0]-sw[0], p[1]-sw[1])
        if d < best_d:
            best_key, best_d = k, d
    return best_key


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

    # If the free area is multi-part, we’ll still cover all grid components via walk_all_components()
    # (we do NOT connect components through obstacles)
    if isinstance(free_poly, MultiPolygon):
        # Combine components into one MultiPolygon for grid inclusion;
        # adjacency may still be disconnected; walk_all_components() handles it.
        pass

    # Grid + adjacency
    grid_pts, grid, xs, ys = make_grid_points(free_poly, GRID_STEP_M)
    if not grid:
        raise RuntimeError("No grid points fell inside the free area. Reduce GRID_STEP_M.")

    adj = build_adjacency(free_poly, grid, use8=USE_8_CONNECTED)

    # Start near SW corner
    start_key = choose_start(grid, boundary_poly)
    if start_key is None:
        start_key = next(iter(grid.keys()))

    # Walk ALL components iteratively (no recursion limit)
    keys_path = walk_all_components(adj, preferred_start=start_key)

    # Map keys to XY (skip None separators)
    path_xy = [grid[k] for k in keys_path if k is not None]

    # Convert to lon/lat & write CSV
    with open(OUTPUT_CSV, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["seq","lat","lon"])
        for i, (x, y) in enumerate(path_xy, 1):
            lon, lat = inv.transform(x, y)
            w.writerow([i, f"{lat:.10f}", f"{lon:.10f}"])

    print(f"✅ Wrote {len(path_xy)} waypoints to {OUTPUT_CSV} (grid step {GRID_STEP_M} m).")

    # Preview
    if PLOT_PREVIEW:
        fig, ax = plt.subplots()
        bx, by = np.array(boundary_poly.exterior.coords)[:,0], np.array(boundary_poly.exterior.coords)[:,1]
        ax.plot(bx, by, lw=2, label="Boundary")
        for i, ring in enumerate(free_poly.interiors):
            hx, hy = ring.xy
            ax.plot(hx, hy, "--", label=f"Obstacle {i+1}")

        # plot grid points
        gx = [p[0] for p in grid_pts]; gy = [p[1] for p in grid_pts]
        ax.scatter(gx, gy, s=6, alpha=0.5, label="Grid points")

        # plot path
        xs_path = [p[0] for p in path_xy]; ys_path = [p[1] for p in path_xy]
        if xs_path:
            ax.plot(xs_path, ys_path, lw=1.2, label="Path")
            ax.plot(xs_path[0], ys_path[0], "o", ms=6, label="Start")

        ax.set_aspect("equal","box")
        ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]")
        #ax.legend()
        fig.tight_layout()
        fig.savefig(os.path.splitext(OUTPUT_CSV)[0] + "_preview.png", dpi=170)
        print(f" Preview saved: {os.path.splitext(OUTPUT_CSV)[0] + '_preview.png'}")


if __name__ == "__main__":
    main()
