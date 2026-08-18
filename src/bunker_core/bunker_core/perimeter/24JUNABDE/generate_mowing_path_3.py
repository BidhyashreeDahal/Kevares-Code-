#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Create parallel grid rows inside a field polygon while avoiding obstacle polygons.
For any row cut by an obstacle, insert a shortest-path detour that runs along the
obstacle's exterior boundary (never inside the obstacle).
- Inputs (lat/lon):
    boundary_csv: perimeter of the whole area (single polygon)
    obstacles_csv: vertices of obstacle polygons with an 'id' column
- Outputs:
    grid_rows_segments.csv      (#row, seg_idx, x1,y1,x2,y2 in meters; also lat/lon)
    waypoints_3.csv             (seq,lat,lon) sampled along valid segments+detours
    preview.png                 quick visualization (meters)

Install:
  pip install pandas shapely pyproj numpy matplotlib
"""

import os
import math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from shapely.geometry import Polygon, LineString, MultiPolygon, Point, LinearRing
from shapely.ops import unary_union, nearest_points
from shapely.geometry.polygon import orient
from pyproj import CRS, Transformer

# ===================== USER CONFIG =====================
BOUNDARY_CSV  = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/gps_data.csv"
OBSTACLES_CSV = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/obstacles_polygons.csv"

ROW_SPACING_M     = 0.60    # distance between adjacent rows (meters)
WAYPOINT_STEP_M   = 1.00    # spacing of sampled points along segments (meters)
DETOUR_STEP_M     = 0.50    # spacing of samples along obstacle boundary detours (meters)
SNAP_TOL_M        = 0.25    # endpoint must be within this distance to obstacle exterior
GRID_ANGLE_DEG    = 0.0     # 0 = rows ~vertical; 90 = rows ~horizontal
AUTO_ALIGN        = True    # set True to auto-pick angle from field shape

OUT_DIR = "waypoints_3"
# =======================================================


def autodetect_utm_epsg(lat, lon):
    zone = int((lon + 180) // 6) + 1
    return (32600 if lat >= 0 else 32700) + zone


def load_boundary(csv_path):
    df = pd.read_csv(csv_path)
    cols = {c.lower(): c for c in df.columns}
    lat_col = cols.get("lat") or cols.get("latitude")
    lon_col = cols.get("lon") or cols.get("longitude")
    if lat_col is None or lon_col is None:
        raise ValueError("Boundary CSV needs columns named lat/lon or Latitude/Longitude.")
    coords = list(zip(df[lon_col].to_numpy().tolist(), df[lat_col].to_numpy().tolist()))
    if coords[0] != coords[-1]:
        coords.append(coords[0])  # close
    return coords


def load_obstacles(csv_path):
    df = pd.read_csv(csv_path)
    needed = {"id", "lat", "lon"}
    if not needed.issubset({c.lower() for c in df.columns}):
        raise ValueError("Obstacles CSV must have columns: id, lat, lon.")
    df = df.rename(columns={c: c.lower() for c in df.columns})
    obstacles = []
    for oid, group in df.groupby("id"):
        pts = list(zip(group["lon"].to_numpy().tolist(), group["lat"].to_numpy().tolist()))
        if pts and pts[0] != pts[-1]:
            pts.append(pts[0])
        obstacles.append((int(oid), pts))
    return obstacles


def make_transformers(boundary_lonlat):
    lons = [p[0] for p in boundary_lonlat]
    lats = [p[1] for p in boundary_lonlat]
    lat_c = sum(lats) / len(lats)
    lon_c = sum(lons) / len(lons)
    epsg = autodetect_utm_epsg(lat_c, lon_c)
    wgs84 = CRS.from_epsg(4326)
    utm   = CRS.from_epsg(epsg)
    fwd = Transformer.from_crs(wgs84, utm, always_xy=True).transform
    inv = Transformer.from_crs(utm, wgs84, always_xy=True).transform
    return fwd, inv, epsg


def to_xy_polygon(lonlat_coords, fwd):
    if not lonlat_coords:
        raise ValueError("Empty coordinate list for polygon.")
    if lonlat_coords[0] != lonlat_coords[-1]:
        lonlat_coords = lonlat_coords + [lonlat_coords[0]]
    xy = [fwd(lon, lat) for (lon, lat) in lonlat_coords]
    raw = Polygon(xy)
    geom = raw.buffer(0)  # robust "make valid"
    if geom.is_empty:
        raise ValueError("Polygon became empty after validity fix.")
    if isinstance(geom, MultiPolygon):
        geom = max(geom.geoms, key=lambda g: g.area)
    return orient(geom, sign=1.0)  # CCW exterior


def field_minus_obstacles(field_poly, obstacle_polys):
    if not obstacle_polys:
        return field_poly
    union_obs = unary_union(obstacle_polys)
    return field_poly.difference(union_obs)


def auto_align_angle_deg(polygon_xy):
    if isinstance(polygon_xy, MultiPolygon):
        polygon_xy = max(polygon_xy.geoms, key=lambda g: g.area)
    ext = list(polygon_xy.exterior.coords)
    max_len = 0.0
    best_angle = 0.0
    for i in range(len(ext) - 1):
        x1, y1 = ext[i]
        x2, y2 = ext[i + 1]
        dx, dy = x2 - x1, y2 - y1
        seg_len = math.hypot(dx, dy)
        if seg_len > max_len:
            max_len = seg_len
            best_angle = math.degrees(math.atan2(dy, dx))
    return (best_angle + 90.0) % 180.0


def make_parallel_lines(bounds, spacing, angle_deg, margin=2.0):
    minx, miny, maxx, maxy = bounds
    width = (maxx - minx) + 2 * margin
    height = (maxy - miny) + 2 * margin
    cx = (minx + maxx) * 0.5
    cy = (miny + maxy) * 0.5

    num = int(math.ceil(width / spacing)) + 4
    lines = []
    x0 = cx - (num // 2) * spacing

    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)

    def rot(px, py):
        dx, dy = px - cx, py - cy
        rx = cx + (dx * ca - dy * sa)
        ry = cy + (dx * sa + dy * ca)
        return (rx, ry)

    for i in range(num):
        x = x0 + i * spacing
        seg_local = [(x, cy - height), (x, cy + height)]
        p1 = rot(*seg_local[0])
        p2 = rot(*seg_local[1])
        lines.append(LineString([p1, p2]))
    return lines


# -------- detour helpers (walk along obstacle boundary) --------

def shortest_ring_arc_points(ring_ls: LineString, s1: float, s2: float, step: float):
    """
    Sample the shorter arc along a closed ring LineString from s1 to s2.
    Returns list of (x,y) including start and end points.
    """
    L = ring_ls.length
    if L == 0:
        return [tuple(ring_ls.interpolate(s1).coords[0]), tuple(ring_ls.interpolate(s2).coords[0])]

    # Normalize s to [0, L)
    s1 = s1 % L
    s2 = s2 % L

    delta = s2 - s1
    # Map delta to (-L/2, L/2]
    if delta > L/2:
        delta -= L
    elif delta <= -L/2:
        delta += L

    total = abs(delta)
    direction = 1.0 if delta >= 0 else -1.0

    n = max(1, int(math.floor(total / max(step, 1e-6))))
    pts = []
    for k in range(n + 1):
        s = (s1 + direction * min(k * step, total)) % L
        pts.append(tuple(ring_ls.interpolate(s).coords[0]))
    # Ensure end exactly at s2
    pts[-1] = tuple(ring_ls.interpolate(s2).coords[0])
    return pts


def find_obstacle_for_gap(pA, pB, obstacle_polys, tol):
    """
    Find the obstacle whose exterior is close to both endpoints (within tol).
    Returns (polygon, ring LineString, sA, sB) or (None, None, None, None).
    """
    PA = Point(pA)
    PB = Point(pB)
    best = None
    best_sum = float("inf")
    for poly in obstacle_polys:
        ring_ls = LineString(list(poly.exterior.coords))
        dA = ring_ls.distance(PA)
        dB = ring_ls.distance(PB)
        if dA <= tol and dB <= tol:
            if dA + dB < best_sum:
                sA = ring_ls.project(PA)
                sB = ring_ls.project(PB)
                best = (poly, ring_ls, sA, sB)
                best_sum = dA + dB
    if best is None:
        return None, None, None, None
    return best


def sample_segment_points(seg: LineString, step):
    length = seg.length
    if length < 1e-6:
        return [tuple(seg.coords[0]), tuple(seg.coords[-1])]
    n = max(2, int(math.floor(length / step)) + 1)
    pts = []
    for k in range(n):
        d = min(k * step, length)
        pts.append(tuple(seg.interpolate(d).coords[0]))
    return pts


def sample_rows_with_detours(free_area, obstacle_polys, lines, step_m, detour_step_m, tol_m):
    """
    Intersect each line with free_area to get segments. For consecutive segments
    split by an obstacle, connect their touching endpoints via the shortest arc
    along that obstacle's exterior. Returns (segments_by_row, waypoints_xy).
    """
    segments_by_row = []
    waypoints = []
    reverse = False  # boustrophedon

    for L in lines:
        inter = free_area.intersection(L)

        segs = []
        if inter.is_empty:
            segments_by_row.append([])
            continue
        if inter.geom_type == "LineString":
            segs = [inter]
        elif inter.geom_type == "MultiLineString":
            segs = list(inter.geoms)
        else:
            segs = [g for g in getattr(inter, "geoms", []) if g.geom_type == "LineString"]

        # Sort for consistent order along the line (by start y then x)
        segs.sort(key=lambda s: (s.coords[0][1], s.coords[0][0]))
        segments_by_row.append(segs)

        row_pts = []
        for i, seg in enumerate(segs):
            # Add this segment's samples
            row_pts.extend(sample_segment_points(seg, step_m))

            # If there's a gap to the next segment, add a detour
            if i < len(segs) - 1:
                next_seg = segs[i + 1]
                endA = seg.coords[-1]
                startB = next_seg.coords[0]

                poly, ring_ls, sA, sB = find_obstacle_for_gap(endA, startB, obstacle_polys, tol_m)
                if poly is not None:
                    # walk the shorter arc on the obstacle exterior
                    arc_pts = shortest_ring_arc_points(ring_ls, sA, sB, detour_step_m)
                    # Avoid duplicate consecutive points
                    if row_pts and arc_pts:
                        if tuple(row_pts[-1]) == tuple(arc_pts[0]):
                            arc_pts = arc_pts[1:]
                    row_pts.extend(arc_pts)
                else:
                    # No matching obstacle found (e.g., gap due to field boundary) — connect directly
                    connector = LineString([endA, startB])
                    conn_pts = sample_segment_points(connector, step_m)
                    if row_pts and conn_pts:
                        if tuple(row_pts[-1]) == tuple(conn_pts[0]):
                            conn_pts = conn_pts[1:]
                    row_pts.extend(conn_pts)

        # Alternate row direction for boustrophedon path
        if reverse:
            row_pts.reverse()
        reverse = not reverse

        waypoints.extend(row_pts)

    return segments_by_row, waypoints


def write_segments_csv(segments_by_row, inv, out_csv):
    rows = []
    for r, segs in enumerate(segments_by_row):
        for i, s in enumerate(segs):
            (x1, y1), (x2, y2) = list(s.coords)
            lon1, lat1 = inv(x1, y1)
            lon2, lat2 = inv(x2, y2)
            rows.append({
                "row": r, "segment": i,
                "x1_m": x1, "y1_m": y1, "x2_m": x2, "y2_m": y2,
                "lat1": lat1, "lon1": lon1, "lat2": lat2, "lon2": lon2
            })
    pd.DataFrame(rows).to_csv(out_csv, index=False)


def write_waypoints_csv(waypoints_xy, inv, out_csv):
    rows = []
    for idx, (x, y) in enumerate(waypoints_xy):
        lon, lat = inv(x, y)
        rows.append({"seq": idx, "lat": lat, "lon": lon})
    pd.DataFrame(rows).to_csv(out_csv, index=False)


def quick_plot(field_poly, obstacles, free_area, segments_by_row, waypoints_xy, out_png):
    fig, ax = plt.subplots(figsize=(8, 8))

    # Field outline
    if isinstance(field_poly, MultiPolygon):
        for g in field_poly.geoms:
            fx, fy = g.exterior.xy
            ax.plot(fx, fy, linewidth=2)
    else:
        fx, fy = field_poly.exterior.xy
        ax.plot(fx, fy, linewidth=2)

    # Obstacles
    for op in obstacles:
        if op.is_empty:
            continue
        if op.geom_type == "Polygon":
            ox, oy = op.exterior.xy
            ax.fill(ox, oy, alpha=0.3)
        elif op.geom_type == "MultiPolygon":
            for g in op.geoms:
                ox, oy = g.exterior.xy
                ax.fill(ox, oy, alpha=0.3)

    # Free area outline
    if isinstance(free_area, Polygon):
        gx, gy = free_area.exterior.xy
        ax.plot(gx, gy, linestyle="--", linewidth=1)
        for hole in list(free_area.interiors):
            hx, hy = hole.xy
            ax.plot(hx, hy, linestyle="--", linewidth=0.8)
    elif isinstance(free_area, MultiPolygon):
        for g in free_area.geoms:
            gx, gy = g.exterior.xy
            ax.plot(gx, gy, linestyle="--", linewidth=1)

    # Segments
    for segs in segments_by_row:
        for s in segs:
            xs, ys = s.xy
            ax.plot(xs, ys, linewidth=1)

    # Waypoints (including detours)
    if waypoints_xy:
        xs = [p[0] for p in waypoints_xy]
        ys = [p[1] for p in waypoints_xy]
        ax.scatter(xs, ys, s=6)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("meters (UTM X)")
    ax.set_ylabel("meters (UTM Y)")
    ax.set_title("Grid rows with obstacle detours")
    fig.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main():
    # --- load lat/lon ---
    boundary_lonlat = load_boundary(BOUNDARY_CSV)
    obstacles_ll = load_obstacles(OBSTACLES_CSV)

    # --- transformers ---
    fwd, inv, epsg = make_transformers(boundary_lonlat)
    print(f"[INFO] Using local projection EPSG:{epsg}")

    # --- to XY polygons ---
    field_poly = to_xy_polygon(boundary_lonlat, fwd)                # Polygon
    obstacle_polys = [to_xy_polygon(ll, fwd) for (_oid, ll) in obstacles_ll]

    # --- free area ---
    free_area = field_minus_obstacles(field_poly, obstacle_polys)

    # --- orientation (angle) ---
    angle_deg = auto_align_angle_deg(field_poly) if AUTO_ALIGN else GRID_ANGLE_DEG
    print(f"[INFO] Grid angle (deg): {angle_deg:.2f}")

    # --- build lines and clip + detours ---
    lines = make_parallel_lines(free_area.bounds, ROW_SPACING_M, angle_deg)
    segments_by_row, waypoints_xy = sample_rows_with_detours(
        free_area, obstacle_polys, lines, WAYPOINT_STEP_M, DETOUR_STEP_M, SNAP_TOL_M
    )

    # --- outputs ---
    os.makedirs(OUT_DIR, exist_ok=True)
    seg_csv = os.path.join(OUT_DIR, "grid_rows_segments.csv")
    wp_csv  = os.path.join(OUT_DIR, "waypoints_3.csv")
    png_out = os.path.join(OUT_DIR, "preview.png")

    write_segments_csv(segments_by_row, inv, seg_csv)
    write_waypoints_csv(waypoints_xy, inv, wp_csv)
    quick_plot(field_poly, obstacle_polys, free_area, segments_by_row, waypoints_xy, png_out)

    total_pts = len(waypoints_xy)
    print(f"✅ Wrote {total_pts} waypoints (with detours) to: {wp_csv}")
    print(f"✅ Row segments saved to:                       {seg_csv}")
    print(f"🖼️  Preview saved to:                           {png_out}")


if __name__ == "__main__":
    main()
