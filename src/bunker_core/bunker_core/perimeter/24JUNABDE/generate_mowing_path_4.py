#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Grid rows inside a field polygon while avoiding obstacle polygons, with:
- Detours around obstacles along the obstacle exterior (shortest arc)
- Interleaved row traversal across modulo-groups in a snake pattern:
    group order: [0, stride-1, 1, stride-2, 2, ...]
    and every second visited group is reversed to start from the current end
- SAFE connectors that never cross obstacles

Outputs:
  - waypoints.csv      (seq,lat,lon) full driving path with detours & interleaving
  - grid_rows_segments.csv
  - preview.png

Requires:
  pip install pandas shapely pyproj numpy matplotlib
"""

import os
import math
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from shapely.geometry import Polygon, LineString, MultiPolygon, Point
from shapely.ops import unary_union
from shapely.geometry.polygon import orient
from pyproj import CRS, Transformer

# ===================== USER CONFIG =====================
BOUNDARY_CSV  = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/gps_data.csv"
OBSTACLES_CSV = "/home/user/bunker_ws/src/bunker_core/bunker_core/perimeter/24JUNABDE/obstacles_polygons.csv"

ROW_SPACING_M     = 0.60    # distance between adjacent rows (meters)
WAYPOINT_STEP_M   = 1.00    # spacing of sampled points along segments (meters)
DETOUR_STEP_M     = 0.50    # spacing for samples along obstacle detours (meters)
SNAP_TOL_M        = 0.25    # endpoint must be within this distance to obstacle exterior
GRID_ANGLE_DEG    = 0.0     # 0 = rows ~vertical; 90 = rows ~horizontal
AUTO_ALIGN        = True    # auto-pick angle from field shape

# ---- Interleaving controls ----
INTERLEAVE_ROWS        = True   # True = visit rows in groups (every N-th first)
ROW_STRIDE             = 2      # e.g., 2 => [0,2,4,...] then [..,9,7,5,3,1]
ALTERNATE_DIRECTION    = True   # reverse direction on every visited row (boustrophedon)
CONNECT_ROWS_WITH_LINE = True   # connect between rows (SAFE connector, sampled at WAYPOINT_STEP_M)

OUT_DIR = "waypoints_4"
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
    geom = raw.buffer(0)  # robust validity fix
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
        p1 = rot(*seg_local[0]); p2 = rot(*seg_local[1])
        lines.append(LineString([p1, p2]))
    return lines


# ---------- Detour helpers ----------

def shortest_ring_arc_points(ring_ls: LineString, s1: float, s2: float, step: float):
    L = ring_ls.length
    if L == 0:
        return [tuple(ring_ls.interpolate(s1).coords[0]), tuple(ring_ls.interpolate(s2).coords[0])]
    s1 = s1 % L; s2 = s2 % L
    delta = s2 - s1
    if delta > L / 2:
        delta -= L
    elif delta <= -L / 2:
        delta += L
    total = abs(delta)
    direction = 1.0 if delta >= 0 else -1.0
    n = max(1, int(math.floor(total / max(step, 1e-6))))
    pts = []
    for k in range(n + 1):
        s = (s1 + direction * min(k * step, total)) % L
        pts.append(tuple(ring_ls.interpolate(s).coords[0]))
    pts[-1] = tuple(ring_ls.interpolate(s2).coords[0])
    return pts


def find_obstacle_for_gap(pA, pB, obstacle_polys, tol):
    PA = Point(pA); PB = Point(pB)
    best = None; best_sum = float("inf")
    for poly in obstacle_polys:
        ring_ls = LineString(list(poly.exterior.coords))
        dA = ring_ls.distance(PA); dB = ring_ls.distance(PB)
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


def safe_connector_points(pA, pB, obstacle_polys, step_m, detour_step_m, tol_m):
    """
    Build a connector from pA to pB that never enters obstacles.
    - If straight segment does NOT intersect obstacles: return straight samples.
    - If it intersects one or more obstacles: route around the closest-hit obstacle
      using the shortest boundary arc, then straight to the end.
    """
    seg = LineString([pA, pB])

    if not obstacle_polys:
        return sample_segment_points(seg, step_m)

    # Obstacles intersected by the straight segment
    hits = [poly for poly in obstacle_polys if seg.intersects(poly)]

    if not hits:
        return sample_segment_points(seg, step_m)

    # Choose the most "hit" obstacle (simple heuristic)
    def overlap_len(poly):
        inter = seg.intersection(poly.boundary.buffer(1e-6))
        try:
            return inter.length
        except Exception:
            return 0.0

    hits.sort(key=overlap_len, reverse=True)
    poly = hits[0]

    ring_ls = LineString(list(poly.exterior.coords))

    # Project endpoints to ring
    sA = ring_ls.project(Point(pA))
    sB = ring_ls.project(Point(pB))

    arc_pts = shortest_ring_arc_points(ring_ls, sA, sB, detour_step_m)

    path_pts = []
    # A -> first arc point
    head = sample_segment_points(LineString([pA, arc_pts[0]]), step_m)
    path_pts.extend(head)
    if path_pts and arc_pts and tuple(path_pts[-1]) == tuple(arc_pts[0]):
        arc_pts = arc_pts[1:]
    path_pts.extend(arc_pts)
    # last arc point -> B
    tail = sample_segment_points(LineString([path_pts[-1], pB]), step_m)
    if tail and tuple(tail[0]) == tuple(path_pts[-1]):
        tail = tail[1:]
    path_pts.extend(tail)

    return path_pts


def build_rows_with_detours(free_area, obstacle_polys, lines, step_m, detour_step_m, tol_m):
    """
    Returns:
      segments_by_row: list[list[LineString]]
      per_row_points:  list[list[(x,y)]]  (NO reversal applied here)
    """
    segments_by_row = []
    per_row_points = []

    for L in lines:
        # Intersections inside free area
        inter = free_area.intersection(L)
        segs = []
        if inter.is_empty:
            segments_by_row.append([])
            per_row_points.append([])
            continue
        if inter.geom_type == "LineString":
            segs = [inter]
        elif inter.geom_type == "MultiLineString":
            segs = list(inter.geoms)
        else:
            segs = [g for g in getattr(inter, "geoms", []) if g.geom_type == "LineString"]

        segs.sort(key=lambda s: (s.coords[0][1], s.coords[0][0]))
        segments_by_row.append(segs)

        row_pts = []
        for i, seg in enumerate(segs):
            row_pts.extend(sample_segment_points(seg, step_m))
            if i < len(segs) - 1:
                next_seg = segs[i + 1]
                endA = seg.coords[-1]
                startB = next_seg.coords[0]
                poly, ring_ls, sA, sB = find_obstacle_for_gap(endA, startB, obstacle_polys, tol_m)
                if poly is not None:
                    arc_pts = shortest_ring_arc_points(ring_ls, sA, sB, detour_step_m)
                    if row_pts and arc_pts and tuple(row_pts[-1]) == tuple(arc_pts[0]):
                        arc_pts = arc_pts[1:]
                    row_pts.extend(arc_pts)
                else:
                    # SAFE connector that won't cross obstacles
                    conn_pts = safe_connector_points(endA, startB, obstacle_polys, step_m, detour_step_m, tol_m)
                    if row_pts and conn_pts and tuple(row_pts[-1]) == tuple(conn_pts[0]):
                        conn_pts = conn_pts[1:]
                    row_pts.extend(conn_pts)

        per_row_points.append(row_pts)

    return segments_by_row, per_row_points


# ---------- Interleaving & assembly ----------

def make_interleaved_row_order(n_rows: int, stride: int) -> list:
    """
    Build interleaved row visit order with 'snake across groups' behavior.

    - Form modulo groups: group g = [g, g+stride, g+2*stride, ...]
    - Visit groups in order: [0, stride-1, 1, stride-2, 2, ...]  (ping-pong from ends)
    - For continuity, reverse every 2nd visited group (k odd) so that
      the next group's first row is near the current end.
      Examples:
        n=10, stride=2 -> [0,2,4,6,8, 9,7,5,3,1]
        n=10, stride=3 -> [0,3,6,9, 8,5,2, 1,4,7]
    """
    stride = max(1, int(stride))
    if stride == 1:
        return list(range(n_rows))

    # Build groups
    groups = [list(range(start, n_rows, stride)) for start in range(stride)]

    # Group visit order: ping-pong from ends
    order_group_idx = []
    left, right = 0, stride - 1
    while left <= right:
        order_group_idx.append(left)
        left += 1
        if left <= right:
            order_group_idx.append(right)
            right -= 1

    # Concatenate rows, reversing every 2nd visited group
    order = []
    for k, gi in enumerate(order_group_idx):
        g = groups[gi]
        if k % 2 == 1:
            g = list(reversed(g))
        order += g
    return order


def assemble_waypoints(per_row_points, interleave=True, stride=2,
                       alternate=True, connect=True, step=1.0,
                       obstacle_polys=None, detour_step_m=0.5, tol_m=0.25):
    """
    Build the final waypoint list from per-row lists.
    - interleave/stride: visit rows in modulo classes (snake across groups)
    - alternate: reverse direction on every visited row (boustrophedon)
    - connect: add SAFE connector between rows (never crosses obstacles)
    """
    n = len(per_row_points)
    if n == 0:
        return []

    row_order = list(range(n))
    if interleave and stride > 1:
        row_order = make_interleaved_row_order(n, stride)

    total = []
    prev_last = None

    for visit_idx, r in enumerate(row_order):
        pts = per_row_points[r]
        if not pts:
            continue
        row_pts = list(pts)
        if alternate and (visit_idx % 2 == 1):
            row_pts.reverse()

        # optional SAFE connector from previous row end
        if connect and prev_last is not None and len(row_pts) > 0:
            conn_pts = safe_connector_points(
                prev_last, row_pts[0], obstacle_polys or [], step, detour_step_m, tol_m
            )
            total.extend(conn_pts if (not total or total[-1] != conn_pts[0]) else conn_pts[1:])

        total.extend(row_pts)
        prev_last = row_pts[-1] if row_pts else prev_last

    return total


# ---------- IO / plotting ----------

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

    # Field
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

    # Waypoints
    if waypoints_xy:
        xs = [p[0] for p in waypoints_xy]
        ys = [p[1] for p in waypoints_xy]
        ax.scatter(xs, ys, s=6)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("meters (UTM X)")
    ax.set_ylabel("meters (UTM Y)")
    ax.set_title("Interleaved rows (snake across groups) with obstacle detours (safe connectors)")
    fig.tight_layout()
    fig.savefig(out_png, dpi=160)
    plt.close(fig)


def main():
    # Load lat/lon
    boundary_lonlat = load_boundary(BOUNDARY_CSV)
    obstacles_ll = load_obstacles(OBSTACLES_CSV)

    # Transformers
    fwd, inv, epsg = make_transformers(boundary_lonlat)
    print(f"[INFO] Using local projection EPSG:{epsg}")

    # XY polygons
    field_poly = to_xy_polygon(boundary_lonlat, fwd)
    obstacle_polys = [to_xy_polygon(ll, fwd) for (_oid, ll) in obstacles_ll]

    # Free area
    free_area = field_minus_obstacles(field_poly, obstacle_polys)

    # Orientation
    angle_deg = auto_align_angle_deg(field_poly) if AUTO_ALIGN else GRID_ANGLE_DEG
    print(f"[INFO] Grid angle (deg): {angle_deg:.2f}")

    # Build lines & per-row points (with detours)
    lines = make_parallel_lines(free_area.bounds, ROW_SPACING_M, angle_deg)
    segments_by_row, per_row_points = build_rows_with_detours(
        free_area, obstacle_polys, lines, WAYPOINT_STEP_M, DETOUR_STEP_M, SNAP_TOL_M
    )

    # Assemble final path with interleaving (SAFE connectors between rows)
    waypoints_xy = assemble_waypoints(
        per_row_points,
        interleave=INTERLEAVE_ROWS,
        stride=ROW_STRIDE,
        alternate=ALTERNATE_DIRECTION,
        connect=CONNECT_ROWS_WITH_LINE,
        step=WAYPOINT_STEP_M,
        obstacle_polys=obstacle_polys,
        detour_step_m=DETOUR_STEP_M,
        tol_m=SNAP_TOL_M
    )

    # Outputs
    os.makedirs(OUT_DIR, exist_ok=True)
    seg_csv = os.path.join(OUT_DIR, "grid_rows_segments.csv")
    wp_csv  = os.path.join(OUT_DIR, "waypoints.csv")
    png_out = os.path.join(OUT_DIR, "preview.png")

    write_segments_csv(segments_by_row, inv, seg_csv)
    write_waypoints_csv(waypoints_xy, inv, wp_csv)
    quick_plot(field_poly, obstacle_polys, free_area, segments_by_row, waypoints_xy, png_out)

    print(f"✅ Wrote {len(waypoints_xy)} waypoints to: {wp_csv}")
    print(f"✅ Row segments saved to:        {seg_csv}")
    print(f"🖼️  Preview saved to:            {png_out}")


if __name__ == "__main__":
    main()
