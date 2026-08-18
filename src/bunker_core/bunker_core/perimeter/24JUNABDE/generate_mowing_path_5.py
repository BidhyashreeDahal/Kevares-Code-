#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Coverage with perimeter safety, two inner boundary loops (starting near previous end),
and zigzags that respect obstacle safety clearance.

- Obstacles are safety-inflated by OBSTACLE_SAFETY_M (clearance).
- Two inner boundary loops are traced at offsets ROW_SPACING_M and 2*ROW_SPACING_M.
  Each loop starts near where the prior loop ended (via nearest point & best direction),
  with SAFE connectors that never cross obstacles.
- Zigzags are generated inside the safety-cleared free area, excluding the outer band
  of width = NUM_INNER_LOOPS * ROW_SPACING_M (so they don't overlap the inner loops).

Final driving order:
    1) Inner loop #1  →  2) Inner loop #2  →  3) Zigzags (with safe connectors)

Outputs:
  - waypoints.csv      (seq,lat,lon)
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

ROW_SPACING_M       = 1.3    # distance between adjacent rows (meters)
OBSTACLE_SAFETY_M   = 1.3    # clearance around obstacles (default same as row spacing)
WAYPOINT_STEP_M     = 1.00    # sampling along straight segments
DETOUR_STEP_M       = 0.50    # sampling along detours on obstacle rings
SNAP_TOL_M          = 0.25    # how close segment endpoints must be to a ring to use ring-arc detour
GRID_ANGLE_DEG      = 0.0     # 0 = rows ~vertical; 90 = rows ~horizontal
AUTO_ALIGN          = True    # auto-pick angle from field shape

# ---- Interleaving controls for zigzags ----
INTERLEAVE_ROWS        = True
ROW_STRIDE             = 2
ALTERNATE_DIRECTION    = True
CONNECT_ROWS_WITH_LINE = True

# ---- Inner boundary loops ----
NUM_INNER_LOOPS = 2          # creates loops at k*ROW_SPACING_M, k=1..NUM_INNER_LOOPS

OUT_DIR = "waypoints_5"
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


# ---------- Utility helpers ----------

def geom_to_polygons(geom):
    if geom is None or geom.is_empty:
        return []
    if isinstance(geom, Polygon):
        return [geom]
    if isinstance(geom, MultiPolygon):
        return list(geom.geoms)
    return []


def exterior_rings_as_lines(geom):
    rings = []
    for poly in geom_to_polygons(geom):
        lr = poly.exterior
        rings.append(LineString(list(lr.coords)))
    return rings


def sample_segment_points(seg: LineString, step):
    length = seg.length
    if length < 1e-6:
        return [tuple(seg.coords[0])]
    n = max(2, int(math.floor(length / step)) + 1)
    pts = []
    for k in range(n):
        d = min(k * step, length)
        pts.append(tuple(seg.interpolate(d).coords[0]))
    return pts


def sample_ring_points(ring_ls: LineString, step):
    L = ring_ls.length
    if L < 1e-6:
        return [tuple(ring_ls.coords[0])]
    n = max(2, int(math.floor(L / step)) + 1)
    pts = []
    for k in range(n):
        d = min(k * step, L - 1e-9)  # avoid duplicating the start point
        pts.append(tuple(ring_ls.interpolate(d).coords[0]))
    return pts


# ---------- Detour / safe connectors ----------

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


def safe_connector_points(pA, pB, obstacle_polys, step_m, detour_step_m, tol_m):
    seg = LineString([pA, pB])
    obs_list = geom_to_polygons(unary_union(obstacle_polys)) if obstacle_polys else []
    if not obs_list or not any(seg.intersects(poly) for poly in obs_list):
        return sample_segment_points(seg, step_m)

    hits = [poly for poly in obs_list if seg.intersects(poly)]
    if not hits:
        return sample_segment_points(seg, step_m)

    def overlap_len(poly):
        inter = seg.intersection(poly.boundary.buffer(1e-6))
        try:
            return inter.length
        except Exception:
            return 0.0

    hits.sort(key=overlap_len, reverse=True)
    poly = hits[0]

    ring_ls = LineString(list(poly.exterior.coords))
    sA = ring_ls.project(Point(pA))
    sB = ring_ls.project(Point(pB))

    arc_pts = shortest_ring_arc_points(ring_ls, sA, sB, detour_step_m)

    path_pts = []
    head = sample_segment_points(LineString([pA, arc_pts[0]]), step_m)
    path_pts.extend(head)
    if path_pts and arc_pts and tuple(path_pts[-1]) == tuple(arc_pts[0]):
        arc_pts = arc_pts[1:]
    path_pts.extend(arc_pts)
    tail = sample_segment_points(LineString([path_pts[-1], pB]), step_m)
    if tail and tuple(tail[0]) == tuple(path_pts[-1]):
        tail = tail[1:]
    path_pts.extend(tail)

    return path_pts


# ---------- Building rows (zigzags) with detours ----------

def build_rows_with_detours(free_area, obstacle_polys, lines, step_m, detour_step_m, tol_m):
    segments_by_row = []
    per_row_points = []

    free_polys = free_area if isinstance(free_area, (Polygon, MultiPolygon)) else None
    if free_polys is None or free_polys.is_empty:
        return [], []

    for L in lines:
        inter = free_polys.intersection(L)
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
                    conn_pts = safe_connector_points(endA, startB, obstacle_polys, step_m, detour_step_m, tol_m)
                    if row_pts and conn_pts and tuple(row_pts[-1]) == tuple(conn_pts[0]):
                        conn_pts = conn_pts[1:]
                    row_pts.extend(conn_pts)

        per_row_points.append(row_pts)

    return segments_by_row, per_row_points


# ---------- Interleaving & assembly (zigzags) ----------

def make_interleaved_row_order(n_rows: int, stride: int) -> list:
    stride = max(1, int(stride))
    if stride == 1:
        return list(range(n_rows))

    groups = [list(range(start, n_rows, stride)) for start in range(stride)]

    order_group_idx = []
    left, right = 0, stride - 1
    while left <= right:
        order_group_idx.append(left)
        left += 1
        if left <= right:
            order_group_idx.append(right)
            right -= 1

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

        if connect and prev_last is not None and len(row_pts) > 0:
            conn_pts = safe_connector_points(
                prev_last, row_pts[0], obstacle_polys or [], step, detour_step_m, tol_m
            )
            total.extend(conn_pts if (not total or total[-1] != conn_pts[0]) else conn_pts[1:])

        total.extend(row_pts)
        prev_last = row_pts[-1] if row_pts else prev_last

    return total


# ---------- Inner boundary loops (start near previous end) ----------

def rotate_points_to_nearest(points, ref_point):
    """Rotate a closed polyline (points) so it starts at the point nearest to ref_point."""
    if not points:
        return points
    ref = Point(ref_point)
    dists = [ref.distance(Point(p)) for p in points]
    i0 = int(np.argmin(dists))
    return points[i0:] + points[:i0]


def connector_cost(p_from, pts_start, obstacle_polys, step, detour_step_m, tol_m):
    """Estimate cost of connecting p_from to pts_start[0] using safe connector (length)."""
    if not pts_start:
        return float("inf")
    conn = safe_connector_points(p_from, pts_start[0], obstacle_polys, step, detour_step_m, tol_m)
    if len(conn) < 2:
        return 0.0
    length = 0.0
    for a, b in zip(conn[:-1], conn[1:]):
        length += math.hypot(b[0]-a[0], b[1]-a[1])
    return length


def assemble_inner_loops(field_poly, obstacles_safety_union, k_levels, step,
                         obstacle_polys_for_connectors, detour_step_m, tol_m):
    """
    Build inner loops at offsets k*ROW_SPACING_M (k in k_levels).
    Each loop = exterior boundary(ies) of (field.buffer(-k*spacing) - obstacles_safety).
    Start of each loop is chosen to be near the previous loop's end, and direction
    (forward vs reversed) is chosen to minimize connector cost.
    """
    total = []
    prev_last = None

    for k in k_levels:
        inset = field_poly.buffer(-k * ROW_SPACING_M)
        if inset.is_empty:
            continue
        free_k = inset.difference(obstacles_safety_union)
        if free_k.is_empty:
            continue

        polys = geom_to_polygons(free_k)
        if not polys:
            continue

        # Visit polygons in descending area (outermost components first)
        polys_sorted = sorted(polys, key=lambda p: p.area, reverse=True)

        for poly in polys_sorted:
            ring = LineString(list(poly.exterior.coords))
            ring_pts = sample_ring_points(ring, step)

            if prev_last is not None and ring_pts:
                # Choose start index near prev_last
                ring_pts_near = rotate_points_to_nearest(ring_pts, prev_last)
                # Consider both forward and reversed orientations; pick cheaper connector
                forward_start = ring_pts_near
                reverse_start = list(reversed(ring_pts_near))
                c_fwd = connector_cost(prev_last, forward_start, obstacle_polys_for_connectors, step, detour_step_m, tol_m)
                c_rev = connector_cost(prev_last, reverse_start, obstacle_polys_for_connectors, step, detour_step_m, tol_m)
                chosen = forward_start if c_fwd <= c_rev else reverse_start

                conn = safe_connector_points(prev_last, chosen[0],
                                             obstacle_polys_for_connectors, step, detour_step_m, tol_m)
                total.extend(conn if (not total or total[-1] != conn[0]) else conn[1:])
                total.extend(chosen)
                prev_last = chosen[-1]
            else:
                # First loop: just append (no connector)
                total.extend(ring_pts)
                if ring_pts:
                    prev_last = ring_pts[-1]

    return total


# ---------- IO / plotting (ALL LINES, NO FILL/SCATTER) ----------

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


def _plot_polygon_lines(ax, geom, color, lw, label=None, dashed=False):
    if geom is None or geom.is_empty:
        return False
    plotted = False
    ls = "--" if dashed else "-"
    if isinstance(geom, Polygon):
        x, y = geom.exterior.xy
        ax.plot(x, y, ls, color=color, linewidth=lw, label=label)
        plotted = True
    elif isinstance(geom, MultiPolygon):
        first = True
        for g in geom.geoms:
            x, y = g.exterior.xy
            ax.plot(x, y, ls, color=color, linewidth=lw, label=(label if first else None))
            first = False
            plotted = True
    return plotted


def quick_plot(field_poly,
               raw_obstacles,                 # list[Polygon]
               obstacles_safety_union,        # Polygon/MultiPolygon
               free_area,                     # Polygon/MultiPolygon
               inner1_pts, inner2_pts,
               segments_by_row, zigzag_pts,
               out_png):
    fig, ax = plt.subplots(figsize=(9, 9))

    # Field outline (black)
    _plot_polygon_lines(ax, field_poly, color="black", lw=2, label="Field")

    # ORIGINAL obstacles (red lines)
    if raw_obstacles:
        first = True
        for op in raw_obstacles:
            if op.is_empty: 
                continue
            x, y = op.exterior.xy
            ax.plot(x, y, "-", color="red", linewidth=1.6, label=("Obstacles" if first else None))
            first = False

    # SAFETY-inflated obstacles (orange lines)
    _plot_polygon_lines(ax, obstacles_safety_union, color="orange", lw=1.6, label="Safety buffer")

    # Free area outline (gray dashed)
    _plot_polygon_lines(ax, free_area, color="gray", lw=1.0, label="Free area", dashed=True)

    # Inner loops (lines)
    if inner1_pts:
        xs = [p[0] for p in inner1_pts]; ys = [p[1] for p in inner1_pts]
        ax.plot(xs, ys, "-", color="blue", linewidth=1.6, label="Inner loop 1")
    if inner2_pts:
        xs = [p[0] for p in inner2_pts]; ys = [p[1] for p in inner2_pts]
        ax.plot(xs, ys, "-", color="green", linewidth=1.6, label="Inner loop 2")

    # Zigzags as a single line
    if zigzag_pts:
        xs = [p[0] for p in zigzag_pts]; ys = [p[1] for p in zigzag_pts]
        ax.plot(xs, ys, "-", color="purple", linewidth=1.2, label="Zigzag path")

    # Optional: draw the straight row segments themselves (thin silver lines)
    for segs in segments_by_row:
        for s in segs:
            xs, ys = s.xy
            ax.plot(xs, ys, "-", color="silver", linewidth=0.8, label=None)

    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("meters (UTM X)")
    ax.set_ylabel("meters (UTM Y)")
    ax.set_title("Original obstacles (red), safety buffer (orange), inner loops & zigzags")
    # de-duplicate legend labels
    handles, labels = ax.get_legend_handles_labels()
    seen = set()
    new_handles, new_labels = [], []
    for h, l in zip(handles, labels):
        if l not in seen and l != "":
            new_handles.append(h); new_labels.append(l); seen.add(l)
    ax.legend(new_handles, new_labels, loc="best", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_png, dpi=170)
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
    raw_obstacle_polys = [to_xy_polygon(ll, fwd) for (_oid, ll) in obstacles_ll]

    # Safety-inflated obstacles (clearance)
    if raw_obstacle_polys:
        obstacles_safety_union = unary_union([p.buffer(OBSTACLE_SAFETY_M, join_style=1) for p in raw_obstacle_polys])
        obstacles_safety_union = obstacles_safety_union.buffer(0)  # clean
    else:
        obstacles_safety_union = unary_union([])
    obstacles_safety_polys = geom_to_polygons(obstacles_safety_union)

    # Free area for coverage (respecting obstacle safety)
    free_area = field_minus_obstacles(field_poly, obstacles_safety_polys)

    # ----------------- INNER BOUNDARY LOOPS -----------------
    k_levels = list(range(1, NUM_INNER_LOOPS + 1))
    inner_loops_pts_all = assemble_inner_loops(
        field_poly, obstacles_safety_union, k_levels, WAYPOINT_STEP_M,
        obstacle_polys_for_connectors=obstacles_safety_polys,
        detour_step_m=DETOUR_STEP_M, tol_m=SNAP_TOL_M
    )

    # Split first two loops for plotting only (cosmetic)
    inner1_pts, inner2_pts = [], []
    for k in k_levels:
        inset = field_poly.buffer(-k * ROW_SPACING_M)
        if inset.is_empty:
            continue
        free_k = inset.difference(obstacles_safety_union)
        rings = exterior_rings_as_lines(free_k)
        pts_k = []
        for ring in rings:
            pts_k.extend(sample_ring_points(ring, WAYPOINT_STEP_M))
        if k == 1:
            inner1_pts = pts_k
        elif k == 2:
            inner2_pts = pts_k

    # ----------------- ZIGZAGS (inside safety area, excluding outer band) -----------------
    interior_for_rows = free_area.intersection(field_poly.buffer(-NUM_INNER_LOOPS * ROW_SPACING_M))
    segments_by_row, per_row_points = [], []
    if not interior_for_rows.is_empty:
        angle_deg = auto_align_angle_deg(field_poly) if AUTO_ALIGN else GRID_ANGLE_DEG
        print(f"[INFO] Grid angle (deg): {angle_deg:.2f}")

        lines = make_parallel_lines(interior_for_rows.bounds, ROW_SPACING_M, angle_deg)
        segments_by_row, per_row_points = build_rows_with_detours(
            interior_for_rows, obstacles_safety_polys, lines, WAYPOINT_STEP_M, DETOUR_STEP_M, SNAP_TOL_M
        )

    zigzag_pts = assemble_waypoints(
        per_row_points,
        interleave=INTERLEAVE_ROWS,
        stride=ROW_STRIDE,
        alternate=ALTERNATE_DIRECTION,
        connect=CONNECT_ROWS_WITH_LINE,
        step=WAYPOINT_STEP_M,
        obstacle_polys=obstacles_safety_polys,
        detour_step_m=DETOUR_STEP_M,
        tol_m=SNAP_TOL_M
    )

    # ----------------- MERGE: inner loops then zigzags -----------------
    waypoints_xy = []
    if inner_loops_pts_all:
        waypoints_xy.extend(inner_loops_pts_all)

    if zigzag_pts:
        if waypoints_xy:
            conn = safe_connector_points(waypoints_xy[-1], zigzag_pts[0],
                                         obstacles_safety_polys, WAYPOINT_STEP_M, DETOUR_STEP_M, SNAP_TOL_M)
            waypoints_xy.extend(conn if waypoints_xy[-1] != conn[0] else conn[1:])
        waypoints_xy.extend(zigzag_pts)

    # ----------------- OUTPUTS -----------------
    os.makedirs(OUT_DIR, exist_ok=True)
    seg_csv = os.path.join(OUT_DIR, "grid_rows_segments.csv")
    wp_csv  = os.path.join(OUT_DIR, "waypoints.csv")
    png_out = os.path.join(OUT_DIR, "preview.png")

    write_segments_csv(segments_by_row, inv, seg_csv)
    write_waypoints_csv(waypoints_xy, inv, wp_csv)
    quick_plot(field_poly,
               raw_obstacle_polys,              # <- original obstacles (red)
               obstacles_safety_union,          # <- safety buffer (orange)
               free_area,
               inner1_pts, inner2_pts,
               segments_by_row, waypoints_xy,
               png_out)

    print(f"✅ Wrote {len(waypoints_xy)} waypoints to: {wp_csv}")
    print(f"✅ Row segments saved to:        {seg_csv}")
    print(f"🖼️  Preview saved to:            {png_out}")


if __name__ == "__main__":
    main()
