"""
osm_lanes.py
============
Load lane lines for the dashboard.

Two sources (config.LANE_SOURCE):
  * 'osm'   -- parse the Autoware lanelet2 map and return its lane-boundary
               linestrings (solid road edges + dashed lane dividers), aligned
               into CARLA world coordinates.
  * 'carla' -- derive lane centre lines straight from CARLA's own waypoints
               (always aligned with the cars; used as a fallback).

The OSM stores geometry in `local_x` / `local_y` (RoadRunner ENU metres). The
matching CARLA `.xodr` came from the same RoadRunner project, so the two frames
differ only by CARLA's left-handed Y-flip and a translation. We recover that
transform automatically by flipping Y and aligning the centroids of the two
road point clouds, then refining with a small nearest-neighbour grid search.

Every polyline returned is a dict: {'pts': [(x, y), ...], 'style': 'solid'|'dashed'}
in CARLA world coordinates, ready to be projected into the ego frame by the JS.
"""
import glob
import math
import os
import re
import xml.etree.ElementTree as ET

import config


# ---------------------------------------------------------------------------
# Find the map Autoware is actually running
# ---------------------------------------------------------------------------
def discover_map_path():
    """Return the lanelet2_map.osm Autoware is currently using.

    Priority:
      1. config.OSM_MAP_PATH if set,
      2. the `map_path:=<dir>` / `<...>.osm` argument of any running Autoware
         process (so changing the env's map just works),
      3. config.AUTOWARE_MAP_FALLBACK.
    """
    if config.OSM_MAP_PATH:
        return config.OSM_MAP_PATH

    for cmd in _iter_proc_cmdlines():
        # explicit lanelet2 .osm on the command line
        m = re.search(r'(\S*lanelet2_map\.osm)', cmd)
        if m and os.path.isfile(m.group(1)):
            print('[osm_lanes] using Autoware map (from process): %s' % m.group(1))
            return m.group(1)
        # a map directory -> dir/lanelet2_map.osm
        m = re.search(r'map_path:=(\S+)', cmd)
        if m:
            cand = os.path.join(m.group(1), 'lanelet2_map.osm')
            if os.path.isfile(cand):
                print('[osm_lanes] using Autoware map (from map_path): %s' % cand)
                return cand
    print('[osm_lanes] no running Autoware map found -> fallback %s'
          % config.AUTOWARE_MAP_FALLBACK)
    return config.AUTOWARE_MAP_FALLBACK


def _iter_proc_cmdlines():
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            with open(path, 'rb') as fh:
                yield fh.read().replace(b'\x00', b' ').decode('utf-8', 'ignore')
        except (IOError, OSError):
            continue


# ---------------------------------------------------------------------------
# OSM parsing
# ---------------------------------------------------------------------------
def _parse_osm_boundaries(path):
    """Return (boundaries, points) where boundaries is a list of
    {'pts':[(lx,ly)...], 'style':...} in OSM-local metres and points is a flat
    list of (lx, ly) for the transform fit."""
    tree = ET.parse(path)
    root = tree.getroot()

    nodes = {}
    for n in root.findall('node'):
        lx = ly = None
        for t in n.findall('tag'):
            k = t.get('k')
            if k == 'local_x':
                lx = float(t.get('v'))
            elif k == 'local_y':
                ly = float(t.get('v'))
        if lx is not None and ly is not None:
            nodes[n.get('id')] = (lx, ly)

    boundaries = []
    points = []
    for w in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in w.findall('tag')}
        if tags.get('type') != 'line_thin':
            continue                       # only painted lane lines
        style = 'dashed' if tags.get('subtype') == 'dashed' else 'solid'
        pts = [nodes[nd.get('ref')] for nd in w.findall('nd') if nd.get('ref') in nodes]
        if len(pts) >= 2:
            boundaries.append({'pts': pts, 'style': style})
            points.extend(pts)
    return boundaries, points


# ---------------------------------------------------------------------------
# OSM-local -> CARLA transform
# ---------------------------------------------------------------------------
def _centroid(points):
    n = len(points) or 1
    return sum(p[0] for p in points) / n, sum(p[1] for p in points) / n


def _grid_index(points, cell):
    grid = {}
    for x, y in points:
        grid.setdefault((int(x // cell), int(y // cell)), []).append((x, y))
    return grid


def _nn_residual(samples, grid, cell):
    """Mean nearest-neighbour distance from `samples` to the point cloud in
    `grid` (capped per point), used to score a candidate alignment."""
    total, count = 0.0, 0
    for x, y in samples:
        gx, gy = int(x // cell), int(y // cell)
        best = cell * 3.0
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for px, py in grid.get((gx + dx, gy + dy), ()):  # noqa: E741
                    d = math.hypot(x - px, y - py)
                    if d < best:
                        best = d
        total += best
        count += 1
    return total / max(count, 1)


def _apply(flip, dx, dy, yaw_deg, lx, ly):
    if flip:
        ly = -ly
    if yaw_deg:
        c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        lx, ly = lx * c - ly * s, lx * s + ly * c
    return lx + dx, ly + dy


def _fit_transform(osm_points, carla_points):
    """Best (flip, dx, dy, yaw) mapping OSM-local -> CARLA, by centroid
    alignment + a small translation refine. yaw is assumed 0 (RoadRunner->CARLA
    does not rotate); it is kept in the transform only for manual overrides."""
    cell = 5.0
    carla_grid = _grid_index(carla_points, cell)
    cxc, cyc = _centroid(carla_points)
    # sample OSM points to keep the residual scan cheap
    step = max(1, len(osm_points) // 1500)
    osm_sample = osm_points[::step]

    best = None
    for flip in (True, False):
        oxc, oyc = _centroid([(_apply(flip, 0, 0, 0, x, y)) for x, y in osm_sample])
        base_dx, base_dy = cxc - oxc, cyc - oyc
        for ddx in (-3.0, 0.0, 3.0):
            for ddy in (-3.0, 0.0, 3.0):
                dx, dy = base_dx + ddx, base_dy + ddy
                moved = [_apply(flip, dx, dy, 0, x, y) for x, y in osm_sample]
                res = _nn_residual(moved, carla_grid, cell)
                if best is None or res < best[0]:
                    best = (res, flip, dx, dy)
    _, flip, dx, dy = best
    return flip, dx, dy, 0.0, best[0]


# ---------------------------------------------------------------------------
# CARLA-waypoint lane fallback
# ---------------------------------------------------------------------------
def _carla_lane_lines(carla_map, step=None):
    """Real lane-boundary polylines straight from CARLA's map topology, in CARLA
    world coordinates -- so they line up with the cars by construction (no
    transform, no calibration). Each lane section yields a left and a right
    boundary, offset half a lane-width from the centre, styled from CARLA's own
    lane markings (Broken -> dashed, Solid/Curb -> solid)."""
    step = config.CARLA_LANE_STEP if step is None else step
    segs = []
    try:
        topo = carla_map.get_topology()
    except Exception:
        return segs
    for a, b in topo:
        # walk the lane section from a to b, staying on the same lane
        pts, cur, end = [a], a, b.transform.location
        for _ in range(800):
            nxt = cur.next(step)
            if not nxt:
                break
            same = next((w for w in nxt if w.road_id == a.road_id and w.lane_id == a.lane_id), None)
            cur = same or nxt[0]
            pts.append(cur)
            if cur.transform.location.distance(end) < step:
                break
        for sign, attr in ((1, 'right_lane_marking'), (-1, 'left_lane_marking')):
            style = _marking_style(getattr(pts[0], attr).type)
            if not style:
                continue
            line = []
            for wp in pts:
                rv = wp.transform.get_right_vector()
                hw = wp.lane_width / 2.0
                loc = wp.transform.location
                line.append((loc.x + rv.x * hw * sign, loc.y + rv.y * hw * sign))
            segs.append({'pts': line, 'style': style})
    return segs


def _marking_style(mark_type):
    s = str(mark_type)
    if s in ('NONE', 'Other'):
        return None
    return 'dashed' if 'Broken' in s else 'solid'


# ---------------------------------------------------------------------------
# public API
# ---------------------------------------------------------------------------
def build_lanes(carla_map):
    """Return (polylines, info_str). polylines are in CARLA world coords."""
    if config.LANE_SOURCE == 'carla':
        return _carla_lane_lines(carla_map), 'lanes: CARLA map (native, aligned)'

    try:
        boundaries, osm_points = _parse_osm_boundaries(discover_map_path())
    except Exception as exc:
        print('[osm_lanes] OSM parse failed (%s) -> CARLA waypoint fallback' % exc)
        return _carla_lane_lines(carla_map), 'lanes: CARLA fallback (OSM failed)'

    if not boundaries:
        return _carla_lane_lines(carla_map), 'lanes: CARLA fallback (OSM empty)'

    if config.LANE_TRANSFORM is not None:
        flip, dx, dy, yaw = config.LANE_TRANSFORM
        info = 'lanes: OSM (manual transform)'
    else:
        try:
            carla_points = [(wp.transform.location.x, wp.transform.location.y)
                            for wp in carla_map.generate_waypoints(config.LANE_FIT_WAYPOINT_STEP)]
            flip, dx, dy, yaw, res = _fit_transform(osm_points, carla_points)
            info = 'lanes: OSM (auto-fit flip=%s dx=%.1f dy=%.1f res=%.2fm)' % (flip, dx, dy, res)
            print('[osm_lanes] %s' % info)
        except Exception as exc:
            print('[osm_lanes] transform fit failed (%s) -> CARLA fallback' % exc)
            return _carla_lane_lines(carla_map), 'lanes: CARLA fallback (fit failed)'

    polylines = []
    for b in boundaries:
        pts = [_apply(flip, dx, dy, yaw, x, y) for x, y in b['pts']]
        polylines.append({'pts': pts, 'style': b['style']})
    return polylines, info
