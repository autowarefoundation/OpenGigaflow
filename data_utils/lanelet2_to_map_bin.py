"""Convert an Autoware Lanelet2 OSM map to an OpenGigaFlow map .bin (gigaflow self-play, no logged agents).

Based on the Lanelet2 converter of Emerge-Lab/PufferDrive PR #572, extended for the current map format:
- bound orientation and successor links from the Lanelet2 routing graph (simple_lanelet2)
- MGRS local_x/local_y/ele node coordinates (UTM via pyproj when the tags are missing)
- per-point lane widths (LANEWID1), lane-graph distance matrix
- traffic lights / stop signs from regulatory elements, junction + phase ids (TLPHASE1)
- road-edge caps on dead-end lanes, road-edge gaps where drivable lanes cross them
"""

import argparse
import bisect
import collections
import heapq
import itertools
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

from mirror_map_bin import read_bin, write_bin


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--no-cap-dead-ends", action="store_true")
    parser.add_argument("--loop-only", action="store_true", help="routes/spawns only on the largest closed loop set")
    return parser.parse_args()


LANE_SURFACE_STREET = 2
LANE_BUS_LANE = 4  # lane geometry kept for observation, never used for spawn/goal/route
ROAD_LINE_BROKEN_SINGLE_WHITE = 11
ROAD_LINE_SOLID_SINGLE_WHITE = 12
ROAD_LINE_SOLID_DOUBLE_WHITE = 13
ROAD_EDGE_BOUNDARY = 21
TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT = 1
TRAFFIC_CONTROL_TYPE_STOP_SIGN = 2

DRIVABLE_LANELET_SUBTYPES = frozenset({"road", "highway"})
LINE_WAY_TYPES = frozenset({"line_thin", "line_thick"})
EDGE_WAY_TYPES = frozenset({"road_border", "guard_rail", "fence", "wall"})
DEFAULT_SPEED_LIMIT_KPH = 50.0
KPH_TO_MPS = 1000.0 / 3600.0

CENTERLINE_SAMPLE_SPACING_M = 0.5
LANE_SIMPLIFY_TOLERANCE_M = 0.1
LINE_SIMPLIFY_TOLERANCE_M = 0.05
MAX_SEGMENT_LENGTH_M = 10.0
MIN_LANE_WIDTH_M = 1.0
MAX_LANE_WIDTH_M = 50.0
CONTROLLED_LANE_START_MAX_DIST_M = 3.0
JUNCTION_LINK_DIST_M = 60.0
PHASE_AXIS_TOLERANCE_RAD = math.radians(30.0)
DEAD_END_CAP_MARGIN_M = 0.5
EDGE_GAP_MARGIN_M = 1.0
EDGE_CROSSING_MAX_HEIGHT_GAP_M = 2.0  # larger gaps are over/underpasses, so the edge stays
EDGE_CROSSING_MIN_SIN = 0.2
MIN_EDGE_PIECE_LENGTH_M = 0.1
UNREACHABLE_LANE_DISTANCE = -1.0


def tags_of(element):
    return {tag.attrib["k"]: tag.attrib["v"] for tag in element.findall("tag")}


def tag_or(tags, key, absent_value):
    """Value of an optional OSM tag, or the value the Lanelet2 / Autoware spec implies when it is absent."""

    return tags[key] if key in tags else absent_value


def parse_speed_limit_mps(tags):
    if "speed_limit" not in tags:
        return DEFAULT_SPEED_LIMIT_KPH * KPH_TO_MPS
    return float(tags["speed_limit"].split()[0]) * KPH_TO_MPS


def project_nodes(root):
    """Return node_id -> (x, y, z) in metres, shifted to the lanelet-node bbox centre."""

    nodes = root.findall("node")
    has_local = all(n.find("tag[@k='local_x']") is not None for n in nodes)
    raw = {}
    if has_local:
        for node in nodes:
            tags = tags_of(node)
            raw[int(node.attrib["id"])] = (
                float(tags["local_x"]),
                float(tags["local_y"]),
                float(tag_or(tags, "ele", 0.0)),
            )
        crs = "MGRS local_x/local_y"
    else:
        from pyproj import CRS, Transformer
        from pyproj.aoi import AreaOfInterest
        from pyproj.database import query_utm_crs_info

        lats = [float(n.attrib["lat"]) for n in nodes]
        lons = [float(n.attrib["lon"]) for n in nodes]
        lat_c, lon_c = 0.5 * (min(lats) + max(lats)), 0.5 * (min(lons) + max(lons))
        epsg = int(
            query_utm_crs_info(
                datum_name="WGS 84", area_of_interest=AreaOfInterest(lon_c, lat_c, lon_c, lat_c), contains=True
            )[0].code
        )
        transformer = Transformer.from_crs(CRS.from_epsg(4326), CRS.from_epsg(epsg), always_xy=True)
        eastings, northings = transformer.transform(lons, lats)
        for node, easting, northing in zip(nodes, eastings, northings):
            raw[int(node.attrib["id"])] = (float(easting), float(northing), float(tag_or(tags_of(node), "ele", 0.0)))
        crs = f"EPSG:{epsg}"
    for xyz in raw.values():
        assert all(math.isfinite(v) for v in xyz), "node coordinate is not finite"
    return raw, crs


def polyline_length(points):
    return sum(math.dist(a[:2], b[:2]) for a, b in itertools.pairwise(points))


def resample_by_spacing(points, sample_count):
    """Resample an (x, y, z) polyline to sample_count points evenly spaced by arc length."""

    cumulative = [0.0]
    for a, b in itertools.pairwise(points):
        cumulative.append(cumulative[-1] + math.dist(a[:2], b[:2]))
    total = cumulative[-1]
    result = []
    segment_idx = 0
    for sample_idx in range(sample_count):
        target = total * sample_idx / (sample_count - 1)
        while segment_idx < len(points) - 2 and cumulative[segment_idx + 1] < target:
            segment_idx += 1
        span = cumulative[segment_idx + 1] - cumulative[segment_idx]
        frac = (target - cumulative[segment_idx]) / span if span > 1e-9 else 0.0
        a, b = points[segment_idx], points[segment_idx + 1]
        result.append(tuple(a[k] + frac * (b[k] - a[k]) for k in range(len(a))))
    return result


def simplify_indices(points, tolerance_m):
    """Douglas-Peucker on xy; returns kept indices (iterative, endpoints always kept)."""

    keep = {0, len(points) - 1}
    stack = [(0, len(points) - 1)]
    for _ in range(4 * len(points)):
        if not stack:
            break
        start, end = stack.pop()
        ax, ay = points[start][0], points[start][1]
        bx, by = points[end][0], points[end][1]
        seg_len = math.hypot(bx - ax, by - ay)
        best_idx, best_dist = -1, tolerance_m
        for idx in range(start + 1, end):
            px, py = points[idx][0], points[idx][1]
            if seg_len < 1e-9:
                dist = math.hypot(px - ax, py - ay)
            else:
                dist = abs((bx - ax) * (ay - py) - (ax - px) * (by - ay)) / seg_len
            if dist > best_dist:
                best_idx, best_dist = idx, dist
        if best_idx >= 0:
            keep.add(best_idx)
            stack.append((start, best_idx))
            stack.append((best_idx, end))
    return sorted(keep)


def densify(points, max_segment_m):
    """Split segments longer than max_segment_m; works on tuples of any arity (x, y first)."""

    result = [points[0]]
    for a, b in itertools.pairwise(points):
        pieces = max(1, math.ceil(math.dist(a[:2], b[:2]) / max_segment_m))
        for piece_idx in range(1, pieces + 1):
            frac = piece_idx / pieces
            result.append(tuple(a[k] + frac * (b[k] - a[k]) for k in range(len(a))))
    return result


def compact_polyline(points, tolerance_m):
    kept = [points[idx] for idx in simplify_indices(points, tolerance_m)]
    return densify(kept, MAX_SEGMENT_LENGTH_M)


def headings_of(points):
    values = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in itertools.pairwise(points)]
    return values + [values[-1]]


def build_lane(left, right, speed_limit_mps):
    """Centerline + widths from two oriented boundaries (lists of (x, y, z))."""

    sample_count = max(
        2,
        len(left),
        len(right),
        math.ceil(max(polyline_length(left), polyline_length(right)) / CENTERLINE_SAMPLE_SPACING_M) + 1,
    )
    left_s = resample_by_spacing(left, sample_count)
    right_s = resample_by_spacing(right, sample_count)
    dense = [
        (
            0.5 * (lp[0] + rp[0]),
            0.5 * (lp[1] + rp[1]),
            0.5 * (lp[2] + rp[2]),
            min(MAX_LANE_WIDTH_M, max(MIN_LANE_WIDTH_M, math.dist(lp[:2], rp[:2]))),
        )
        for lp, rp in zip(left_s, right_s)
    ]
    points = compact_polyline(dense, LANE_SIMPLIFY_TOLERANCE_M)
    xy = [(p[0], p[1]) for p in points]
    cumulative = [0.0]
    for a, b in itertools.pairwise(xy):
        cumulative.append(cumulative[-1] + math.dist(a, b))
    return {
        "id": -1,
        "type": LANE_SURFACE_STREET,
        "S": len(points),
        "x": tuple(p[0] for p in points),
        "y": tuple(p[1] for p in points),
        "z": tuple(p[2] for p in points),
        "headings": tuple(headings_of(xy)),
        "entry_lanes": [],
        "exit_lanes": [],
        "speed_limit": speed_limit_mps,
        "length": cumulative[-1],
        "cum_lengths": tuple(cumulative),
        "widths": tuple(p[3] for p in points),
    }


def build_line(points, road_type):
    points = compact_polyline(points, LINE_SIMPLIFY_TOLERANCE_M)
    return {
        "id": -1,
        "type": road_type,
        "S": len(points),
        "x": tuple(p[0] for p in points),
        "y": tuple(p[1] for p in points),
        "z": tuple(p[2] for p in points),
        "headings": tuple(headings_of(points)),
    }


def line_type_of(way_tags):
    way_type = tag_or(way_tags, "type", "")
    if way_type in EDGE_WAY_TYPES:
        return ROAD_EDGE_BOUNDARY
    if way_type not in LINE_WAY_TYPES:
        return None
    subtype = tag_or(way_tags, "subtype", "solid")
    if subtype == "dashed":
        return ROAD_LINE_BROKEN_SINGLE_WHITE
    if subtype in ("solid_solid", "dashed_solid", "solid_dashed"):
        return ROAD_LINE_SOLID_DOUBLE_WHITE
    return ROAD_LINE_SOLID_SINGLE_WHITE


def lane_graph_distances(lanes):
    """D[i][j]: shortest route length from the start of lane i to the start of lane j."""

    lane_count = len(lanes)
    distances = []
    for source_idx in range(lane_count):
        best = [math.inf] * lane_count
        best[source_idx] = 0.0
        heap = [(0.0, source_idx)]
        for _ in range(lane_count * lane_count + 1):
            if not heap:
                break
            dist, lane_idx = heapq.heappop(heap)
            if dist > best[lane_idx]:
                continue
            for next_idx in lanes[lane_idx]["exit_lanes"]:
                candidate = dist + lanes[lane_idx]["length"]
                if candidate < best[next_idx]:
                    best[next_idx] = candidate
                    heapq.heappush(heap, (candidate, next_idx))
        distances.extend(d if math.isfinite(d) else UNREACHABLE_LANE_DISTANCE for d in best)
    return distances


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    length_sq = dx * dx + dy * dy
    t = 0.0 if length_sq < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def segment_intersection(a, b, c, d):
    """Fractions (t on ab, u on cd) where xy segments ab and cd properly cross, else None."""

    rx, ry = b[0] - a[0], b[1] - a[1]
    sx, sy = d[0] - c[0], d[1] - c[1]
    denom = rx * sy - ry * sx
    if abs(denom) < 1e-12:
        return None
    qx, qy = c[0] - a[0], c[1] - a[1]
    t = (qx * sy - qy * sx) / denom
    u = (qx * ry - qy * rx) / denom
    if not (0.0 < t < 1.0 and 0.0 < u < 1.0):
        return None
    return t, u


def cut_edge_at_lane_crossings(points, lanes):
    """Split an edge polyline where a drivable lane centerline crosses it at the same height."""

    cumulative = [0.0]
    for a, b in itertools.pairwise(points):
        cumulative.append(cumulative[-1] + math.dist(a[:2], b[:2]))
    edge_min = [min(p[k] for p in points) for k in range(2)]
    edge_max = [max(p[k] for p in points) for k in range(2)]
    gaps = []
    for lane in lanes:
        if lane["type"] != LANE_SURFACE_STREET:
            continue
        if min(lane["x"]) > edge_max[0] or max(lane["x"]) < edge_min[0]:
            continue
        if min(lane["y"]) > edge_max[1] or max(lane["y"]) < edge_min[1]:
            continue
        lane_points = list(zip(lane["x"], lane["y"], lane["z"]))
        for lane_idx in range(len(lane_points) - 1):
            c, d = lane_points[lane_idx], lane_points[lane_idx + 1]
            for edge_idx in range(len(points) - 1):
                a, b = points[edge_idx], points[edge_idx + 1]
                crossing = segment_intersection(a, b, c, d)
                if crossing is None:
                    continue
                t, u = crossing
                edge_z = a[2] + t * (b[2] - a[2])
                lane_z = c[2] + u * (d[2] - c[2])
                if abs(edge_z - lane_z) > EDGE_CROSSING_MAX_HEIGHT_GAP_M:
                    continue
                edge_dir = math.atan2(b[1] - a[1], b[0] - a[0])
                lane_dir = math.atan2(d[1] - c[1], d[0] - c[0])
                sin_angle = max(EDGE_CROSSING_MIN_SIN, abs(math.sin(edge_dir - lane_dir)))
                half_gap = 0.5 * max(lane["widths"][lane_idx], lane["widths"][lane_idx + 1]) / sin_angle
                center = cumulative[edge_idx] + t * (cumulative[edge_idx + 1] - cumulative[edge_idx])
                gaps.append((center - half_gap - EDGE_GAP_MARGIN_M, center + half_gap + EDGE_GAP_MARGIN_M))
    if not gaps:
        return [points], 0
    merged = []
    for start, end in sorted(gaps):
        if merged and start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    kept_ranges = []
    cursor = 0.0
    for start, end in merged:
        kept_ranges.append((cursor, start))
        cursor = end
    kept_ranges.append((cursor, cumulative[-1]))

    def point_at(distance):
        segment_idx = max(0, min(len(points) - 2, bisect.bisect_right(cumulative, distance) - 1))
        span = cumulative[segment_idx + 1] - cumulative[segment_idx]
        frac = (distance - cumulative[segment_idx]) / span if span > 1e-9 else 0.0
        a, b = points[segment_idx], points[segment_idx + 1]
        return tuple(a[k] + frac * (b[k] - a[k]) for k in range(3))

    pieces = []
    for start, end in kept_ranges:
        if end - start < MIN_EDGE_PIECE_LENGTH_M:
            continue
        inner = [p for p, dist in zip(points, cumulative) if start < dist < end]
        pieces.append([point_at(start)] + inner + [point_at(end)])
    return pieces, len(merged)


def heading_diff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def assign_junctions_and_phases(traffic):
    """Single-linkage cluster lights by stop-line midpoint; phase = travel axis (opposing approaches share green)."""

    light_ids = [t["id"] for t in traffic if t["type"] == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT]
    midpoint = {
        t["id"]: ((t["stop_line"][0] + t["stop_line"][3]) * 0.5, (t["stop_line"][1] + t["stop_line"][4]) * 0.5)
        for t in traffic
    }
    junction_of = {}
    junction_count = 0
    for seed in light_ids:
        if seed in junction_of:
            continue
        junction_of[seed] = junction_count
        frontier = [seed]
        for _ in range(len(light_ids)):
            if not frontier:
                break
            current = frontier.pop()
            for other in light_ids:
                if other not in junction_of and math.dist(midpoint[current], midpoint[other]) <= JUNCTION_LINK_DIST_M:
                    junction_of[other] = junction_count
                    frontier.append(other)
        junction_count += 1
    for t in traffic:
        t["junction_id"], t["phase_idx"] = -1, -1
    for junction_id in range(junction_count):
        members = [
            t
            for t in traffic
            if t["type"] == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT and junction_of[t["id"]] == junction_id
        ]
        axes = []
        for t in members:
            axis = t["heading"] % math.pi
            phase_idx = next(
                (
                    idx
                    for idx, ref in enumerate(axes)
                    if abs(heading_diff(2.0 * axis, 2.0 * ref)) * 0.5 <= PHASE_AXIS_TOLERANCE_RAD
                ),
                -1,
            )
            if phase_idx < 0:
                axes.append(axis)
                phase_idx = len(axes) - 1
            t["junction_id"], t["phase_idx"] = junction_id, phase_idx
    return junction_count


def load_routing_graph(input_path):
    """Load with simple_lanelet2 (pip install simple-lanelet2) so bound orientation and successors follow Lanelet2."""

    import autoware_lanelet2_extension_python.regulatory_elements  # noqa: F401  registers Autoware subtypes
    import lanelet2
    import lanelet2.routing
    import lanelet2.traffic_rules
    from lanelet2.io import Origin
    from lanelet2.projection import UtmProjector

    first_node = ET.parse(input_path).getroot().find("node")
    projector = UtmProjector(Origin(float(first_node.attrib["lat"]), float(first_node.attrib["lon"])))
    lanelet_map, load_errors = lanelet2.io.loadRobust(str(input_path), projector)
    assert not load_errors, f"Lanelet2 load errors in {input_path}: {load_errors[:3]}"
    rules = lanelet2.traffic_rules.create(
        lanelet2.traffic_rules.Locations.Germany, lanelet2.traffic_rules.Participants.Vehicle
    )
    return lanelet_map, lanelet2.routing.RoutingGraph(lanelet_map, rules)


def strongly_connected(ids, successors):
    index, low, on_stack, stack, components = {}, {}, set(), [], []
    counter = 0
    for root in sorted(ids):
        if root in index:
            continue
        work = [(root, 0)]
        while work:
            node, child_pos = work.pop()
            if child_pos == 0:
                index[node] = low[node] = counter
                counter += 1
                stack.append(node)
                on_stack.add(node)
            children = sorted(successors[node])
            recurse = False
            for pos in range(child_pos, len(children)):
                nxt = children[pos]
                if nxt not in index:
                    work.append((node, pos + 1))
                    work.append((nxt, 0))
                    recurse = True
                    break
                if nxt in on_stack:
                    low[node] = min(low[node], index[nxt])
            if recurse:
                continue
            if low[node] == index[node]:
                component = set()
                while True:
                    member = stack.pop()
                    on_stack.discard(member)
                    component.add(member)
                    if member == node:
                        break
                components.append(component)
            if work:
                parent = work[-1][0]
                low[parent] = min(low[parent], low[node])
    return components


def restrict_to_largest_loop(lanes):
    """Keep routes inside the largest strongly connected lane set; other lanes become non-drivable bus lanes."""

    successors = {idx: set(lane["exit_lanes"]) for idx, lane in enumerate(lanes)}
    loop = max(strongly_connected(successors.keys(), successors), key=len)
    for idx, lane in enumerate(lanes):
        if idx in loop:
            lane["exit_lanes"] = sorted(set(lane["exit_lanes"]) & loop)
        else:
            lane["type"] = LANE_BUS_LANE
    return len(loop)


def convert(input_path, cap_dead_ends, loop_only):
    root = ET.parse(input_path).getroot()
    node_xyz, crs = project_nodes(root)
    way_by_id = {int(w.attrib["id"]): w for w in root.findall("way")}
    relation_by_id = {int(r.attrib["id"]): r for r in root.findall("relation")}
    way_tags = {way_id: tags_of(w) for way_id, w in way_by_id.items()}

    def way_node_ids(way_id):
        return [int(nd.attrib["ref"]) for nd in way_by_id[way_id].findall("nd")]

    # --- lanelets -> lanes (orientation + successors from the Lanelet2 routing graph) ---
    lanelet_map, routing_graph = load_routing_graph(input_path)
    lanelet_entries = []
    for relation_id in sorted(relation_by_id):
        relation = relation_by_id[relation_id]
        tags = tags_of(relation)
        if tag_or(tags, "type", "") != "lanelet" or tag_or(tags, "subtype", "road") not in DRIVABLE_LANELET_SUBTYPES:
            continue
        lanelet = lanelet_map.laneletLayer[relation_id]
        regulatory_ids = [
            int(m.attrib["ref"]) for m in relation.findall("member") if m.attrib["role"] == "regulatory_element"
        ]
        directions = [lanelet]
        if tag_or(tags, "one_way", "yes") == "no":
            directions.append(lanelet.invert())
        for directed in directions:
            # point ids are the OSM node ids, so geometry stays in local_x/local_y/ele
            l_pts = [node_xyz[p.id] for p in directed.leftBound]
            r_pts = [node_xyz[p.id] for p in directed.rightBound]
            assert len(l_pts) >= 2 and len(r_pts) >= 2, (
                f"lanelet {relation_id} has a boundary with fewer than two nodes"
            )
            lane = build_lane(l_pts, r_pts, parse_speed_limit_mps(tags))
            lanelet_entries.append(
                {
                    "relation_id": relation_id,
                    "key": (relation_id, directed.inverted()),
                    "successor_keys": {(f.id, f.inverted()) for f in routing_graph.following(directed)},
                    "regulatory_ids": regulatory_ids,
                    "lane": lane,
                }
            )
    assert lanelet_entries, "no drivable lanelets found"
    lanes = [entry["lane"] for entry in lanelet_entries]

    lane_idx_by_key = {entry["key"]: lane_idx for lane_idx, entry in enumerate(lanelet_entries)}
    for lane_idx, entry in enumerate(lanelet_entries):
        lanes[lane_idx]["exit_lanes"] = sorted(
            lane_idx_by_key[k] for k in entry["successor_keys"] if k in lane_idx_by_key
        )
    loop_lane_count = None
    if loop_only:
        loop_lane_count = restrict_to_largest_loop(lanes)
    for lane_idx, lane in enumerate(lanes):
        for successor in lane["exit_lanes"]:
            lanes[successor]["entry_lanes"].append(lane_idx)
    for lane in lanes:
        lane["entry_lanes"] = sorted(lane["entry_lanes"])

    # --- boundaries ---
    roads = list(lanes)
    lanelet_boundary_way_ids = set()
    for entry in lanelet_entries:
        relation = relation_by_id[entry["relation_id"]]
        lanelet_boundary_way_ids.update(
            int(m.attrib["ref"]) for m in relation.findall("member") if m.attrib["role"] in ("left", "right")
        )
    line_counts = collections.Counter()
    edge_gap_count = 0
    for way_id in sorted(way_by_id):
        road_type = line_type_of(way_tags[way_id])
        if road_type is None:
            continue
        # painted lines only matter as lanelet boundaries; edges are kept wherever they are
        if road_type != ROAD_EDGE_BOUNDARY and way_id not in lanelet_boundary_way_ids:
            continue
        points = [node_xyz[n] for n in way_node_ids(way_id)]
        if len(points) < 2 or polyline_length(points) < 1e-3:
            continue
        pieces = [points]
        if road_type == ROAD_EDGE_BOUNDARY:
            pieces, gap_count = cut_edge_at_lane_crossings(points, lanes)
            edge_gap_count += gap_count
        for piece in pieces:
            roads.append(build_line(piece, road_type))
            line_counts[road_type] += 1

    dead_end_count = 0
    if cap_dead_ends:
        for lane in lanes:
            if lane["exit_lanes"]:
                continue
            dead_end_count += 1
            half_width = 0.5 * lane["widths"][-1] + DEAD_END_CAP_MARGIN_M
            heading = lane["headings"][-1]
            nx, ny = -math.sin(heading), math.cos(heading)
            ex, ey, ez = lane["x"][-1], lane["y"][-1], lane["z"][-1]
            cap = [(ex + nx * half_width, ey + ny * half_width, ez), (ex - nx * half_width, ey - ny * half_width, ez)]
            roads.append(build_line(cap, ROAD_EDGE_BOUNDARY))

    # --- traffic controls ---
    traffic = []
    lanes_by_regulatory = collections.defaultdict(list)
    for lane_idx, entry in enumerate(lanelet_entries):
        for regulatory_id in entry["regulatory_ids"]:
            lanes_by_regulatory[regulatory_id].append(lane_idx)
    for regulatory_id in sorted(lanes_by_regulatory):
        # a crop drops regulatory elements it does not keep, but lanelets may still name them
        if regulatory_id not in relation_by_id:
            continue
        regulatory = relation_by_id[regulatory_id]
        reg_subtype = tag_or(tags_of(regulatory), "subtype", "")
        if reg_subtype == "traffic_light":
            control_type = TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT
        elif reg_subtype == "traffic_sign" and any(
            int(m.attrib["ref"]) in way_tags and tag_or(way_tags[int(m.attrib["ref"])], "subtype", "") == "stop_sign"
            for m in regulatory.findall("member")
            if m.attrib["role"] == "refers" and m.attrib["type"] == "way"
        ):
            control_type = TRAFFIC_CONTROL_TYPE_STOP_SIGN
        else:
            continue
        ref_lines = [
            int(m.attrib["ref"])
            for m in regulatory.findall("member")
            if m.attrib["role"] == "ref_line" and int(m.attrib["ref"]) in way_by_id
        ]
        referencing = lanes_by_regulatory[regulatory_id]
        candidates = sorted(set(referencing) | {s for lane_idx in referencing for s in lanes[lane_idx]["exit_lanes"]})
        for ref_line_id in ref_lines:
            line_nodes = way_node_ids(ref_line_id)
            a, b = node_xyz[line_nodes[0]], node_xyz[line_nodes[-1]]
            controlled = [
                lane_idx
                for lane_idx in candidates
                if point_segment_distance(lanes[lane_idx]["x"][0], lanes[lane_idx]["y"][0], a[0], a[1], b[0], b[1])
                <= CONTROLLED_LANE_START_MAX_DIST_M
            ]
            if not controlled:
                continue
            sin_sum = sum(math.sin(lanes[lane_idx]["headings"][0]) for lane_idx in controlled)
            cos_sum = sum(math.cos(lanes[lane_idx]["headings"][0]) for lane_idx in controlled)
            traffic.append(
                {
                    "id": len(traffic),
                    "type": control_type,
                    "stop_line": (a[0], a[1], a[2], b[0], b[1], b[2]),
                    "heading": math.atan2(sin_sum, cos_sum),
                    "states": (),
                    "controlled_lanes": tuple(controlled),
                    "source_regulatory_id": regulatory_id,
                }
            )
    junction_count = assign_junctions_and_phases(traffic)

    # --- origin shift (centre of lane bbox) ---
    lane_xs = [x for lane in lanes for x in lane["x"]]
    lane_ys = [y for lane in lanes for y in lane["y"]]
    lane_zs = [z for lane in lanes for z in lane["z"]]
    origin = (0.5 * (min(lane_xs) + max(lane_xs)), 0.5 * (min(lane_ys) + max(lane_ys)), min(lane_zs))
    for road_idx, road in enumerate(roads):
        road["id"] = road_idx
        road["x"] = tuple(x - origin[0] for x in road["x"])
        road["y"] = tuple(y - origin[1] for y in road["y"])
        road["z"] = tuple(z - origin[2] for z in road["z"])
    for t in traffic:
        x1, y1, z1, x2, y2, z2 = t["stop_line"]
        t["stop_line"] = (
            x1 - origin[0],
            y1 - origin[1],
            z1 - origin[2],
            x2 - origin[0],
            y2 - origin[1],
            z2 - origin[2],
        )

    name = Path(input_path).parent.name.encode() or b"lanelet2"
    map_data = {
        "agents": [],
        "roads": roads,
        "traffic": traffic,
        "objects": [],
        "lane_graph": {
            "n": len(lanes),
            "lane_ids": tuple(range(len(lanes))),
            "distances": tuple(lane_graph_distances(lanes)),
        },
        "scenario_id": name[:128].ljust(128, b"\0"),
        "dataset_name": b"lanelet2".ljust(32, b"\0"),
        "log_length": 0,
        "log_dt": 0.0,
        "objects_of_interest": (),
        "tracks_to_predict": (),
        "has_phase_section": True,
        "has_width_section": True,
        "has_zone_section": False,
    }
    report = {
        "crs": crs,
        "origin_local_xyz": origin,
        "lanes": len(lanes),
        "lane_links": sum(len(lane["exit_lanes"]) for lane in lanes),
        "dead_end_lanes": sum(1 for lane in lanes if not lane["exit_lanes"]),
        "loop_only_drivable_lanes": loop_lane_count,
        "drivable_dead_end_lanes": sum(
            1 for lane in lanes if lane["type"] == LANE_SURFACE_STREET and not lane["exit_lanes"]
        ),
        "lanes_without_entry": sum(1 for lane in lanes if not lane["entry_lanes"]),
        "dead_end_caps": dead_end_count,
        "edge_gaps_at_lane_crossings": edge_gap_count,
        "line_counts_by_type": {str(k): v for k, v in sorted(line_counts.items())},
        "traffic_lights": sum(t["type"] == TRAFFIC_CONTROL_TYPE_TRAFFIC_LIGHT for t in traffic),
        "stop_signs": sum(t["type"] == TRAFFIC_CONTROL_TYPE_STOP_SIGN for t in traffic),
        "junctions": junction_count,
        "traffic_detail": [
            {
                "id": t["id"],
                "type": t["type"],
                "regulatory_id": t["source_regulatory_id"],
                "junction_id": t["junction_id"],
                "phase_idx": t["phase_idx"],
                "heading_deg": round(math.degrees(t["heading"]), 1),
                "controlled_lanes": list(t["controlled_lanes"]),
            }
            for t in traffic
        ],
        "lane_length_m": [
            round(min(lane["length"] for lane in lanes), 2),
            round(max(lane["length"] for lane in lanes), 2),
        ],
        "extent_m": [round(max(lane_xs) - min(lane_xs), 1), round(max(lane_ys) - min(lane_ys), 1)],
    }
    return map_data, report


def validate_roundtrip(path, expected):
    data = read_bin(path)
    assert len(data["roads"]) == len(expected["roads"]) and len(data["traffic"]) == len(expected["traffic"]), (
        "round-trip count mismatch"
    )
    for road in data["roads"]:
        values = road["x"] + road["y"] + road["z"] + road["headings"] + (road["widths"] if "widths" in road else ())
        assert road["S"] >= 2 and all(math.isfinite(v) for v in values), (
            f"road {road['id']} is degenerate or non-finite"
        )


def main():
    args = parse_args()
    map_data, report = convert(args.input, cap_dead_ends=not args.no_cap_dead_ends, loop_only=args.loop_only)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_bin(map_data, args.output)
    validate_roundtrip(args.output, map_data)
    report["output"] = str(args.output)
    report["bytes"] = args.output.stat().st_size
    text = json.dumps(report, indent=2)
    args.report.write_text(text + "\n", encoding="utf-8")
    summary = {k: v for k, v in report.items() if k != "traffic_detail"}
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
