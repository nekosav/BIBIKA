"""Build one directed lane graph with detailed polylines from CARLA Map.

CARLA get_topology() supplies directed connectivity, not display geometry.
generate_waypoints() supplies dense geometry, not connectivity. Combine both;
never assume the two endpoints of a topology connection share a road/lane.
"""
from __future__ import annotations

from collections import defaultdict
import math


def point(w):
    loc = w.transform.location
    return {"x": loc.x, "y": loc.y, "z": loc.z,
            "road_id": w.road_id, "section_id": w.section_id,
            "lane_id": w.lane_id, "s": w.s}


def lane_key(w):
    return (w.road_id, w.section_id, w.lane_id)


def distance(a, b):
    return math.dist((a['x'], a['y'], a['z']), (b['x'], b['y'], b['z']))


def dedup_points(points, eps=0.015):
    output = []
    for p in points:
        if not output or distance(output[-1], p) > eps:
            output.append(p)
    return output


def polylength(points):
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def _anchor_id(w):
    # CARLA's waypoint IDs can coalesce within ~2 cm; include lane identity.
    # Rounded station also permits multiple independently created WP objects
    # at the same physical position to resolve to one node.
    return (lane_key(w), round(w.s, 2))


def _connector_geometry(start, end, resolution):
    """Best-effort directed traversal through intersection/road transitions.

    Topological connectivity always comes from get_topology(); this traversal
    only enriches its shape. A straight connector is explicitly flagged as a
    fallback if no convincing traversal reaches the target.
    """
    first, last = point(start), point(end)
    if distance(first, last) <= resolution * 1.5:
        return dedup_points([first, last]), False
    current = start
    points = [first]
    visited = set()
    max_steps = min(2000, max(10, int(distance(first, last) / resolution * 5) + 20))
    for _ in range(max_steps):
        if distance(point(current), last) <= resolution * 1.5:
            return dedup_points(points + [last]), False
        if not callable(getattr(current, 'next', None)):
            break
        options = current.next(resolution)
        if not options:
            break
        options = [wp for wp in options if _anchor_id(wp) not in visited]
        if not options:
            break
        # Prefer an exact lane/road destination; choose the spatially closest
        # next waypoint otherwise. Branches are not invented by interpolation.
        options.sort(key=lambda wp: (
            0 if lane_key(wp) == lane_key(end) else 1,
            distance(point(wp), last)))
        choice = options[0]
        if distance(point(choice), last) > distance(point(current), last) + resolution * 2:
            break
        visited.add(_anchor_id(choice))
        current = choice
        points.append(point(current))
    # Do not expose speculative partial geometry followed by a long straight
    # jump: return the honest two-point fallback instead.
    return dedup_points([first, last]), True


def build_map_graph(carla_map, resolution: float = 1.0):
    if not 0 < resolution <= 10 or not math.isfinite(resolution):
        raise ValueError('resolution must be finite and positive, <= 10')
    topology = list(carla_map.get_topology())
    sampled = list(carla_map.generate_waypoints(resolution))
    groups = defaultdict(list)
    anchors = defaultdict(dict)
    for wp in sampled:
        groups[lane_key(wp)].append(wp)
    for start, end in topology:
        anchors[lane_key(start)][_anchor_id(start)] = start
        anchors[lane_key(end)][_anchor_id(end)] = end
        groups.setdefault(lane_key(start), [])
        groups.setdefault(lane_key(end), [])

    nodes = []
    edges = []
    node_by_anchor = {}
    def get_node(w):
        key = _anchor_id(w)
        if key not in node_by_anchor:
            node_by_anchor[key] = len(nodes)
            nodes.append({"id": len(nodes), **point(w)})
        return node_by_anchor[key]

    # Build lane chains independent of topology edges. Split them at each
    # topology endpoint so the original graph can connect to a real node.
    # Sample points stay in edge.points, NOT in graph.nodes.
    lane_edges = 0
    lane_starts = []
    lane_ends = []
    for key in sorted(groups):
        wp_by_s = {}
        for wp in groups[key]:
            wp_by_s[round(wp.s, 3)] = wp
        for wp in anchors[key].values():
            wp_by_s[round(wp.s, 3)] = wp
        ordered = sorted(wp_by_s.values(), key=lambda w: w.s,
                         reverse=(key[2] > 0))
        if len(ordered) < 2:
            continue
        # Preserve sparse lane endpoints as routing anchors even if the CARLA
        # topology did not contain them. Avoid joining distinct road sections.
        important = {_anchor_id(w) for w in anchors[key].values()}
        important.update((_anchor_id(ordered[0]), _anchor_id(ordered[-1])))
        runs = []
        run = [ordered[0]]
        for wp in ordered[1:]:
            prev = run[-1]
            station_gap = abs(wp.s - prev.s)
            spatial_gap = distance(point(prev), point(wp))
            if station_gap > resolution * 3 + 0.1 or spatial_gap > max(5.0, resolution * 4):
                runs.append(run)
                run = [wp]
            else:
                run.append(wp)
        runs.append(run)

        for run in runs:
            if len(run) < 2:
                continue
            lane_starts.append(run[0])
            lane_ends.append(run[-1])
            chunk = [run[0]]
            for wp in run[1:]:
                chunk.append(wp)
                if _anchor_id(wp) in important or wp is run[-1]:
                    geometry = dedup_points([point(p) for p in chunk])
                    if len(geometry) >= 2:
                        a, b = get_node(chunk[0]), get_node(wp)
                        if a != b:
                            edges.append({"id": len(edges), "from": a, "to": b,
                                          "type": "lane", "road_id": key[0],
                                          "section_id": key[1], "lane_id": key[2],
                                          "length": polylength(geometry), "points": geometry})
                            lane_edges += 1
                    chunk = [wp]

    connector_edges = 0
    fallback_connectors = 0
    adjacency = defaultdict(list)
    for edge in edges:
        adjacency[edge['from']].append(edge['to'])

    def connected(source, target):
        pending, seen = [source], set()
        while pending:
            node = pending.pop()
            if node == target:
                return True
            if node not in seen:
                seen.add(node)
                pending.extend(adjacency[node])
        return False

    # Dense samples stop short of section boundaries. Only bridge chains when
    # CARLA's directed next() traversal confirms the destination lane/section.
    starts_by_lane = defaultdict(list)
    for wp in lane_starts:
        starts_by_lane[lane_key(wp)].append(wp)
    boundary_pairs = []
    for end in lane_ends:
        if not callable(getattr(end, 'next', None)):
            continue
        for successor in end.next(resolution):
            if lane_key(successor) == lane_key(end):
                continue
            for start in starts_by_lane[lane_key(successor)]:
                if (abs(start.s-successor.s) <= resolution * 1.5
                        and distance(point(start), point(successor)) <= resolution * 1.5
                        and distance(point(end), point(start)) <= resolution * 2.5):
                    boundary_pairs.append((end, start))

    for start, end in topology + boundary_pairs:
        a, b = get_node(start), get_node(end)
        if a == b:
            continue
        if connected(a, b):
            # Preserve topology segments even when dense sampling has a gap.
            continue
        geometry, fallback = _connector_geometry(start, end, resolution)
        if len(geometry) < 2:
            # Coincident section endpoints still need an explicit graph link.
            geometry = [point(start), point(end)]
        edges.append({"id": len(edges), "from": a, "to": b,
                      "type": "connection", "road_id": start.road_id,
                      "section_id": start.section_id, "lane_id": start.lane_id,
                      "length": polylength(geometry), "points": geometry,
                      "geometry_fallback": fallback})
        connector_edges += 1
        fallback_connectors += fallback
        adjacency[a].append(b)

    stats = {"topology_pairs": len(topology), "sampled_waypoints": len(sampled),
             "nodes": len(nodes), "edges": len(edges), "lane_edges": lane_edges,
             "connection_edges": connector_edges,
             "fallback_connections": fallback_connectors,
             "edges_with_intermediate_points": sum(len(e['points']) > 2 for e in edges)}
    return {"resolution_m": resolution, "stats": stats,
            "nodes": nodes, "edges": edges}


def make_map_cache(world, resolution=1.0):
    carla_map = world.get_map()
    graph = build_map_graph(carla_map, resolution)
    print(f"Map graph: {graph['stats']}", flush=True)
    return graph, carla_map.to_opendrive()
