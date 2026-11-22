from types import SimpleNamespace
from carla_adapter.map_graph import build_map_graph, make_map_cache

class Waypoint:
    def __init__(self, road, lane, s, y=0, section=0):
        self.road_id, self.lane_id, self.section_id = road, lane, section
        self.s = s
        self.transform = SimpleNamespace(location=SimpleNamespace(x=s + (road-1)*10, y=y, z=0))
    def next(self, step):
        return []

class Map:
    def __init__(self):
        self.a = Waypoint(1, -1, 0, 0)
        self.b = Waypoint(1, -1, 4, 4)
        self.c = Waypoint(2, -1, 0, 4)
        self.d = Waypoint(2, -1, 4, 4)
    def generate_waypoints(self, resolution):
        count = round(4/resolution)
        return ([Waypoint(1, -1, 4*i/count, (4*i/count)**2/4) for i in range(count+1)] +
                [Waypoint(2, -1, 4*i/count, 4) for i in range(count+1)])
    def get_topology(self):
        return [(self.b, self.c)]  # Different road IDs, exactly user's failure case
    def to_opendrive(self):
        return '<OpenDRIVE/>'

def test_cross_road_topology_still_generates_curved_lane_polylines():
    graph = build_map_graph(Map(), 1)
    assert graph['stats']['topology_pairs'] == 1
    assert graph['stats']['connection_edges'] == 1
    assert graph['stats']['lane_edges'] == 2
    curved = next(e for e in graph['edges'] if e['type']=='lane' and e['road_id']==1)
    assert len(curved['points']) == 5
    assert curved['points'][2]['y'] == 1
    assert curved['points'][2]['y'] != 2

def test_resolution_changes_geometry_not_topological_node_count():
    coarse = build_map_graph(Map(), 2)
    fine = build_map_graph(Map(), .5)
    assert len(coarse['nodes']) == len(fine['nodes'])
    assert sum(len(e['points']) for e in fine['edges']) > sum(len(e['points']) for e in coarse['edges'])

def test_topology_connection_links_real_lane_nodes():
    graph = build_map_graph(Map(), 1)
    connector = next(e for e in graph['edges'] if e['type']=='connection')
    source, target = graph['nodes'][connector['from']], graph['nodes'][connector['to']]
    assert source['road_id'] == 1 and target['road_id'] == 2
    assert any(e['type']=='lane' and e['to']==connector['from'] for e in graph['edges'])
    assert any(e['type']=='lane' and e['from']==connector['to'] for e in graph['edges'])

def test_no_phantom_edges_through_disconnected_sections():
    class Broken(Map):
        def generate_waypoints(self, resolution):
            return [Waypoint(1, -1, 0), Waypoint(1, -1, 1),
                    Waypoint(1, -1, 20), Waypoint(1, -1, 21)]
        def get_topology(self):
            return []
    graph = build_map_graph(Broken(), 1)
    assert len(graph['edges']) == 2
    assert all(edge['length'] == 1 for edge in graph['edges'])

def test_topology_cached_once():
    graph, xodr = make_map_cache(SimpleNamespace(get_map=lambda: Map()), 1)
    assert xodr == '<OpenDRIVE/>'
    assert len(graph['nodes']) > 0

def test_positive_lane_travel_direction_descending_s():
    class Positive(Map):
        def get_topology(self): return []
        def generate_waypoints(self, resolution):
            return [Waypoint(1, 1, s) for s in (0,1,2,3,4)]
    graph = build_map_graph(Positive(), 1)
    e = graph['edges'][0]
    assert e['points'][0]['s'] == 4
    assert e['points'][-1]['s'] == 0


def test_adjacent_sections_link_through_directed_waypoint_successor():
    before = [Waypoint(1, -1, s, section=0) for s in (0, 1)]
    after = [Waypoint(1, -1, s, section=1) for s in (2, 3)]
    before[-1].next = lambda step: [after[0]]

    class Sections(Map):
        def generate_waypoints(self, resolution): return before + after
        def get_topology(self): return [(before[0], before[-1]), (after[0], after[-1])]

    graph = build_map_graph(Sections(), 1)
    connections = [e for e in graph['edges'] if e['type'] == 'connection']
    assert len(connections) == 1
    source = graph['nodes'][connections[0]['from']]
    target = graph['nodes'][connections[0]['to']]
    assert (source['section_id'], target['section_id']) == (0, 1)
    assert connections[0]['length'] == 1


def test_sparse_same_lane_topology_is_preserved():
    class Sparse(Map):
        def generate_waypoints(self, resolution): return [self.a, self.b]
        def get_topology(self): return [(self.a, self.b)]

    graph = build_map_graph(Sparse(), 1)
    assert len(graph['edges']) == 1
    edge = graph['edges'][0]
    assert graph['nodes'][edge['from']]['s'] == 0
    assert graph['nodes'][edge['to']]['s'] == 4
    assert edge['geometry_fallback'] is True


def test_coincident_section_endpoints_keep_graph_connection():
    before = [Waypoint(1, -1, s, section=0) for s in (0, 1)]
    after = [Waypoint(1, -1, s, section=1) for s in (1, 2)]
    before[-1].next = lambda step: [after[-1]]

    class Sections(Map):
        def generate_waypoints(self, resolution): return before + after
        def get_topology(self): return []

    graph = build_map_graph(Sections(), 1)
    connection = next(e for e in graph['edges'] if e['type'] == 'connection')
    assert connection['length'] == 0
    assert len(connection['points']) == 2
