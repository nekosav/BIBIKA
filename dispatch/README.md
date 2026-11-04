# Dispatch MVP

Go HTTP service + browser Canvas map viewer for CARLA adapter.

## Run

Requires Go 1.22+ and running CARLA Python adapter:

```bash
CARLA_ADAPTER_URL=http://127.0.0.1:8000 go run .
```

Open http://localhost:8080/web/ . Override server bind address with `DISPATCH_ADDR=:8081`.

## API

Go proxies:
- `GET /api/vehicle/state` -> `GET /vehicle/state` (poll every 200 ms)
- `GET /api/map/topology` -> `GET /map/topology` (cache 1 minute, `?refresh=1` forces refresh)
- `GET /api/map/opendrive` -> `GET /map/opendrive` (raw response, not parsed)

Topology schema (directed graph with polylines):

```json
{
  "resolution_m": 1,
  "nodes": [
    {"id": 0, "x": 10, "y": 20, "z": 0, "road_id": 1, "section_id": 0, "lane_id": -1, "s": 0},
    {"id": 1, "x": 12, "y": 21.2, "z": 0, "road_id": 1, "section_id": 0, "lane_id": -1, "s": 2.5}
  ],
  "edges": [
    {"id": 0, "from": 0, "to": 1, "type": "lane", "road_id": 1, "section_id": 0, "lane_id": -1,
     "length": 2.5, "points": [{"x": 10, "y": 20}, {"x": 11, "y": 20.4}, {"x": 12, "y": 21.2}]}
  ]
}
```

`nodes[*].id` and `edges[*].id` must be unique, and `from`/`to` must reference existing nodes. Supported edge types are `lane` and `connection`.

The canvas draws `lane` polylines in solid blue and `connection` polylines as orange dashes. Each edge is directed from `from` to `to`. The viewer does not yet compute routes, but IDs and lengths are available for adjacency lists and shortest-path routing.

Canvas uses positive X right and positive Y down, matching the CARLA XY orientation for a top-down visualization. CARLA yaw (degrees) is applied directly to the triangle as a Canvas clockwise rotation. Coordinates are metres; scale is pixels/metre.

This topology is still a set of lane centerlines, **not** lane polygons or full OpenDRIVE road rendering. Junction connections, lane widths, and road boundaries would require additional data.

## Test

```bash
go test ./...
```

## Diagnostics

The UI shows **nodes**, **lane/connection edges**, **total polyline points**, **curved edges** (max chord deviation over 0.15m), and **max deviation**. Count of edges may remain constant even after increased sampling resolution.

To bypass topology cache, click **Обновить карту**, and hard-reload the browser. The Go server serves embedded web assets; **restart `go run .` after editing the sources**.

Check upstream and proxy data:

```bash
curl -s http://127.0.0.1:8000/map/topology | python3 -c 'import json,sys; a=json.load(sys.stdin); es=a["edges"]; print("edges",len(es),"points",sum(len(e.get("points",[])) for e in es));print("sample",len(es[0].get("points",[])) if es else 0)'
curl -s 'http://127.0.0.1:8080/api/map/topology?refresh=1' | python3 -c 'import json,sys; a=json.load(sys.stdin); es=a["edges"];print("edges",len(es),"points",sum(len(e.get("points",[])) for e in es))'
```
