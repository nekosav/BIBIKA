# BIBIKA CARLA Adapter v0.9

Unified CARLA synchronous simulation engine, HTTP API, UDP control loop, and TCP route transport.

## Install

```bash
cd ~/BIBIKA/carla_adapter
source .venv/bin/activate
python -m pip install -e .
carla_adapter --config config.json
```

Launch the demo in a second terminal:

```bash
source ~/BIBIKA/carla_adapter/.venv/bin/activate
demo_controller --target-speed 5
```

The adapter listens on TCP `127.0.0.1:25002`; the demo controller connects to it and automatically reconnects. State and steering/throttle/brake continue over UDP `25000/25001`.

Dispatch reads `GET /health` to discover the active vehicle for video. The response includes `running` and, after the first vehicle snapshot, `actor_id`. Starting the camera requires `running: true`. See the [video manager setup](../video_manager/README.md).

Set `no_buildings` in `config.json` to `true` to remove map obstacles and their collisions, including buildings, walls, fences, guardrails, vegetation, poles, traffic signs, traffic lights, and other props tagged `Static` or `Dynamic` by CARLA. Set it to `false` to restore those objects. Restart the adapter to apply the setting to the current CARLA world.

After restarting the adapter, the offsets in `config.json` apply to each `/vehicle/teleport` request and default to `0.0`. `lateral_offset` and `longitudinal_offset` shift the destination in metres relative to the requested yaw. Positive values shift right and forward, and negative values shift left and backward. `heading_offset` adds degrees to the vehicle's final yaw, with positive values turning right and negative values turning left.

## UDP state packet

`STATE` contains nine little-endian `float64` values (72 bytes) in this order:
`[frame, sim_time, x, y, yaw, vx, vy, speed, yaw_rate]`. CARLA's Z angular
velocity is converted to radians per second for `yaw_rate`. Simulink's UDP
Receive block reads a `[9, 1]` vector of doubles.

## Route upload and activation

In `config.json`, `topology_resolution` sets the map sample spacing in metres. Set `route_resolution` to a larger value to thin the points Dispatch uploads to the controller. Dispatch measures spacing along each edge and keeps edge endpoints and the first two route points for the starting heading. If the setting is omitted, Dispatch uses the full route geometry.

For now, upload/replacement requires stop mode. `POST /vehicle/route` returns HTTP 202 as soon as the route is accepted into the adapter queue, NOT when Simulink has received it.

```bash
curl -X POST http://127.0.0.1:8080/vehicle/stop -H 'Content-Type: application/json' -d '{}'
curl -X POST http://127.0.0.1:8080/vehicle/route \
  -H 'Content-Type: application/json' \
  -d '{"route_id":12,"points":[{"x":10.0,"y":20.0},{"x":11.0,"y":20.4},{"x":12.0,"y":21.2},{"x":13.0,"y":22.5}]}'
curl http://127.0.0.1:8080/vehicle/route/status
# Only after status "ready":
curl -X POST http://127.0.0.1:8080/vehicle/resume -H 'Content-Type: application/json' -d '{}'
```

`GET /vehicle/route/status` returns `route_id`, `point_count`, `status`, `controller_connected`, `error`. Status values: `empty`, `pending`, `transferring`, `ready`, `active`, `failed`. On TCP disconnection, a submitted route becomes pending until it is resent to the next TCP client. If a route is uploaded, the CARLA loop will brake while no route is ready/active, even if UDP commands arrive. `resume` rejects (409) unless a submitted route is loaded. With no route submitted, original manual/speed-control operation is preserved.

Routes are limited by `route_max_points` (default 1000); require at least two points, finite x/y, uint32 route_id. Re-sending identical data with the same route_id is idempotent; using the same ID for different data gives HTTP 409. Use a NEW route ID for every changed route.

### TCP wire format

Adapter = TCP server, Simulink/demo controller = TCP client.

**Route** (adapter → controller):

- header: little-endian `struct '<4sII'` — magic `RTE1`, uint32 route_id, uint32 point_count.
- payload: `point_count` pairs little-endian `struct '<dd'` — x and y in CARLA world metres.
- TCP is a *stream*, so the receiver must read exactly 12 header bytes, then exactly `16 * point_count` payload bytes; calls to recv() are not message boundaries.

**ACK** (controller → adapter):

- little-endian `struct '<4sIB'` — magic `ACK1`, uint32 route_id, uint8 result (1 accepted, 0 rejected).
- ACK is sent only after the full route has been checked and installed in the controller's local buffer.

The demo controller uses fixed-size storage `1000 x 2` (configurable with `--max-route-points`) and separately records `point_count`. The unused rows are ignored. Transfer is on change only; no repeated path points in the UDP control packets.

**Note:** the demo controller **does not implement path following**. It still regulates forward speed using UDP and leaves `steer=0`; its TCP component only receives, stores and ACKs routes.

### Integration notes

The RouteManager serves TCP on a separate thread; CARLA simulation ticks never wait for the route transfer. The CARLA loop is still the only owner of `world.tick()` and `vehicle.apply_control()`. Transport and physics behavior of v0.8 remain unchanged otherwise. Before a new route starts, Dispatch should call `/vehicle/stop`, optionally `/vehicle/teleport`, upload the route, wait for `ready`, then `/vehicle/resume`.

If you replace source files in the existing repository, copy `route_protocol.py`, `route_manager.py`, and updated `main.py`, `engine.py`, `api.py`, `config.py`, `demo_controller.py`; add the new config keys. Update editable installation with `python -m pip install -e .`.

### Testing

```bash
python -m pip install -e '.[dev]'
pytest -q
```

Pure-Python automated tests cover routes, bytes framing and ACK, fixed-size buffer and HTTP validation. Real CARLA and Simulink integration have not been run in this environment.
