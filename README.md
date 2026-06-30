# georoute

**Routing and accessibility over OSM networks, in Rust.** A lightweight,
pure-Rust alternative to OSRM/Valhalla/r5, focused on **territorial-equity
analysis** — access to hospitals, schools and services — rather than
turn-by-turn navigation.

Part of the author's family of Rust geospatial engines (SurtGIS, Hydroflux,
Smelt, Anvil, Cantus, Criterium).

> **Status:** v0.1 (MVP) — parser, routing, isochrones, OD matrix and 2SFCA all
> working and tested end-to-end. See [roadmap](#roadmap).

## What it does

| Capability | Command | Notes |
|---|---|---|
| OSM PBF → routable graph | `build` | CSR graph, car/foot profiles, turn restrictions |
| Fastest/shortest path A→B | `route` | Dijkstra or A*, turn-aware, edge-snapped, `--metric time\|distance` |
| Contraction Hierarchies | `ch` | preprocess for ~180× faster queries (`--turns` for turn-aware) |
| Public transport (GTFS) | `transit` | RAPTOR earliest-arrival reachability with transfers |
| Door-to-door multimodal | `multimodal` | walk → transit → walk, combined reachability/isochrone |
| Isochrones | `isochrone` | reachability polygons (convex or `--concave` hull) |
| Origin–destination matrix | `matrix` | parallel one-to-all (Rayon) |
| Spatial accessibility (2SFCA) | `access` | two-step floating catchment area (car/foot or transit) |

## Install

```bash
cargo build --release
# binary at target/release/georoute
```

## Quick start

```bash
# 1. Build a graph from an OSM extract (download e.g. a comuna from Geofabrik/BBBike)
georoute build area.osm.pbf --profile car -o area-car.grt

# 2. Fastest route between two lon,lat points → GeoJSON LineString on stdout
georoute route -g area-car.grt --from " -70.65,-33.44" --to " -70.60,-33.40"

# 3. Isochrones (10/20/30 min) → GeoJSON FeatureCollection
georoute isochrone -g area-car.grt --from " -70.65,-33.44" --minutes 10,20,30 > iso.geojson

# 4. OD travel-time matrix (minutes) → CSV
georoute matrix -g area-car.grt --origins origins.csv --destinations hospitals.csv

# 5. 2SFCA accessibility to hospitals (30-min catchment) → CSV
georoute access -g area-car.grt --demand population.csv --supply hospitals.csv --minutes 30

# 6. (optional) Preprocess Contraction Hierarchies, then route ~180× faster
georoute ch -g area-car.grt --metric time -o area-car.chg
georoute route -g area-car.grt --ch area-car.chg --from " -70.65,-33.44" --to " -70.60,-33.40"
```

The node-based CH is turn-agnostic; `--turns` builds a turn-aware (edge-based)
hierarchy that honors restrictions. The turn-aware CH is exact but heavy
(Santiago: ~95 min build, 247 MB, 3.8 M shortcuts) — its payoff is in
server/batch use where the load amortizes over many queries, not one-shot CLI
calls. Omit `--ch` for an always-correct turn-aware search without preprocessing.

## HTTP server

`georoute-server` loads the graph (and optional CH) once and answers queries
over JSON — this is where CH pays off (load the heavy data once, answer in
sub-millisecond).

```bash
georoute-server area-car.grt --ch area-car.chg --bind 127.0.0.1:8080

curl "localhost:8080/health"
curl "localhost:8080/route?from=-70.65,-33.44&to=-70.60,-33.40&ch=true"
curl "localhost:8080/isochrone?from=-70.65,-33.44&minutes=10,20,30"
curl -X POST localhost:8080/matrix -d '{"origins":[[-70.65,-33.44]],"destinations":[[-70.60,-33.40]]}'
curl -X POST localhost:8080/access -d '{"demand":[[-70.65,-33.44,400000]],"supply":[[-70.60,-33.40,500]],"minutes":30}'
```

Routing scratch buffers are pooled, so concurrent requests don't reallocate the
O(n) search arrays. The server is offline and self-contained — no external
routing API is contacted.

## Public transport (GTFS)

Transit reachability uses **RAPTOR** over a GTFS feed (unzipped directory). It
computes earliest-arrival times for a departure time and service date, with foot
transfers between nearby stops; the round number is the transfer count.

```bash
# Stops reachable from a point in ≤45 min by transit, leaving 08:00 on 2026-06-29
georoute transit --gtfs feed/ --date 20260629 --from -70.65,-33.44 \
    --departure 08:00 --max-minutes 45 > reachable_stops.geojson
```

Access to stops is by straight-line walking (`--walk-radius`).

#### Real-time (optional)

Build with `--features gtfs-rt` to apply a **GTFS-Realtime** feed (delays,
cancellations) on top of the schedule, turning isochrones from "by timetable"
into "by the bus that's actually coming":

```bash
cargo build --release --features gtfs-rt
georoute transit --gtfs feed/ --date 20260629 --from -70.65,-33.44 \
    --departure 08:00 --rt realtime.pb
```

The feed is a local `.pb` file you supply — georoute decodes it with a
hand-rolled protobuf reader (no `prost`/`protoc`, no extra dependencies) and
never fetches it over the network, keeping the engine offline by default.

### Door-to-door multimodal

`multimodal` chains street-network walking and transit: walk to stops over the
**foot graph**, ride (RAPTOR), then walk out — all as one combined reachability
pass that automatically takes the best of walking the whole way or
walk-transit-walk. Needs a `foot`-profile graph.

```bash
# Door-to-door travel time, leaving 08:00
georoute multimodal -g foot.grt --gtfs feed/ --date 20260629 \
    --from -70.65,-33.44 --to -70.60,-33.40 --departure 08:00

# Multimodal isochrone (reachable area in ≤45 min) → GeoJSON polygon
georoute multimodal -g foot.grt --gtfs feed/ --date 20260629 \
    --from -70.65,-33.44 --departure 08:00 --max-minutes 45 > iso.geojson
```

**Transit accessibility (2SFCA).** `access` measures spatial access by
public-transport door-to-door time when given a GTFS feed — revealing the
inequity faced by those who depend on transit, distinct from the car map:

```bash
georoute access -g foot.grt --demand population.csv --supply hospitals.csv \
    --minutes 30 --gtfs feed/ --date 20260629 --departure 08:00
```

With `--to`, the journey is reconstructed leg by leg (walk → ride → transfer →
walk) with stop names and board/alight times, as JSON:

```json
{"total_minutes":3.0,"depart":"07:59","arrive":"08:02","legs":[
  {"mode":"walk","minutes":0.0,"from":[...],"to":[...]},
  {"mode":"transit","from_stop":"Plaza","to_stop":"Hospital","depart":"08:00","arrive":"08:02"},
  {"mode":"walk","minutes":0.0,"from":[...],"to":[...]}]}
```

CSV inputs are `id,lon,lat[,value]` with an optional header; `value` is
population for demand points and capacity for supply points.

## Library API

```rust
use georoute_core::{osm, Profile, algo, isochrone::isochrones};

let g = osm::graph_from_pbf("area.osm.pbf", &Profile::car())?;
let from = g.nearest_node([-70.65, -33.44]).unwrap().0;
let to   = g.nearest_node([-70.60, -33.40]).unwrap().0;

let path = algo::astar_path(&g, from, to).unwrap();
println!("{:.1} min, {:.0} m", path.time_s / 60.0, path.length_m);

let bands = isochrones(&g, from, &[600.0, 1200.0]); // 10, 20 min
```

See `crates/georoute-core/examples/santiago_access.rs` for a full run.

## Architecture

```
crates/
  georoute-core/        # library
    src/
      geo.rs            # haversine + convex hull (dependency-free)
      profile.rs        # car / foot speed & access rules
      restriction.rs    # turn-restriction table (no_* / only_*)
      index.rs          # grid spatial index → edge snapping
      ch.rs             # Contraction Hierarchies (preprocess + bidirectional query)
      graph.rs          # CSR graph, (de)serialization
      osm.rs            # two-pass PBF → graph builder (ways + restriction relations)
      algo/             # Dijkstra, A*, turn-aware, and snapped routing
      isochrone.rs      # reachability polygons → GeoJSON
      accessibility.rs  # OD matrix + 2SFCA
  georoute-cli/         # `georoute` binary
  georoute-server/      # `georoute-server` HTTP binary (axum)
```

Edges carry both **travel time** (the routing weight) and **length**, so the
same graph answers "fastest" and "how far" queries.

## Roadmap

- **v0.1 (done):** PBF parser, Dijkstra/A* + profiles, isochrones, OD matrix, 2SFCA.
- **Validated** against OSRM on Santiago — see [PARITY.md](PARITY.md) (median
  distance error 0.45 %).
- **v0.2 (in progress):** turn restrictions, spatial index + edge snapping,
  distance-weighted mode, **Contraction Hierarchies** (node-based and turn-aware)
  — all done. Parity vs OSRM is **0.14 % median** (pure topology); CH gives
  **~180× faster** queries (Santiago: 93 ms → 0.5 ms, exact vs Dijkstra). Next:
  concave-hull (alpha-shape) isochrones; GTFS public transport; Gaussian-decay
  2SFCA (E2SFCA); PyO3 + WASM targets.

A standalone overview (engine detail, applications, roadmap) lives in
[`docs/georoute.html`](docs/georoute.html).

## Performance (Santiago, 737k nodes / 1.37M edges)

| Operation | Cost |
|---|---|
| Build graph from PBF | ~10 s, 135 MB |
| Snap query (spatial index) | 35 µs (vs 25 ms brute force) |
| Point-to-point (plain Dijkstra) | ~93 ms |
| Point-to-point (Contraction Hierarchies) | **~0.5 ms** (180× faster) |
| CH preprocessing (one-time) | ~4.4 min, 1.34 M shortcuts |
- **Validation:** cross-check times/routes against **OSRM** on a bounded area
  before optimizing.

## License

MIT OR Apache-2.0
