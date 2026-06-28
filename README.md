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
| Isochrones | `isochrone` | reachability polygons per time cutoff |
| Origin–destination matrix | `matrix` | parallel one-to-all (Rayon) |
| Spatial accessibility (2SFCA) | `access` | two-step floating catchment area |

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
      graph.rs          # CSR graph, (de)serialization
      osm.rs            # two-pass PBF → graph builder (ways + restriction relations)
      algo/             # Dijkstra, A*, turn-aware, and snapped routing
      isochrone.rs      # reachability polygons → GeoJSON
      accessibility.rs  # OD matrix + 2SFCA
  georoute-cli/         # `georoute` binary
```

Edges carry both **travel time** (the routing weight) and **length**, so the
same graph answers "fastest" and "how far" queries.

## Roadmap

- **v0.1 (done):** PBF parser, Dijkstra/A* + profiles, isochrones, OD matrix, 2SFCA.
- **Validated** against OSRM on Santiago — see [PARITY.md](PARITY.md) (median
  distance error 0.45 %).
- **v0.2 (in progress):** turn restrictions, spatial index + edge snapping, and
  distance-weighted mode — all done. Pure-topology parity vs OSRM is now **0.14 %
  median** (both minimizing distance). Next: Contraction Hierarchies for
  continental scale; concave-hull (alpha-shape) isochrones; GTFS public
  transport; Gaussian-decay 2SFCA (E2SFCA); PyO3 + WASM targets.
- **Validation:** cross-check times/routes against **OSRM** on a bounded area
  before optimizing.

## License

MIT OR Apache-2.0
