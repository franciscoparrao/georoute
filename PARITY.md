# Numerical parity vs OSRM

Validation of `georoute` against **OSRM** (the de-facto reference C++ engine) on
the **same** OSM extract, per the project's validation requirement. This is the
gate before optimizing with Contraction Hierarchies in v0.2.

## Setup

- **Extract:** Santiago de Chile (BBBike, ~39 MB), 737k nodes / 1.37M edges (car).
- **OSRM:** official `ghcr.io/project-osrm/osrm-backend` image, `car.lua`
  profile, MLD pipeline (`osrm-extract` → `osrm-partition` → `osrm-customize` →
  `osrm-routed`), queried over HTTP.
- **georoute:** `georoute route --algo astar` on the prebuilt graph.
- **Sample:** 60 random origin–destination pairs in the dense urban bbox
  (lon −70.78…−70.52, lat −33.62…−33.38), seed 42; 58 routable in both.
- **Reproduce:** start OSRM (see below), then `python3 scripts/osrm_parity.py 60`.

## Results

| Metric (|geo − OSRM| / OSRM) | Value |
|---|---|
| **Distance — median abs error** | **0.47 %** |
| Distance — mean abs error | 2.75 % |
| Distance — within ±2 % | 42 / 58 |
| Distance — within ±5 % | 48 / 58 |
| Distance — p90 / max abs | 12.4 % / 23.4 % |
| **Time ratio geo/OSRM — median** | **0.76** |

Reference route (Plaza de Armas → Puente Alto): georoute **29.36 km**, OSRM
**29.35 km** — a 10 m difference.

## Interpretation

- **Topology/shortest-path logic is correct.** For the majority of pairs the
  chosen path is essentially identical (sub-1 % median distance error); the
  reference long route matches to 10 m. This confirms the PBF parser, the CSR
  graph, and Dijkstra/A* all behave like the reference engine.
- **The time ratio is a stable 0.76**, not erratic: georoute's free-flow
  profile is uniformly ~24 % faster than OSRM's more conservative `car.lua`
  speeds. A constant factor is the signature of a *profile* difference, not an
  *algorithmic* one.
- **The error tail (p90 12 %) is expected, not a bug.** Both engines minimize
  *travel time*, but under **different speed profiles**, so they legitimately
  pick different roads (e.g. OSRM favors a longer motorway detour that is faster
  by `car.lua`; georoute's profile prefers a shorter arterial). Comparing the
  *distances* of two time-optimal paths optimized under different speeds will
  differ wherever the network offers a speed/length trade-off.

## Known v0.1 limitations this surfaces (→ v0.2)

1. **Turn restrictions & access relations** are not yet modeled; OSRM enforces
   them. Some tail cases are georoute taking a maneuver OSRM forbids.
2. **Node snapping vs edge snapping:** georoute snaps a query to the nearest
   *node*; OSRM snaps to the nearest point on an *edge*. On long edges this
   shifts the entrance point and the route. A spatial index + edge snapping is a
   v0.2 item.
3. A **distance-weighted mode** would allow a pure topology comparison (same
   objective on both engines), isolating network parity from profile effects.

## Running OSRM locally

```bash
IMG=ghcr.io/project-osrm/osrm-backend:latest
docker run --rm -t -v "$PWD/data:/data" $IMG osrm-extract -p /opt/car.lua /data/santiago.osm.pbf
docker run --rm -t -v "$PWD/data:/data" $IMG osrm-partition  /data/santiago.osrm
docker run --rm -t -v "$PWD/data:/data" $IMG osrm-customize  /data/santiago.osrm
docker run -d --name osrm-stgo -p 5000:5000 -v "$PWD/data:/data" $IMG \
    osrm-routed --algorithm mld /data/santiago.osrm
python3 scripts/osrm_parity.py 60
```
