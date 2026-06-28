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

| Metric (|geo − OSRM| / OSRM) | node snap | + turn restr. | **+ edge snapping** |
|---|---|---|---|
| Distance — median abs error | 0.47 % | 0.45 % | **0.34 %** |
| Distance — mean abs error | 2.75 % | 2.71 % | **2.00 %** |
| Distance — within ±2 % | 42 / 58 | 45 / 58 | **45 / 58** |
| Distance — within ±5 % | 48 / 58 | 48 / 58 | **52 / 58** |
| Distance — p90 / max abs | 12.4 / 23.4 % | 11.3 / 23.4 % | **6.7 / 23.2 %** |
| Time ratio geo/OSRM — median | 0.76 | 0.76 | 0.76 |

Reference route (Plaza de Armas → Puente Alto): georoute **29.36 km**, OSRM
**29.35 km** — a 10 m difference.

**Turn restrictions** (added after the first parity run): the Santiago extract
yields **5162** restrictions from 5638 `type=restriction` relations. They nudge
the aggregate metrics modestly (±2 % band 42→45/58) — random long routes diverge
mainly on the speed/length trade-off, not turn bans — but they change **28.8 %
of short urban routes** (250-pair sample), exactly where individual maneuvers
matter. The turn-aware route is never faster than the unrestricted one, as
expected (restrictions only remove options).

**Edge snapping** (third run): projecting query points onto the nearest road
*segment* (and routing from there with the partial-edge cost), instead of
snapping to the nearest vertex, sharply tightens the tail — **p90 11.3 → 6.7 %**,
within ±5 % 48 → 52/58 — because the entry/exit point now matches OSRM's. It is
backed by a uniform-grid spatial index that also makes snapping **~700× faster**
than the previous O(n) vertex scan (25 ms → 35 µs per query on 737k nodes;
335 ms one-time index build). The residual max ~23 % is a couple of routes where
the speed/length objective genuinely picks a different road.

## Pure-topology parity (both engines minimize distance)

The time-weighted comparison above conflates two things: network topology and
the speed profile. Making *both* engines minimize **distance** removes the
profile entirely, so the residual gap is pure network + snapping. OSRM is
re-extracted with a distance-weighted profile (`car.lua` with
`weight_name = 'distance'`, served on :5001); georoute uses `--metric distance`.
Run `python3 scripts/osrm_parity_distance.py 60`.

| Metric (|geo − OSRM| / OSRM) | time-weighted | **distance-weighted** |
|---|---|---|
| Distance — median abs error | 0.34 % | **0.139 %** |
| Distance — mean abs error | 2.00 % | **0.81 %** |
| Distance — p90 abs | 6.7 % | **1.87 %** |
| Distance — within ±1 % | — | 46 / 58 |
| Distance — within ±2 % | — | **53 / 58** |
| Distance — max abs | 23.2 % | 9.9 % |

Reference route (distance-optimal): georoute **23.21 km** vs OSRM **23.17 km**
(40 m). With the objective held equal, georoute reproduces OSRM's shortest paths
to a **0.14 % median** and p90 under 2 % — strong evidence the graph and search
are equivalent to the reference engine. This also confirms the earlier tail was
the speed profile, not a routing defect. The handful of ~10 % outliers trace to
`via`-way restrictions (skipped) and richer access-tag handling in `car.lua`.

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

## Known limitations this surfaces (→ v0.2)

1. ~~**Turn restrictions**~~ — **done.** `no_*` / `only_*` via-node restrictions
   are parsed and enforced through edge-based turn-aware search. `via`-way
   restrictions remain unsupported. Isochrones and OD matrices are still
   node-based (turn-agnostic).
2. ~~**Node snapping vs edge snapping**~~ — **done.** A uniform-grid spatial
   index (`index.rs`) snaps to the nearest road *segment* with projection, and
   `route_snapped` (`algo/snap.rs`) routes from the projected point with
   multi-source/multi-target partial-edge costs. ~700× faster snapping, too.
3. ~~**Distance-weighted mode**~~ — **done.** `--metric distance` routes by
   length; the pure-topology comparison above isolates network parity from the
   profile and confirms 0.14 % median agreement with OSRM.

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
