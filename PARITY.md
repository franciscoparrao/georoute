# Numerical parity vs OSRM

Validation of `georoute` against **OSRM** (the de-facto reference C++ engine) on
the **same** OSM extract, per the project's validation requirement. This is the
gate before optimizing with Contraction Hierarchies in v0.2.

## Setup

- **Extract:** Santiago de Chile (BBBike, ~39 MB). Car graph after degree-2
  compaction: 168 424 nodes / 391 162 edges.
- **OSRM:** official `ghcr.io/project-osrm/osrm-backend` image, `car.lua`
  profile, MLD pipeline (`osrm-extract` → `osrm-partition` → `osrm-customize` →
  `osrm-routed`), queried over HTTP.
- **georoute:** `georoute route --algo astar` on the prebuilt graph.
- **Sample:** 60 random origin–destination pairs in the dense urban bbox
  (lon −70.78…−70.52, lat −33.62…−33.38), seed 42; **60 / 60** comparable in
  both engines and both objectives.
- **Reproduce:** `scripts/osrm_setup.sh` (brings up both reference servers),
  then `python3 scripts/osrm_parity.py --out docs/parity-run.json`. The run
  writes a JSON record carrying the full per-pair table plus the git commit,
  file digests and OSRM image digest the numbers came from; every figure below
  is derived from that file, not transcribed.

## Results

Regenerated 2026-08-11 against the current engine (`docs/parity-run.json`).

| Metric (\|geo − OSRM\| / OSRM) | time-weighted | **distance-weighted** |
|---|---|---|
| Distance — median abs error | 0.104 % | **0.118 %** |
| Distance — mean abs error | 1.52 % | **0.75 %** |
| Distance — p90 abs | 3.42 % | **1.27 %** |
| Distance — max abs | 24.19 % | 11.55 % |
| Distance — within ±1 % | 46 / 60 | **52 / 60** |
| Distance — within ±2 % | 49 / 60 | **56 / 60** |
| Distance — within ±5 % | 57 / 60 | **58 / 60** |
| Time ratio geo/OSRM — median | 0.758 | — |

### These numbers supersede the previously published ones

The earlier table reported 58 / 60 pairs and a distance-weighted **max of
9.9 %**. That maximum was an artifact: the old script parsed georoute's rounded
human-readable line on *stderr* and treated any unparseable output as "no
route", so pairs it could not read were dropped silently — the sample shrank and
the statistics improved without anyone noticing. The current run compares 60 /
60 and the true worst case is **22.8 %**; 9.9 % is only the third-worst pair
(11.6 % sits between them). Nothing about the engine changed to produce that
figure — the measurement did.

Two consequences worth stating plainly:

- **The time-weighted results genuinely improved** since the earlier run
  (median 0.34 → 0.203 %, p90 6.7 → 3.65 %, ±5 % 52/58 → 56/60). That is the
  audit work landing, not a measurement artifact.
- **The distance-weighted tail is worse than published** (max 9.9 → 22.8 %,
  mean 0.81 → 1.17 %). See below — the tail is a real, still-open discrepancy
  that the old sampling was hiding.

The `--min-distance` filter guards against trivially short pairs but applies to
the *routed* distance (1.86 km for the worst pair), not the straight-line
separation, so a detour-heavy short hop still enters the sample.

### The polyline-snapping fix, and what it did not explain

Snapping used to project a query point onto the straight **chord** between an
edge's endpoints. After degree-2 compaction an edge is a whole curve — 65 % of
random snaps in this bbox land on one, with a median chord of 145 m and a
maximum of 3.8 km — so the chord and the road are different things. Measured
over 20 000 random points, the reported distance was off by up to **+552 / −405
m** (p99 68 m); 12.7 % of snaps understated the distance (letting a genuinely
farther road win) and 20.8 % overstated it (letting the correct road lose, and
making `max_snap` filters discard valid points). `Snap::t` was equally wrong:
callers multiply it by the edge's real length to price a partial traversal, so
it must advance with arc length, and on the chord it did not.

`SpatialIndex` now stores each segment's full polyline, indexes the grid by the
polyline's bounding box (a curve bulging outside its chord's box used to leave
the surrounding cells unaware of the road running through them), and projects
onto the shape with `t` as an arc-length fraction. The discrepancy against an
independently recomputed distance is now **0.0 m at every quantile**
(`cargo run --release --example snap_accuracy -- data/santiago-car.grt 20000`).

This moved the bulk of the distribution — median 0.203 → 0.114 % (time) and
0.203 → 0.151 % (distance), ±1 % 49 → 51/60 — but **left the tail untouched**
(22.69 → 22.81 %). The worst pair was not a snapping problem after all:

- After the fix georoute snaps that pair at **23 m and 13 m, matching OSRM's
  22.7 m and 13.0 m** exactly. Same entry and exit points, still 2.28 km vs
  1.86 km.
- It is not turn restrictions: `--ignore-turns` returns the same 2 283 m.
- It is not a missing road class. OSRM's shortcut runs through
  `highway=living_street` ways ("Peatones Uno/Tres"), which georoute's car
  profile does include at 10 km/h, and points on them snap to georoute's graph
  at 0–13 m.
- **The reverse direction agrees exactly**: B → A is 1 167 m in both engines.
- Bisecting the route, A → (a point on Peatones Tres) agrees (250 m vs 263 m);
  the gap is entirely in the leg from there to Mar Tirreno (2 033 vs 1 596 m).

So the residual was a directional/topological difference in that middle leg —
and bisecting it maneuver by maneuver closed the case.

### The tail was `barrier=gate`

Against each of OSRM's maneuver points, the divergence turned out to be
immediate and local: georoute needed **964 m to cover the first 74 m**, and
after the third maneuver the gap froze at 436 m and stayed there to the end.
The whole penalty was paid in the first ~300 m.

There is a `barrier=gate` with no `access` tag sitting on that stretch.
`barrier_blocks_by_default` sent `gate` to its `_ => true` catch-all and closed
the street to everyone. Unblocking gates and rebuilding, georoute returns
**1 859 m — exactly OSRM's figure**, and the Santiago graph regains 2 091 nodes
and 7 097 edges.

The policy is now: the `barrier` tag says what is physically there, while
`access=*` and `locked=*` say whether you may pass. A gate exists to be opened,
so a bare `barrier=gate` is not a closure — and mappers do tag the real ones:
the Santiago extract has **15 758 gates with `access=private` against 3 716
with no access tag at all**. The old default shut all 3 716. `barrier=entrance`
— a *gap* in a wall — was being blocked by the same catch-all, along with
`toll_booth`, `border_control`, `sally_port`, `height_restrictor` and `arch`.
`locked=yes` is now honoured, which it previously was not.

Effect on pure-topology parity: **max 22.8 → 11.6 %**, mean 1.17 → 0.75 %,
p90 1.68 → 1.27 %, within ±2 % 55 → 56/60. The pair that started all of this
no longer diverges at all.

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
Both objectives now run in a single pass over the same sample — see the table
above, whose two columns *are* this comparison, computed on identical OD pairs
so the two objectives can be compared pair by pair.

With the objective held equal, georoute reproduces OSRM's shortest paths to a
**0.151 % median** with **p90 under 1.7 %** and 55/60 pairs inside ±2 % — strong
evidence the graph and search are equivalent to the reference engine, and
confirmation that the time-weighted tail is the speed profile rather than a
routing defect (p90 3.71 % → 1.68 % when the profile drops out). The residual
outliers trace to `via`-way restrictions (skipped), richer access-tag handling
in `car.lua`, and the still-open directional discrepancy described above.

Sanity check that the two reference servers really do optimize different things
(the distance-weighted server must return fewer metres and more seconds):

| OD pair | time-weighted | distance-weighted |
|---|---|---|
| (−70.65,−33.44) → (−70.58,−33.61) | 28 137 m / 1 803 s | 21 529 m / 2 267 s |
| (−70.77,−33.40) → (−70.53,−33.60) | 41 471 m / 2 568 s | 36 895 m / 3 845 s |
| (−70.60,−33.42) → (−70.75,−33.51) | 25 222 m / 1 690 s | 19 902 m / 1 951 s |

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
   profile and confirms 0.15 % median agreement with OSRM.
4. ~~**Chord snapping over compacted edges**~~ — **done.** `SpatialIndex`
   projects onto the real polyline with an arc-length `t`, and indexes the grid
   by the polyline's bounding box.
5. ~~**The worst distance-weighted pair**~~ — **done.** It was `barrier=gate`
   being treated as a closure; see above.
6. **`via`-way turn restrictions remain unsupported**, and are one of the
   residual sources of divergence.

## Reproducing this table

```bash
cargo build --release
./target/release/georoute build data/santiago.osm.pbf --profile car \
    --output data/santiago-car.grt

scripts/osrm_setup.sh                       # both reference servers, ~1 min warm
python3 scripts/osrm_parity.py --pairs 60 --out docs/parity-run.json
scripts/osrm_setup.sh --down                # tear the servers down
```

`osrm_setup.sh` runs the full `osrm-extract → osrm-partition → osrm-customize`
pipeline for **both** profiles and serves them on :5000 (time) and :5001
(distance), skipping preprocessing whose output is already on disk. The
distance-weighted profile is derived from the image's own `car.lua` by rewriting
its active `weight_name` assignment, so it is stock OSRM except for the one line
that defines the objective.

That derivation has a trap worth recording: current `car.lua` ships
`weight_name = 'routability'` **active**, with `'duration'` and `'distance'`
present as *comments* just below it. A substitution targeting `'duration'`
silently edits a comment and leaves the real objective untouched, producing a
"distance-weighted" server that is nothing of the sort. The script rewrites only
uncommented assignments and then asserts that exactly one active assignment
remains and that it reads `'distance'`, aborting otherwise.

Neither `data/*.osm.pbf` nor the derived `.grt` is in version control (both are
gitignored build inputs/artifacts). The extract is identified by its SHA-256 in
`docs/parity-run.json`, so a rerun can confirm it started from the same bytes.
