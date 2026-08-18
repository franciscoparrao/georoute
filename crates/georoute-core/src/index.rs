//! Spatial index over road segments for fast, accurate **edge snapping**.
//!
//! Routing engines snap a query coordinate to the nearest point on a road, not
//! to the nearest graph *vertex* — on a long edge those differ by tens of
//! meters and change the resulting route. This module builds a uniform grid
//! over the graph's undirected road segments and answers "nearest segment +
//! projection" in roughly O(1), replacing the O(n) brute-force vertex scan.

use std::collections::HashMap;

use crate::geo::haversine;
use crate::graph::Graph;

/// An undirected road segment joining two graph nodes, with the directed edge
/// ids (and times) available in each direction. `u < v` by construction.
///
/// Length is tracked per direction rather than once for the segment: two
/// parallel OSM ways sharing both endpoint nodes (a service road next to a
/// main road, a one-way couplet, ...) can legitimately have different
/// lengths for `fwd` and `rev`, and each must be paired with the edge it
/// actually came from.
#[derive(Debug, Clone)]
pub struct RoadSegment {
    pub u: u32,
    pub v: u32,
    pub cu: [f64; 2],
    pub cv: [f64; 2],
    /// Directed edge id `u → v`, if that direction is traversable. When more
    /// than one edge exists in this direction (parallel ways sharing both
    /// endpoints), the fastest one wins.
    pub fwd: Option<u32>,
    /// Directed edge id `v → u`, if that direction is traversable. See `fwd`.
    pub rev: Option<u32>,
    pub fwd_time: f32,
    pub rev_time: f32,
    /// Length in meters of the edge backing `fwd`.
    pub fwd_len_m: f32,
    /// Length in meters of the edge backing `rev`.
    pub rev_len_m: f32,
}

/// Result of snapping a query point onto the network.
#[derive(Debug, Clone, Copy)]
pub struct Snap {
    /// Index of the matched [`RoadSegment`].
    pub seg: usize,
    /// Projected point `[lon, lat]` on the segment.
    pub point: [f64; 2],
    /// Distance from the query to the segment in meters.
    pub dist_m: f64,
    /// Position of the projection along the segment as a fraction of its
    /// **arc length** from `u` to `v`, in `[0, 1]`.
    ///
    /// Arc length, not chord: callers multiply this by the edge's real length
    /// (`t * len_m`) to get a partial-edge cost, which is only meaningful if
    /// `t` advances with distance travelled along the road rather than with
    /// distance along the straight line between the endpoints. On a
    /// degree-2-compacted edge — a curve flattened into one graph edge with its
    /// shape kept as interior geometry — those two differ substantially.
    pub t: f64,
}

/// Uniform-grid spatial index over road segments.
///
/// Segment geometry is stored in CSR layout (`geom_pool` + `geom_offsets`)
/// rather than as a `Vec` per segment: a metro-scale network has hundreds of
/// thousands of segments, most with a handful of shape points, and one
/// allocation each would dominate both build time and footprint.
pub struct SpatialIndex {
    segs: Vec<RoadSegment>,
    /// Full polyline of every segment, oriented `u → v`, endpoints included.
    geom_pool: Vec<[f64; 2]>,
    /// Offsets into `geom_pool`, length `segs.len() + 1`.
    geom_offsets: Vec<u32>,
    /// Per-segment `[min_lon, min_lat, max_lon, max_lat]` of the **polyline**,
    /// used to reject candidates before walking their shape points.
    bbox: Vec<[f64; 4]>,
    grid: HashMap<(i32, i32), Vec<u32>>,
    cell: f64,
    min_lon: f64,
    min_lat: f64,
}

impl SpatialIndex {
    /// Build the index from a graph. O(E) over directed edges.
    pub fn build(g: &Graph) -> SpatialIndex {
        // Coalesce directed edges into undirected segments.
        let mut by_key: HashMap<(u32, u32), usize> = HashMap::new();
        let mut segs: Vec<RoadSegment> = Vec::new();
        for node in 0..g.num_nodes() as u32 {
            for e in g.out_edges(node) {
                let tgt = g.edge_target(e);
                let (u, v) = if node < tgt { (node, tgt) } else { (tgt, node) };
                let idx = *by_key.entry((u, v)).or_insert_with(|| {
                    segs.push(RoadSegment {
                        u,
                        v,
                        cu: g.coord(u),
                        cv: g.coord(v),
                        fwd: None,
                        rev: None,
                        fwd_time: 0.0,
                        rev_time: 0.0,
                        fwd_len_m: 0.0,
                        rev_len_m: 0.0,
                    });
                    segs.len() - 1
                });
                let seg = &mut segs[idx];
                let t = g.edge_time(e);
                // Two OSM ways can share both endpoint nodes (a parallel
                // service road, a one-way couplet): keep the faster edge for
                // this direction instead of whichever was processed last, and
                // always pair its time with its own length.
                if node == u {
                    if seg.fwd.is_none() || t < seg.fwd_time {
                        seg.fwd = Some(e as u32);
                        seg.fwd_time = t;
                        seg.fwd_len_m = g.edge_length(e);
                    }
                } else if seg.rev.is_none() || t < seg.rev_time {
                    seg.rev = Some(e as u32);
                    seg.rev_time = t;
                    seg.rev_len_m = g.edge_length(e);
                }
            }
        }

        // Materialize each segment's polyline, oriented u → v.
        //
        // `Graph::edge_interior` is stored in *travel* direction, so the `fwd`
        // edge (u → v) can be copied as-is while a segment that only has `rev`
        // (v → u) must be reversed. When both exist they are usually the same
        // road; where they are two parallel ways sharing endpoints, `fwd`'s
        // shape is used, matching how `fwd_time`/`fwd_len_m` already win.
        let mut geom_pool: Vec<[f64; 2]> = Vec::new();
        let mut geom_offsets: Vec<u32> = Vec::with_capacity(segs.len() + 1);
        let mut bbox: Vec<[f64; 4]> = Vec::with_capacity(segs.len());
        for s in &segs {
            geom_offsets.push(geom_pool.len() as u32);
            geom_pool.push(s.cu);
            match (s.fwd, s.rev) {
                (Some(e), _) => geom_pool.extend_from_slice(g.edge_interior(e as usize)),
                (None, Some(e)) => {
                    geom_pool.extend(g.edge_interior(e as usize).iter().rev().copied())
                }
                (None, None) => {}
            }
            geom_pool.push(s.cv);

            let poly = &geom_pool[geom_offsets[geom_offsets.len() - 1] as usize..];
            let mut bb = [
                f64::INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::NEG_INFINITY,
            ];
            for p in poly {
                bb[0] = bb[0].min(p[0]);
                bb[1] = bb[1].min(p[1]);
                bb[2] = bb[2].max(p[0]);
                bb[3] = bb[3].max(p[1]);
            }
            bbox.push(bb);
        }
        geom_offsets.push(geom_pool.len() as u32);

        // Grid geometry: aim for a handful of segments per cell.
        let (mut min_lon, mut min_lat) = (f64::INFINITY, f64::INFINITY);
        let (mut max_lon, mut max_lat) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for c in &g.coords {
            min_lon = min_lon.min(c[0]);
            min_lat = min_lat.min(c[1]);
            max_lon = max_lon.max(c[0]);
            max_lat = max_lat.max(c[1]);
        }
        // Interior shape points can bulge outside the box spanned by the
        // endpoints, so they have to widen the index extent too — otherwise a
        // query near the outside of a curve lands in a cell the grid never
        // allocated and its own road is missed.
        for p in &geom_pool {
            min_lon = min_lon.min(p[0]);
            min_lat = min_lat.min(p[1]);
            max_lon = max_lon.max(p[0]);
            max_lat = max_lat.max(p[1]);
        }
        let span = (max_lon - min_lon).max(max_lat - min_lat).max(1e-6);
        let cells_per_axis = ((segs.len() as f64 / 4.0).sqrt()).clamp(1.0, 2000.0);
        let cell = span / cells_per_axis;

        let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        let cell_of = |lon: f64, lat: f64| {
            (
                ((lon - min_lon) / cell).floor() as i32,
                ((lat - min_lat) / cell).floor() as i32,
            )
        };
        // Insert each segment into every cell its **polyline** bounding box
        // touches. Using the chord's box instead would leave a curve's outer
        // cells unindexed: a point beside the bulge would not see the road it
        // is standing on, and would snap to whatever unrelated segment happens
        // to share its cell.
        for (i, bb) in bbox.iter().enumerate() {
            let (gx0, gy0) = cell_of(bb[0], bb[1]);
            let (gx1, gy1) = cell_of(bb[2], bb[3]);
            for gx in gx0..=gx1 {
                for gy in gy0..=gy1 {
                    grid.entry((gx, gy)).or_default().push(i as u32);
                }
            }
        }

        SpatialIndex {
            segs,
            geom_pool,
            geom_offsets,
            bbox,
            grid,
            cell,
            min_lon,
            min_lat,
        }
    }

    /// Full polyline of segment `i`, oriented `u → v`, endpoints included.
    pub fn geometry(&self, i: usize) -> &[[f64; 2]] {
        &self.geom_pool[self.geom_offsets[i] as usize..self.geom_offsets[i + 1] as usize]
    }

    /// Number of road segments indexed.
    pub fn len(&self) -> usize {
        self.segs.len()
    }

    pub fn is_empty(&self) -> bool {
        self.segs.is_empty()
    }

    /// Borrow a segment by index.
    pub fn segment(&self, i: usize) -> &RoadSegment {
        &self.segs[i]
    }

    /// Snap `point` to the nearest road segment. Expanding-ring search over the
    /// grid; returns `None` only if the index is empty or the point is absurdly
    /// far from any road.
    pub fn snap(&self, point: [f64; 2]) -> Option<Snap> {
        if self.segs.is_empty() {
            return None;
        }
        let gx = ((point[0] - self.min_lon) / self.cell).floor() as i32;
        let gy = ((point[1] - self.min_lat) / self.cell).floor() as i32;

        // Conservative meters-per-degree at this latitude: the grid is square
        // in degrees, but a degree of longitude narrows in meters as |lat|
        // grows (a degree of latitude does not), so using the latitude scale
        // here could stop the search early at high latitudes. Using the
        // smaller east-west scale keeps the bound below always safe.
        let m_per_deg = (111_320.0 * point[1].to_radians().cos().abs()).max(1.0);

        let mut best: Option<Snap> = None;
        for r in 0..2000i32 {
            // A point can sit at the very edge of its own cell, so anything
            // outside the rings scanned so far is at least `(r-1) * cell`
            // degrees away. Stop once that lower bound (in meters) can no
            // longer beat the best match found so far.
            if let Some(b) = &best {
                let min_possible_m = f64::from((r - 1).max(0)) * self.cell * m_per_deg;
                if min_possible_m > b.dist_m {
                    break;
                }
            }
            self.scan_ring(point, gx, gy, r, &mut best);
        }
        best
    }

    /// Test every segment in the ring of cells at Chebyshev distance `r`.
    fn scan_ring(&self, point: [f64; 2], gx: i32, gy: i32, r: i32, best: &mut Option<Snap>) {
        // Metres per degree, for the cheap bounding-box rejection below.
        let lat_m = 111_320.0;
        let lon_m = (111_320.0 * point[1].to_radians().cos().abs()).max(1.0);

        let mut consider = |cx: i32, cy: i32| {
            if let Some(ids) = self.grid.get(&(cx, cy)) {
                for &id in ids {
                    // Walking a polyline costs far more than the old single
                    // chord projection, and a cell holds many segments that
                    // cannot possibly win. Reject on the bounding box first:
                    // the true distance is never below the distance to the box.
                    if let Some(b) = best {
                        let bb = &self.bbox[id as usize];
                        let dx = (bb[0] - point[0]).max(point[0] - bb[2]).max(0.0) * lon_m;
                        let dy = (bb[1] - point[1]).max(point[1] - bb[3]).max(0.0) * lat_m;
                        if dx.hypot(dy) > b.dist_m {
                            continue;
                        }
                    }
                    if let Some(snap) = self.project_polyline(point, id as usize)
                        && best.is_none_or(|b| snap.dist_m < b.dist_m)
                    {
                        *best = Some(snap);
                    }
                }
            }
        };
        if r == 0 {
            consider(gx, gy);
            return;
        }
        for dx in -r..=r {
            consider(gx + dx, gy - r);
            consider(gx + dx, gy + r);
        }
        for dy in (-r + 1)..r {
            consider(gx - r, gy + dy);
            consider(gx + r, gy + dy);
        }
    }
}

impl SpatialIndex {
    /// Project `point` onto segment `id`'s full polyline: nearest point over
    /// every shape sub-segment, with `t` as the fraction of accumulated arc
    /// length rather than of the endpoint-to-endpoint chord.
    fn project_polyline(&self, point: [f64; 2], id: usize) -> Option<Snap> {
        let poly = self.geometry(id);
        if poly.len() < 2 {
            return None;
        }

        // First pass: locate the winning sub-segment and its projection.
        let (mut best_d, mut best_i, mut best_t, mut best_p) =
            (f64::INFINITY, 0usize, 0.0, poly[0]);
        for (i, w) in poly.windows(2).enumerate() {
            let (t, proj) = project(point, w[0], w[1]);
            let d = haversine(point, proj);
            if d < best_d {
                best_d = d;
                best_i = i;
                best_t = t;
                best_p = proj;
            }
        }

        // Second pass: arc length up to that projection, over the total. Both
        // are measured with the same haversine walk, so the ratio is unbiased
        // even where it disagrees slightly with the graph's stored length.
        let (mut before, mut total) = (0.0, 0.0);
        for (i, w) in poly.windows(2).enumerate() {
            let seg_len = haversine(w[0], w[1]);
            if i < best_i {
                before += seg_len;
            } else if i == best_i {
                before += seg_len * best_t;
            }
            total += seg_len;
        }
        let t = if total > 0.0 {
            (before / total).clamp(0.0, 1.0)
        } else {
            0.0
        };

        Some(Snap {
            seg: id,
            point: best_p,
            dist_m: best_d,
            t,
        })
    }
}

/// Project `p` onto segment `a→b`, returning the clamped fraction `t ∈ [0,1]`
/// and the projected point.
///
/// Done in a local equirectangular frame — longitude scaled by `cos(lat)` —
/// rather than in raw degrees. A degree of longitude is shorter than a degree
/// of latitude everywhere but the equator (by 17 % at Santiago's latitude), so
/// projecting on raw degrees stretches the east–west axis and slides the
/// nearest point along the road. The caller still measures the distance to the
/// result with haversine.
fn project(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, [f64; 2]) {
    let k = p[1].to_radians().cos().abs().max(1e-6);
    let abx = (b[0] - a[0]) * k;
    let aby = b[1] - a[1];
    let denom = abx * abx + aby * aby;
    if denom <= f64::EPSILON {
        return (0.0, a);
    }
    let t = ((((p[0] - a[0]) * k) * abx + (p[1] - a[1]) * aby) / denom).clamp(0.0, 1.0);
    (t, [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    #[test]
    fn snaps_to_nearest_segment_midpoint() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        // square_graph nodes: 0=[0,1] 1=[1,1] 2=[1,0] 3=[0,0]. Segment 0-1 runs
        // along y=1. A point just below its midpoint should snap there.
        let snap = idx.snap([0.5, 0.97]).unwrap();
        let s = idx.segment(snap.seg);
        let pair = (s.u.min(s.v), s.u.max(s.v));
        assert_eq!(pair, (0, 1));
        assert!((snap.t - 0.5).abs() < 0.05, "t={}", snap.t);
        assert!(snap.point[1] > 0.99); // projected onto y=1
    }

    #[test]
    fn segments_record_both_directions() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        // The square is a bidirectional ring, so every segment has fwd and rev.
        for i in 0..idx.len() {
            let s = idx.segment(i);
            assert!(s.fwd.is_some() && s.rev.is_some());
        }
    }

    /// A single edge whose shape is a deep V: endpoints at the top, the road
    /// dipping far below the straight line between them. Built with real
    /// interior geometry, as `osm::graph_from_pbf` produces after degree-2
    /// compaction.
    fn vee_graph() -> Graph {
        use crate::graph::{Graph, RawEdge};
        // u = [0, 0], v = [0.02, 0], with the road dipping to lat -0.01.
        let coords = vec![[0.0, 0.0], [0.02, 0.0]];
        let osm_ids = vec![10, 11];
        let interior = vec![[0.005, -0.01], [0.01, -0.01], [0.015, -0.01]];
        let mut fwd = RawEdge::new(0, 1, 100.0, 4000.0, 0);
        fwd.geom = interior.clone();
        let mut rev = RawEdge::new(1, 0, 100.0, 4000.0, 0);
        rev.geom = interior.into_iter().rev().collect();
        Graph::from_edges(coords, osm_ids, vec![fwd, rev], "t".into())
    }

    /// Regression: snapping projected onto the straight chord between the two
    /// endpoints, ignoring the compacted interior geometry. A point sitting
    /// right on the road then reported a distance to the *chord* — off by the
    /// full depth of the curve — and picked a road that was genuinely farther.
    #[test]
    fn snap_measures_to_the_road_not_to_its_chord() {
        let idx = SpatialIndex::build(&vee_graph());
        // Directly on the bottom of the V: distance to the road is ~0, while
        // the chord (along lat 0) is over a kilometre away.
        let snap = idx.snap([0.01, -0.01]).unwrap();
        assert!(
            snap.dist_m < 1.0,
            "point lies on the road, got dist_m = {}",
            snap.dist_m
        );
    }

    /// Regression: `t` is multiplied by the edge's real length to price a
    /// partial traversal, so it has to advance with arc length. Measured on the
    /// chord it advanced with the straight-line projection instead, mispricing
    /// entry onto any curved edge.
    #[test]
    fn snap_t_is_a_fraction_of_arc_length() {
        let idx = SpatialIndex::build(&vee_graph());
        // The bottom-left corner of the V. Along the road it sits after the
        // first descent — well past the ~12 % of arc length the chord
        // projection would report from its longitude alone.
        let snap = idx.snap([0.005, -0.01]).unwrap();
        let poly = idx.geometry(snap.seg);
        // Recompute the expected fraction independently from the polyline.
        let total: f64 = poly.windows(2).map(|w| haversine(w[0], w[1])).sum();
        let before = haversine(poly[0], poly[1]);
        let expected = before / total;
        assert!(
            (snap.t - expected).abs() < 0.01,
            "t = {} but arc-length fraction is {expected}",
            snap.t
        );
        // And the chord answer it must no longer give.
        assert!(
            (snap.t - 0.25).abs() > 0.05,
            "t = {} looks chord-based",
            snap.t
        );
    }

    /// Regression: the grid indexed each segment by its *chord*'s bounding box,
    /// so the cells beside a curve's bulge held no reference to the road
    /// bulging into them. A query there could not see the road it stood on.
    #[test]
    fn grid_indexes_the_curve_not_just_its_endpoints() {
        let idx = SpatialIndex::build(&vee_graph());
        // Below the chord, beside the bottom of the V — outside the box the
        // two endpoints span (both at lat 0).
        let snap = idx.snap([0.01, -0.0102]).unwrap();
        assert!(
            snap.dist_m < 50.0,
            "road bulges into this cell but was not found; dist_m = {}",
            snap.dist_m
        );
    }

    /// The projection frame must account for longitude compressing away from
    /// the equator, or the nearest point slides along the road.
    ///
    /// Only a *diagonal* segment shows this: on an axis-aligned one, scaling
    /// the east–west axis cancels out of the projection entirely.
    #[test]
    fn projection_accounts_for_longitude_scaling() {
        // At 60°N a degree of longitude is half a degree of latitude, so this
        // segment is far steeper in metres than its 45° look in degrees.
        let (a, b, p) = ([0.0, 60.0], [1.0, 61.0], [1.0, 60.0]);
        let (t, proj) = project(p, a, b);

        // In raw degrees the projection lands at t = 0.5; in metres the true
        // nearest point is near t = 0.2.
        assert!(
            t < 0.3,
            "t = {t} looks like an unscaled degree-space projection"
        );

        // The property that actually matters: the returned point is nearer in
        // real distance than the one raw degrees would have produced.
        let unscaled = [a[0] + 0.5 * (b[0] - a[0]), a[1] + 0.5 * (b[1] - a[1])];
        assert!(
            haversine(p, proj) < haversine(p, unscaled),
            "scaled projection {proj:?} is not nearer than degree-space {unscaled:?}"
        );

        // Past the end: still clamped.
        let (t, _) = project([3.0, 59.0], a, b);
        assert_eq!(t, 0.0);
    }

    #[test]
    fn parallel_directed_edges_keep_the_faster_one_with_its_own_length() {
        use crate::graph::{Graph, RawEdge};
        // Two OSM ways between the same node pair (e.g. a service road
        // paralleling a main road): a slow/long edge processed first, then a
        // fast/short one. The index must not silently pick the slow one just
        // because it was inserted first, nor pair its time with the other
        // edge's length.
        let coords = vec![[0.0, 0.0], [1.0, 0.0]];
        let osm_ids = vec![0, 1];
        let edges = vec![
            RawEdge::new(0, 1, 50.0, 500.0, 0),
            RawEdge::new(0, 1, 5.0, 50.0, 1),
        ];
        let g = Graph::from_edges(coords, osm_ids, edges, "t".into());
        let idx = SpatialIndex::build(&g);
        assert_eq!(idx.len(), 1);
        let seg = idx.segment(0);
        assert_eq!((seg.u, seg.v), (0, 1));
        assert_eq!(seg.fwd_time, 5.0);
        assert_eq!(seg.fwd_len_m, 50.0);
    }
}
