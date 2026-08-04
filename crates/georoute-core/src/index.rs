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
    /// Fraction of the way from `u` to `v` of the projection, in `[0, 1]`.
    pub t: f64,
}

/// Uniform-grid spatial index over road segments.
pub struct SpatialIndex {
    segs: Vec<RoadSegment>,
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

        // Grid geometry: aim for a handful of segments per cell.
        let (mut min_lon, mut min_lat) = (f64::INFINITY, f64::INFINITY);
        let (mut max_lon, mut max_lat) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
        for c in &g.coords {
            min_lon = min_lon.min(c[0]);
            min_lat = min_lat.min(c[1]);
            max_lon = max_lon.max(c[0]);
            max_lat = max_lat.max(c[1]);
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
        // Insert each segment into every cell its bounding box touches.
        for (i, s) in segs.iter().enumerate() {
            let (gx0, gy0) = cell_of(s.cu[0].min(s.cv[0]), s.cu[1].min(s.cv[1]));
            let (gx1, gy1) = cell_of(s.cu[0].max(s.cv[0]), s.cu[1].max(s.cv[1]));
            for gx in gx0..=gx1 {
                for gy in gy0..=gy1 {
                    grid.entry((gx, gy)).or_default().push(i as u32);
                }
            }
        }

        SpatialIndex {
            segs,
            grid,
            cell,
            min_lon,
            min_lat,
        }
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
        let mut consider = |cx: i32, cy: i32| {
            if let Some(ids) = self.grid.get(&(cx, cy)) {
                for &id in ids {
                    let s = &self.segs[id as usize];
                    let (t, proj) = project(point, s.cu, s.cv);
                    let d = haversine(point, proj);
                    if best.is_none_or(|b| d < b.dist_m) {
                        *best = Some(Snap {
                            seg: id as usize,
                            point: proj,
                            dist_m: d,
                            t,
                        });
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

/// Project `p` onto segment `a→b`, returning the clamped fraction `t ∈ [0,1]`
/// and the projected point. Computed in lon/lat space (fine for short
/// segments); the caller measures the actual distance with haversine.
fn project(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, [f64; 2]) {
    let abx = b[0] - a[0];
    let aby = b[1] - a[1];
    let denom = abx * abx + aby * aby;
    if denom <= f64::EPSILON {
        return (0.0, a);
    }
    let t = (((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / denom).clamp(0.0, 1.0);
    (t, [a[0] + t * abx, a[1] + t * aby])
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
