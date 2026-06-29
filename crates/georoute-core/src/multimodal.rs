//! Door-to-door multimodal routing: walk on the street network → ride transit
//! (RAPTOR) → walk on the street network, in one combined reachability pass.
//!
//! The trick is to express the whole journey as a single final walk over the
//! foot graph seeded from two kinds of sources: the **origin** (covering the
//! walk-only option) and every **alighting stop** at the elapsed time RAPTOR
//! found it. A multi-source Dijkstra from those seeds then yields, for every
//! street node, the earliest door-to-door arrival — automatically taking the
//! best of walking the whole way or walking-to-transit-and-walking-out.
//!
//! Requires a **foot-profile** graph (walking is symmetric, so egress reuses
//! the same one-to-all). Access/egress and transit share one time origin.

use crate::algo::{one_to_all, one_to_all_multi};
use crate::graph::Graph;
use crate::index::SpatialIndex;
use crate::transit::{INF, Timetable};
use crate::{endpoint_node, geo::convex_hull};

/// A foot graph, its spatial index, and a transit timetable, with each stop
/// pre-snapped onto the graph.
pub struct Multimodal<'a> {
    g: &'a Graph,
    idx: &'a SpatialIndex,
    tt: &'a Timetable,
    /// Foot-graph node nearest to each transit stop (`u32::MAX` if unsnappable).
    stop_node: Vec<u32>,
}

impl<'a> Multimodal<'a> {
    /// Snap every transit stop onto the foot graph. Do this once, then reuse.
    pub fn new(g: &'a Graph, idx: &'a SpatialIndex, tt: &'a Timetable) -> Multimodal<'a> {
        let stop_node = tt
            .stops
            .iter()
            .map(|s| idx.snap([s.lon, s.lat]).map(|sn| endpoint_node(idx, &sn)).unwrap_or(u32::MAX))
            .collect();
        Multimodal { g, idx, tt, stop_node }
    }

    /// Door-to-door reachability from `origin` leaving at `departure_s` (seconds
    /// since midnight). Returns, for every foot-graph node, the **elapsed**
    /// travel time in seconds (walk + transit + walk), or `f64::INFINITY` if not
    /// reachable within `max_s`. `max_rounds` caps transit legs.
    pub fn reachability(
        &self,
        origin: [f64; 2],
        departure_s: f64,
        max_s: f64,
        max_rounds: usize,
    ) -> Vec<f64> {
        let n = self.g.num_nodes();
        let Some(snap) = self.idx.snap(origin) else {
            return vec![f64::INFINITY; n];
        };
        let onode = endpoint_node(self.idx, &snap);

        // 1. Access: walk from the origin to reachable stops.
        let access = one_to_all(self.g, onode, Some(max_s));
        let dep = departure_s as i32;
        let budget_clock = dep + max_s as i32;
        let mut sources = Vec::new();
        for (i, &sn) in self.stop_node.iter().enumerate() {
            if sn == u32::MAX {
                continue;
            }
            let w = access[sn as usize];
            if w.is_finite() {
                sources.push((i as u32, dep + w as i32));
            }
        }

        // 2. Transit: RAPTOR earliest arrival at every stop.
        let arr = self.tt.raptor(&sources, max_rounds, budget_clock);

        // 3. Egress: one multi-source walk seeded at the origin (walk-only) and
        //    each alighting stop at its elapsed time.
        let mut seeds = vec![(onode, 0.0)];
        for (i, &sn) in self.stop_node.iter().enumerate() {
            if sn == u32::MAX || arr[i] == INF {
                continue;
            }
            let elapsed = (arr[i] - dep) as f64;
            if elapsed <= max_s {
                seeds.push((sn, elapsed));
            }
        }
        one_to_all_multi(self.g, &seeds, Some(max_s))
    }

    /// Door-to-door travel time in seconds from `origin` to `dest`, or `None`.
    pub fn travel_time(
        &self,
        origin: [f64; 2],
        dest: [f64; 2],
        departure_s: f64,
        max_s: f64,
        max_rounds: usize,
    ) -> Option<f64> {
        let elapsed = self.reachability(origin, departure_s, max_s, max_rounds);
        let snap = self.idx.snap(dest)?;
        let dnode = endpoint_node(self.idx, &snap);
        let t = elapsed[dnode as usize];
        t.is_finite().then_some(t)
    }

    /// Convex-hull polygon ring of all nodes reachable within `max_s`, as
    /// `[lon, lat]` vertices — a door-to-door isochrone.
    pub fn isochrone_ring(
        &self,
        origin: [f64; 2],
        departure_s: f64,
        max_s: f64,
        max_rounds: usize,
    ) -> Vec<[f64; 2]> {
        let elapsed = self.reachability(origin, departure_s, max_s, max_rounds);
        let pts: Vec<[f64; 2]> = (0..self.g.num_nodes())
            .filter(|&i| elapsed[i] <= max_s)
            .map(|i| self.g.coord(i as u32))
            .collect();
        convex_hull(&pts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Graph, RawEdge};
    use crate::transit::Stop;

    /// Walk graph (5 km/h ⇒ ~7.2 s for a 10 m edge) over five colinear nodes:
    /// O(0) — A(1) — B(2) — C(3) — D(4). Walking A→C directly is slow; a transit
    /// route A→B→C is fast, so the door-to-door O→D should ride transit.
    fn scene() -> (Graph, Timetable) {
        // Coordinates ~ along the equator; spacing chosen so walking A..C is long.
        let mk = |x: f64| [x, 0.0];
        let coords = vec![mk(0.0), mk(0.001), mk(0.010), mk(0.019), mk(0.020)];
        let osm = vec![0, 1, 2, 3, 4];
        // Foot edges (bidirectional) with realistic walk times/lengths.
        let walk = |a: u32, b: u32, len: f32| {
            let t = len / (5000.0 / 3600.0); // seconds at 5 km/h
            [
                RawEdge { from: a, to: b, time_s: t, length_m: len, way: 0 },
                RawEdge { from: b, to: a, time_s: t, length_m: len, way: 0 },
            ]
        };
        let mut edges = Vec::new();
        edges.extend(walk(0, 1, 111.0)); // O–A ~111 m
        edges.extend(walk(1, 2, 1000.0)); // A–B ~1 km (slow on foot)
        edges.extend(walk(2, 3, 1000.0)); // B–C ~1 km
        edges.extend(walk(3, 4, 111.0)); // C–D ~111 m
        let g = Graph::from_edges(coords, osm, edges, "foot".into());

        // Stops A,B,C at the graph node coordinates so they snap exactly.
        let stops = vec![
            Stop { id: "A".into(), name: "A".into(), lon: 0.001, lat: 0.0 },
            Stop { id: "B".into(), name: "B".into(), lon: 0.010, lat: 0.0 },
            Stop { id: "C".into(), name: "C".into(), lon: 0.019, lat: 0.0 },
        ];
        // One trip A(08:00)→B(08:01)→C(08:02): ~120 s to cross what walking
        // takes ~1440 s.
        let routes = vec![(vec![0, 1, 2], vec![vec![(28800, 28800), (28860, 28860), (28920, 28920)]])];
        let tt = Timetable::from_raw(stops, routes, 50.0);
        (g, tt)
    }

    #[test]
    fn door_to_door_prefers_transit_over_long_walk() {
        let (g, tt) = scene();
        let idx = SpatialIndex::build(&g);
        let mm = Multimodal::new(&g, &idx, &tt);

        // Depart 07:58 from the origin O; destination D is past stop C.
        let dep = 28680.0; // 07:58:00
        let t = mm.travel_time([0.0, 0.0], [0.020, 0.0], dep, 3600.0, 3).unwrap();
        // Walk O→A (~80 s, arrive 07:59:20) + wait to 08:00 + ride to C (08:02) +
        // walk C→D (~80 s) ⇒ elapsed ≈ 08:02:80 − 07:58 ≈ 320 s.
        assert!(t < 400.0, "expected transit-based ~320 s, got {t}");

        // Pure walking O→D would be ~80 + 720 + 720 + 80 ≈ 1600 s; confirm the
        // multimodal answer beats that comfortably.
        assert!(t < 1000.0);
    }

    #[test]
    fn reachability_covers_origin_by_foot() {
        let (g, tt) = scene();
        let idx = SpatialIndex::build(&g);
        let mm = Multimodal::new(&g, &idx, &tt);
        let elapsed = mm.reachability([0.0, 0.0], 28740.0, 600.0, 3);
        assert_eq!(elapsed[0], 0.0); // origin node at time 0
        assert!(elapsed[1].is_finite()); // stop A reachable on foot
    }
}
