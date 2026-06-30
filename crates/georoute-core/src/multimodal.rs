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

use rayon::prelude::*;

use crate::algo::{one_to_all, one_to_all_multi};
use crate::graph::Graph;
use crate::index::SpatialIndex;
use crate::transit::{INF, StopLeg, Timetable};
use crate::{endpoint_node, geo::convex_hull};

/// One leg of a door-to-door multimodal itinerary.
#[derive(Debug, Clone)]
pub enum Leg {
    /// Walking between two `[lon, lat]` points.
    Walk { from: [f64; 2], to: [f64; 2], seconds: f64 },
    /// Riding transit from `from_stop` to `to_stop` (stop indices).
    Ride { from_stop: u32, to_stop: u32, depart_s: i32, arrive_s: i32 },
}

/// A full door-to-door itinerary with absolute departure/arrival seconds.
#[derive(Debug, Clone)]
pub struct Itinerary {
    pub legs: Vec<Leg>,
    pub depart_s: f64,
    pub arrive_s: f64,
}

impl Itinerary {
    pub fn total_s(&self) -> f64 {
        self.arrive_s - self.depart_s
    }
}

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

    /// Full leg-by-leg door-to-door itinerary from `origin` to `dest`, or
    /// `None` if unreachable. Chooses the faster of walking the whole way or a
    /// walk → transit → walk journey, and reconstructs every leg.
    pub fn itinerary(
        &self,
        origin: [f64; 2],
        dest: [f64; 2],
        departure_s: f64,
        max_s: f64,
        max_rounds: usize,
    ) -> Option<Itinerary> {
        let onode = endpoint_node(self.idx, &self.idx.snap(origin)?);
        let dnode = endpoint_node(self.idx, &self.idx.snap(dest)?);
        let dep = departure_s as i32;

        // Access walk, transit, and egress walk fields.
        let access = one_to_all(self.g, onode, Some(max_s));
        let mut sources = Vec::new();
        for (i, &sn) in self.stop_node.iter().enumerate() {
            if sn != u32::MAX && access[sn as usize].is_finite() {
                sources.push((i as u32, dep + access[sn as usize] as i32));
            }
        }
        let (arr, journey) = self.tt.raptor_journey(&sources, max_rounds, dep + max_s as i32);
        let egress = one_to_all(self.g, dnode, Some(max_s)); // foot is symmetric

        // Best transit egress stop (minimizing absolute arrival at dest).
        let mut best_arrive = f64::INFINITY;
        let mut best_e: Option<u32> = None;
        for (i, &sn) in self.stop_node.iter().enumerate() {
            if sn == u32::MAX || arr[i] == INF || !egress[sn as usize].is_finite() {
                continue;
            }
            let total = arr[i] as f64 + egress[sn as usize];
            if total < best_arrive {
                best_arrive = total;
                best_e = Some(i as u32);
            }
        }

        // Walk-only option.
        let direct = egress[onode as usize];
        let direct_arrive = departure_s + direct;
        let walk_only = || Itinerary {
            legs: vec![Leg::Walk { from: origin, to: dest, seconds: direct }],
            depart_s: departure_s,
            arrive_s: direct_arrive,
        };
        if direct.is_finite() && best_e.is_none_or(|_| direct_arrive <= best_arrive) {
            return Some(walk_only());
        }

        // Transit journey: access walk → traced legs → egress walk.
        let e = best_e?;
        let (s0, stop_legs) = journey.trace(e)?;
        // A "transit" journey with no actual ride is just walking (it can edge
        // out the direct walk only by sub-second integer-truncation noise).
        if direct.is_finite() && !stop_legs.iter().any(|l| matches!(l, StopLeg::Ride { .. })) {
            return Some(walk_only());
        }
        let coord = |s: u32| [self.tt.stops[s as usize].lon, self.tt.stops[s as usize].lat];
        let mut legs = vec![Leg::Walk {
            from: origin,
            to: coord(s0),
            seconds: (arr[s0 as usize] - dep) as f64,
        }];
        for leg in stop_legs {
            match leg {
                StopLeg::Ride { board, alight, depart_s, arrive_s } => {
                    legs.push(Leg::Ride { from_stop: board, to_stop: alight, depart_s, arrive_s });
                }
                StopLeg::Transfer { from, to, walk_s } => {
                    legs.push(Leg::Walk { from: coord(from), to: coord(to), seconds: walk_s as f64 });
                }
            }
        }
        legs.push(Leg::Walk {
            from: coord(e),
            to: dest,
            seconds: egress[self.stop_node[e as usize] as usize],
        });
        Some(Itinerary { legs, depart_s: departure_s, arrive_s: best_arrive })
    }

    /// Multimodal two-step floating catchment area (2SFCA) accessibility.
    ///
    /// Like [`crate::accessibility::two_sfca`] but catchments are defined by
    /// **door-to-door public-transport** travel time (walk → transit → walk) at
    /// `departure_s`, not by car/foot distance. Returns one access score per
    /// demand point, in input order.
    ///
    /// The search runs from each supply (services are usually far fewer than
    /// demand points), so times are supply→demand; with transit this differs
    /// from demand→supply (a reverse-time RAPTOR would give the exact other
    /// direction — a follow-up).
    pub fn two_sfca(
        &self,
        demand: &[([f64; 2], f64)],
        supply: &[([f64; 2], f64)],
        departure_s: f64,
        catchment_s: f64,
        max_rounds: usize,
    ) -> Vec<f64> {
        // Snap demand points to street nodes once.
        let demand_node: Vec<u32> = demand
            .iter()
            .map(|(c, _)| self.idx.snap(*c).map(|s| endpoint_node(self.idx, &s)).unwrap_or(u32::MAX))
            .collect();

        // Step 1: per-supply ratio + its door-to-door time to each demand point.
        let per_supply: Vec<(f64, Vec<f64>)> = supply
            .par_iter()
            .map(|&(coord, capacity)| {
                let elapsed = self.reachability(coord, departure_s, catchment_s, max_rounds);
                let times: Vec<f64> = demand_node
                    .iter()
                    .map(|&dn| if dn == u32::MAX { f64::INFINITY } else { elapsed[dn as usize] })
                    .collect();
                let pop: f64 = demand
                    .iter()
                    .zip(&times)
                    .filter(|&(_, &t)| t <= catchment_s)
                    .map(|((_, p), _)| *p)
                    .sum();
                let ratio = if pop > 0.0 { capacity / pop } else { 0.0 };
                (ratio, times)
            })
            .collect();

        // Step 2: sum ratios of supplies reaching each demand point.
        (0..demand.len())
            .map(|i| {
                per_supply
                    .iter()
                    .filter(|(_, times)| times[i] <= catchment_s)
                    .map(|(r, _)| r)
                    .sum()
            })
            .collect()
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
    fn itinerary_reconstructs_walk_ride_walk() {
        let (g, tt) = scene();
        let idx = SpatialIndex::build(&g);
        let mm = Multimodal::new(&g, &idx, &tt);
        let it = mm.itinerary([0.0, 0.0], [0.020, 0.0], 28680.0, 3600.0, 3).unwrap();
        // walk O→A, ride A→C, walk C→D.
        assert_eq!(it.legs.len(), 3, "{:?}", it.legs);
        assert!(matches!(it.legs[0], Leg::Walk { .. }));
        match it.legs[1] {
            Leg::Ride { from_stop, to_stop, depart_s, arrive_s } => {
                assert_eq!(from_stop, 0); // A
                assert_eq!(to_stop, 2); // C
                assert_eq!(depart_s, 28800);
                assert_eq!(arrive_s, 28920);
            }
            _ => panic!("middle leg should be a ride: {:?}", it.legs),
        }
        assert!(matches!(it.legs[2], Leg::Walk { .. }));
    }

    #[test]
    fn itinerary_walks_when_transit_useless() {
        let (g, tt) = scene();
        let idx = SpatialIndex::build(&g);
        let mm = Multimodal::new(&g, &idx, &tt);
        // O to A is a short walk; transit offers nothing ⇒ single walk leg.
        let it = mm.itinerary([0.0, 0.0], [0.001, 0.0], 28680.0, 3600.0, 3).unwrap();
        assert_eq!(it.legs.len(), 1);
        assert!(matches!(it.legs[0], Leg::Walk { .. }));
    }

    #[test]
    fn multimodal_2sfca_distributes_capacity() {
        let (g, tt) = scene();
        let idx = SpatialIndex::build(&g);
        let mm = Multimodal::new(&g, &idx, &tt);
        // One hospital at O (capacity 100); demand near A and near C (50 each).
        // Both are reachable from O within a generous catchment (C via transit),
        // so each gets ratio 100 / (50+50) = 1.0.
        let supply = vec![([0.0, 0.0], 100.0)];
        let demand = vec![([0.001, 0.0], 50.0), ([0.019, 0.0], 50.0)];
        let scores = mm.two_sfca(&demand, &supply, 28680.0, 1200.0, 3);
        assert_eq!(scores.len(), 2);
        assert!((scores[0] - 1.0).abs() < 1e-9, "{scores:?}");
        assert!((scores[1] - 1.0).abs() < 1e-9, "{scores:?}");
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
