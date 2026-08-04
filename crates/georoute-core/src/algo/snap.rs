//! Routing between **snapped points** on road segments (edge snapping).
//!
//! A query rarely lands on a graph vertex. Edge snapping projects it onto the
//! nearest segment and routes from there: the origin seeds the search at the
//! segment's endpoints with the *partial* travel cost to each (multi-source),
//! and the destination is reached by arriving at either endpoint of its segment
//! plus the partial cost in to the projection (multi-target). The reported time
//! and distance therefore include the bits of road before the first and after
//! the last junction — matching how OSRM measures a trip.
//!
//! Routing can minimize travel **time** (the default) or **distance** — see
//! [`Metric`]. Reporting is decoupled from the objective: whichever metric is
//! optimized, the returned [`Path`] always carries the true total time *and*
//! length of the chosen route.
//!
//! Both a plain node-based search and a turn-aware (edge-based) search are
//! provided. The turn-aware variant honors restrictions at interior junctions;
//! the single turn at the origin/destination segment is left unconstrained (a
//! negligible, documented approximation).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use super::dijkstra::Path;
use crate::geo::haversine;
use crate::graph::Graph;
use crate::index::{Snap, SpatialIndex};

/// Quantity to minimize when routing.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Metric {
    /// Fastest route (minimize travel time).
    #[default]
    Time,
    /// Shortest route (minimize distance).
    Distance,
}

impl Metric {
    /// Edge weight under this metric.
    #[inline]
    pub(crate) fn weight(self, time_s: f32, len_m: f32) -> f64 {
        match self {
            Metric::Time => time_s as f64,
            Metric::Distance => len_m as f64,
        }
    }
}

/// `(node, partial_time_s, partial_len_m)` — a snap endpoint with the partial
/// cost in both metrics, so the search picks one and reporting keeps both.
pub type Endpoint = (u32, f64, f64);

/// Route between two snapped points, minimizing `metric`.
///
/// `use_heuristic` selects A* over Dijkstra; `use_turns` selects the turn-aware
/// edge-based search. Returns `None` if no route connects the points.
pub fn route_snapped(
    g: &Graph,
    idx: &SpatialIndex,
    origin: &Snap,
    dest: &Snap,
    use_heuristic: bool,
    use_turns: bool,
    metric: Metric,
) -> Option<Path> {
    if let Some(p) = same_segment(idx, origin, dest) {
        return Some(p);
    }
    let seeds = seeds_for(idx, origin);
    let targets = targets_for(idx, dest);
    if seeds.is_empty() || targets.is_empty() {
        return None;
    }

    let out = if use_turns {
        turn_search(g, &seeds, &targets, dest.point, use_heuristic, metric)
    } else {
        node_search(g, &seeds, &targets, dest.point, use_heuristic, metric)
    }?;

    Some(finish(g, origin, dest, &seeds, &targets, metric, out))
}

/// Direct route when origin and destination lie on one segment.
fn same_segment(idx: &SpatialIndex, origin: &Snap, dest: &Snap) -> Option<Path> {
    if origin.seg != dest.seg {
        return None;
    }
    let s = idx.segment(origin.seg);
    let dt = dest.t - origin.t;
    let (time, len) = if dt >= 0.0 && s.fwd.is_some() {
        (dt * s.fwd_time as f64, dt * s.fwd_len_m as f64)
    } else if dt < 0.0 && s.rev.is_some() {
        (-dt * s.rev_time as f64, -dt * s.rev_len_m as f64)
    } else {
        return None; // one-way the wrong direction: fall back to search
    };
    Some(Path {
        time_s: time,
        length_m: len,
        nodes: vec![],
        geom: vec![origin.point, dest.point],
    })
}

/// Endpoints to seed a search from, with partial cost in to each — the
/// segment-snapped equivalent of a zero-cost single nearest-vertex seed.
/// Exposed so other point-to-point searches (e.g. a node-based CH query) can
/// seed the same way `route_snapped` does instead of rounding to one vertex
/// at zero cost.
pub fn seeds_for(idx: &SpatialIndex, origin: &Snap) -> Vec<Endpoint> {
    let s = idx.segment(origin.seg);
    let t = origin.t;
    let mut v = Vec::new();
    if s.fwd.is_some() {
        // toward v
        v.push((
            s.v,
            (1.0 - t) * s.fwd_time as f64,
            (1.0 - t) * s.fwd_len_m as f64,
        ));
    }
    if s.rev.is_some() {
        // toward u
        v.push((s.u, t * s.rev_time as f64, t * s.rev_len_m as f64));
    }
    v
}

/// Endpoints the destination can be reached through, with partial cost in.
/// See [`seeds_for`].
pub fn targets_for(idx: &SpatialIndex, dest: &Snap) -> Vec<Endpoint> {
    let s = idx.segment(dest.seg);
    let t = dest.t;
    let mut v = Vec::new();
    if s.fwd.is_some() {
        // reach u, go forward to point
        v.push((s.u, t * s.fwd_time as f64, t * s.fwd_len_m as f64));
    }
    if s.rev.is_some() {
        // reach v, go back
        v.push((
            s.v,
            (1.0 - t) * s.rev_time as f64,
            (1.0 - t) * s.rev_len_m as f64,
        ));
    }
    v
}

/// Common search output: the interior node path and chosen seed/target nodes.
/// Public so other searches over segment-snapped endpoints (e.g. a CH query)
/// can hand their own result to [`finish`] and get the same accounting.
///
/// `edges[i]` must be the edge actually traversed from `nodes[i]` to
/// `nodes[i+1]` (so `edges.len() == nodes.len().saturating_sub(1)`) whenever
/// the caller's search tracked it — [`finish`] sums time/length by edge id
/// directly, rather than re-deriving the edge from node adjacency, which
/// picks the wrong edge when two nodes are joined by more than one directed
/// edge (parallel OSM ways). Pass an empty `edges` only when the caller has
/// no edge ids to give (e.g. a CH node-based path, which only has nodes);
/// `finish` then falls back to node adjacency, disambiguating parallel edges
/// by minimum weight under `metric` instead of taking the first match.
pub struct SearchOut {
    pub nodes: Vec<u32>,
    pub edges: Vec<u32>,
    pub seed_node: u32,
    pub target_node: u32,
}

/// Assemble the final [`Path`]: sum true time and length along the chosen
/// route, independent of which metric was optimized, plus the partial
/// segment cost at each end (looked up from `seeds`/`targets` by which
/// endpoint the search actually used).
pub fn finish(
    g: &Graph,
    origin: &Snap,
    dest: &Snap,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    metric: Metric,
    out: SearchOut,
) -> Path {
    let (seed_t, seed_l) = seeds
        .iter()
        .find(|e| e.0 == out.seed_node)
        .map(|e| (e.1, e.2))
        .unwrap_or((0.0, 0.0));
    let (tgt_t, tgt_l) = targets
        .iter()
        .find(|e| e.0 == out.target_node)
        .map(|e| (e.1, e.2))
        .unwrap_or((0.0, 0.0));

    let mut time = seed_t + tgt_t;
    let mut length = seed_l + tgt_l;
    if out.edges.len() == out.nodes.len().saturating_sub(1) && !out.edges.is_empty() {
        for &e in &out.edges {
            time += g.edge_time(e as usize) as f64;
            length += g.edge_length(e as usize) as f64;
        }
    } else {
        for w in out.nodes.windows(2) {
            if let Some(e) = g.neighbors(w[0]).filter(|e| e.to == w[1]).min_by(|a, b| {
                metric
                    .weight(a.time_s, a.length_m)
                    .total_cmp(&metric.weight(b.time_s, b.length_m))
            }) {
                time += e.time_s as f64;
                length += e.length_m as f64;
            }
        }
    }
    let mut geom = Vec::with_capacity(out.nodes.len() + 2);
    geom.push(origin.point);
    geom.extend(g.path_geometry(&out.nodes));
    geom.push(dest.point);

    Path {
        time_s: time,
        length_m: length,
        nodes: out.nodes,
        geom,
    }
}

// --- heap state ------------------------------------------------------------

#[derive(Copy, Clone, PartialEq)]
struct St {
    key: f64,
    cost: f64,
    id: u32,
}
impl Eq for St {}
impl Ord for St {
    fn cmp(&self, o: &Self) -> Ordering {
        o.key
            .partial_cmp(&self.key)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.id.cmp(&o.id))
    }
}
impl PartialOrd for St {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// Admissible heuristic for a metric: straight-line distance, divided by the
/// max speed for the time metric so the estimate stays a lower bound.
fn heuristic(
    g: &Graph,
    goal: [f64; 2],
    use_heuristic: bool,
    metric: Metric,
) -> impl Fn(u32) -> f64 + '_ {
    let scale = match (use_heuristic, metric) {
        (false, _) => 0.0,
        (true, Metric::Distance) => 1.0,
        (true, Metric::Time) => 1.0 / g.max_speed_mps(),
    };
    move |node: u32| {
        if scale == 0.0 {
            0.0
        } else {
            haversine(g.coord(node), goal) * scale
        }
    }
}

// --- node-based multi-source / multi-target Dijkstra/A* --------------------

fn node_search(
    g: &Graph,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    goal: [f64; 2],
    use_heuristic: bool,
    metric: Metric,
) -> Option<SearchOut> {
    let n = g.num_nodes();
    let h = heuristic(g, goal, use_heuristic, metric);
    let seed_cost = |e: &Endpoint| metric.weight(e.1 as f32, e.2 as f32);
    let tgt: HashMap<u32, f64> = targets.iter().map(|e| (e.0, seed_cost(e))).collect();

    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    // Edge actually relaxed to reach this node, so reconstruction can sum
    // time/length by edge id instead of re-deriving it from node adjacency
    // (ambiguous when two nodes are joined by more than one directed edge).
    let mut prev_edge = vec![u32::MAX; n];
    let mut heap = BinaryHeap::new();
    for e in seeds {
        let c = seed_cost(e);
        if c < dist[e.0 as usize] {
            dist[e.0 as usize] = c;
            prev[e.0 as usize] = u32::MAX; // seed marker
            heap.push(St {
                key: c + h(e.0),
                cost: c,
                id: e.0,
            });
        }
    }

    let mut best = f64::INFINITY;
    let mut best_node = u32::MAX;
    while let Some(St { cost, id: node, .. }) = heap.pop() {
        if cost > dist[node as usize] {
            continue;
        }
        if cost > best {
            break;
        }
        if let Some(&off) = tgt.get(&node)
            && cost + off < best
        {
            best = cost + off;
            best_node = node;
        }
        for e in g.out_edges(node) {
            let to = g.edge_target(e);
            let nc = cost + metric.weight(g.edge_time(e), g.edge_length(e));
            if nc < dist[to as usize] {
                dist[to as usize] = nc;
                prev[to as usize] = node;
                prev_edge[to as usize] = e as u32;
                heap.push(St {
                    key: nc + h(to),
                    cost: nc,
                    id: to,
                });
            }
        }
    }
    if best_node == u32::MAX {
        return None;
    }

    let mut nodes = vec![best_node];
    let mut edges = Vec::new();
    let mut cur = best_node;
    while prev[cur as usize] != u32::MAX {
        edges.push(prev_edge[cur as usize]);
        cur = prev[cur as usize];
        nodes.push(cur);
    }
    nodes.reverse();
    edges.reverse();
    Some(SearchOut {
        seed_node: nodes[0],
        target_node: best_node,
        nodes,
        edges,
    })
}

// --- turn-aware (edge-based) multi-source / multi-target -------------------

fn turn_search(
    g: &Graph,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    goal: [f64; 2],
    use_heuristic: bool,
    metric: Metric,
) -> Option<SearchOut> {
    let m = g.num_edges();
    let restr = g.restrictions();
    let h = heuristic(g, goal, use_heuristic, metric);
    let seed_cost = |e: &Endpoint| metric.weight(e.1 as f32, e.2 as f32);
    let edge_w = |e: usize| metric.weight(g.edge_time(e), g.edge_length(e));
    let tgt: HashMap<u32, f64> = targets.iter().map(|e| (e.0, seed_cost(e))).collect();

    let mut dist = vec![f64::INFINITY; m];
    let mut pred = vec![u32::MAX; m];
    let mut seed_node_of = HashMap::new();
    let mut heap = BinaryHeap::new();
    let mut best = f64::INFINITY;
    // A seed node may itself be the destination endpoint (origin and dest share
    // a junction): record that before expanding any edges.
    let mut best_seed = u32::MAX;
    // Seed: depart each seed node in every direction (first turn unconstrained).
    for e in seeds {
        let base = seed_cost(e);
        if let Some(&off) = tgt.get(&e.0)
            && base + off < best
        {
            best = base + off;
            best_seed = e.0;
        }
        for f in g.out_edges(e.0) {
            let nc = base + edge_w(f);
            if nc < dist[f] {
                dist[f] = nc;
                pred[f] = u32::MAX;
                seed_node_of.insert(f as u32, e.0);
                heap.push(St {
                    key: nc + h(g.edge_target(f)),
                    cost: nc,
                    id: f as u32,
                });
            }
        }
    }

    let mut best_edge = u32::MAX;
    while let Some(St { cost, id: edge, .. }) = heap.pop() {
        let edge = edge as usize;
        if cost > dist[edge] {
            continue;
        }
        if cost > best {
            break;
        }
        let via = g.edge_target(edge);
        if let Some(&off) = tgt.get(&via)
            && cost + off < best
        {
            best = cost + off;
            best_edge = edge as u32;
        }
        let from_way = g.edge_way(edge);
        for f in g.out_edges(via) {
            let to_way = g.edge_way(f);
            let is_reversal = from_way == to_way && g.edge_target(f) == g.edge_source(edge);
            if restr.forbids(via, from_way, to_way, is_reversal) {
                continue;
            }
            let nc = cost + edge_w(f);
            if nc < dist[f] {
                dist[f] = nc;
                pred[f] = edge as u32;
                heap.push(St {
                    key: nc + h(g.edge_target(f)),
                    cost: nc,
                    id: f as u32,
                });
            }
        }
    }
    // The destination was a seed node itself — a one-node route.
    if best_seed != u32::MAX && best_edge == u32::MAX {
        return Some(SearchOut {
            nodes: vec![best_seed],
            edges: Vec::new(),
            seed_node: best_seed,
            target_node: best_seed,
        });
    }
    if best_edge == u32::MAX {
        return None;
    }

    let mut edges = vec![best_edge as usize];
    let mut cur = best_edge as usize;
    while pred[cur] != u32::MAX {
        cur = pred[cur] as usize;
        edges.push(cur);
    }
    edges.reverse();
    let seed_node = *seed_node_of.get(&(edges[0] as u32)).unwrap();
    let mut nodes = Vec::with_capacity(edges.len() + 1);
    nodes.push(seed_node);
    for &e in &edges {
        nodes.push(g.edge_target(e));
    }
    let target_node = *nodes.last().unwrap();
    Some(SearchOut {
        seed_node,
        target_node,
        nodes,
        edges: edges.into_iter().map(|e| e as u32).collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    #[test]
    fn snapped_route_includes_partial_edges() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([0.5, 0.98]).unwrap();
        let d = idx.snap([0.5, 0.02]).unwrap();
        let p = route_snapped(&g, &idx, &o, &d, true, false, Metric::Time).unwrap();
        let geom = p.geometry(&g);
        assert!((geom.first().unwrap()[1] - 1.0).abs() < 1e-6);
        assert!((geom.last().unwrap()[1] - 0.0).abs() < 1e-6);
        assert!(p.time_s > 0.0 && p.length_m > 0.0);
    }

    #[test]
    fn same_segment_is_direct() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([0.25, 0.99]).unwrap();
        let d = idx.snap([0.75, 0.99]).unwrap();
        assert_eq!(o.seg, d.seg);
        let p = route_snapped(&g, &idx, &o, &d, false, false, Metric::Time).unwrap();
        assert_eq!(p.geometry(&g).len(), 2);
    }

    #[test]
    fn turn_and_node_agree_without_restrictions() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([0.1, 0.99]).unwrap();
        let d = idx.snap([0.9, 0.01]).unwrap();
        let a = route_snapped(&g, &idx, &o, &d, true, false, Metric::Time).unwrap();
        let b = route_snapped(&g, &idx, &o, &d, true, true, Metric::Time).unwrap();
        assert!((a.time_s - b.time_s).abs() < 1e-9);
    }

    #[test]
    fn distance_metric_can_differ_from_time() {
        // Bidirectional diamond with entry/exit stubs so both branches stay
        // reachable from the snapped junction. Two J→E branches:
        //   via A: t=1+1, len=100+100  (fast, long)
        //   via B: t=5+5, len=10+10    (slow, short)
        // Nodes: 0=anchor 1=J 2=A 3=B 4=E 5=X
        use crate::graph::{Graph, RawEdge};
        let coords = vec![
            [-1.0, 0.0],
            [0.0, 0.0],
            [1.0, 1.0],
            [1.0, -1.0],
            [2.0, 0.0],
            [3.0, 0.0],
        ];
        let osm_ids = vec![0, 1, 2, 3, 4, 5];
        let mut edges = Vec::new();
        let mut bi = |a, b, t: f32, l: f32, way| {
            edges.push(RawEdge::new(a, b, t, l, way));
            edges.push(RawEdge::new(b, a, t, l, way));
        };
        bi(0, 1, 1.0, 10.0, 0); // entry stub anchor→J
        bi(1, 2, 1.0, 100.0, 1); // J→A fast/long
        bi(2, 4, 1.0, 100.0, 2); // A→E
        bi(1, 3, 5.0, 10.0, 3); // J→B slow/short
        bi(3, 4, 5.0, 10.0, 4); // B→E
        bi(4, 5, 1.0, 10.0, 5); // exit stub E→X
        let g = Graph::from_edges(coords, osm_ids, edges, "t".into());
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([-0.5, 0.0]).unwrap(); // mid of anchor→J
        let d = idx.snap([2.5, 0.0]).unwrap(); // mid of E→X
        let fast = route_snapped(&g, &idx, &o, &d, false, false, Metric::Time).unwrap();
        let short = route_snapped(&g, &idx, &o, &d, false, false, Metric::Distance).unwrap();
        // Fast route is quicker but longer; short route is slower but shorter.
        assert!(
            fast.time_s < short.time_s,
            "fast {} short {}",
            fast.time_s,
            short.time_s
        );
        assert!(short.length_m < fast.length_m);
        assert!(fast.length_m > 150.0); // through A (≈200 + stubs)
        assert!(short.length_m < 60.0); // through B (≈20 + stubs)
    }

    #[test]
    fn parallel_interior_edge_reports_the_traversed_edge_not_the_first_csr_match() {
        // Two OSM ways between the same node pair in the interior of the
        // route (a service road paralleling a main road): a slow/long edge
        // inserted first, then a fast/short one. Reconstruction must sum the
        // edge the search actually traversed (the fast one), not whichever
        // parallel edge happens to come first in CSR order.
        use crate::graph::{Graph, RawEdge};
        let coords = vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]];
        let osm_ids = vec![0, 1, 2, 3];
        let edges = vec![
            RawEdge::new(0, 1, 1.0, 10.0, 0),
            RawEdge::new(1, 0, 1.0, 10.0, 0),
            RawEdge::new(1, 2, 100.0, 1000.0, 1), // slow/long, inserted first
            RawEdge::new(1, 2, 1.0, 10.0, 2),     // fast/short
            RawEdge::new(2, 1, 1.0, 10.0, 2),
            RawEdge::new(2, 3, 1.0, 10.0, 3),
            RawEdge::new(3, 2, 1.0, 10.0, 3),
        ];
        let g = Graph::from_edges(coords, osm_ids, edges, "t".into());
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([0.5, 0.0]).unwrap(); // mid of 0-1
        let d = idx.snap([2.5, 0.0]).unwrap(); // mid of 2-3
        let p = route_snapped(&g, &idx, &o, &d, false, false, Metric::Time).unwrap();
        // 0.5 (partial 0->1) + 1.0 (fast 1->2) + 0.5 (partial 2->3) = 2.0.
        // The old node-adjacency re-lookup would have picked the slow parallel
        // edge (time=100) purely because it was inserted first, reporting
        // ~101.0 instead.
        assert!((p.time_s - 2.0).abs() < 1e-6, "time_s={}", p.time_s);
        assert!((p.length_m - 20.0).abs() < 1e-6, "length_m={}", p.length_m);
    }
}
