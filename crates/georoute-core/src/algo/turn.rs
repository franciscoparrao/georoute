//! Turn-aware shortest paths via **edge-based** search.
//!
//! Plain node-based Dijkstra cannot honor turn restrictions because the
//! decision "may I go from way A to way B here?" depends on *how you arrived*,
//! not just on the node. The fix, used by OSRM, is to search over **edges**:
//! a search state is the directed edge just traversed, and a transition
//! `e → f` (where `f` leaves the head node of `e`) is allowed only if the turn
//! `way(e) → head(e) → way(f)` is not restricted.
//!
//! Cost and result are identical to node-based search when the graph has no
//! restrictions; the only price is a search space of size `|E|` instead of
//! `|V|`. Point-to-point routing uses this automatically when the graph
//! carries restrictions (see the CLI); isochrones and OD matrices remain
//! node-based in v0.2.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use super::dijkstra::Path;
use crate::geo::haversine;
use crate::graph::Graph;

#[derive(Copy, Clone, PartialEq)]
struct State {
    /// Priority key: g(e) for Dijkstra, g(e)+h for A*.
    key: f64,
    cost: f64,
    /// The edge just traversed (search node in the edge-expanded graph).
    edge: u32,
}
impl Eq for State {}
impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .key
            .partial_cmp(&self.key)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.edge.cmp(&other.edge))
    }
}
impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Maximum edge speed in m/s, for the A* heuristic (mirrors `astar.rs`).
fn max_speed_mps(g: &Graph) -> f64 {
    let mut best = f64::MIN_POSITIVE;
    for e in 0..g.num_edges() {
        let t = g.edge_time(e) as f64;
        if t > 0.0 {
            best = best.max(g.edge_length(e) as f64 / t);
        }
    }
    best
}

/// Turn-aware fastest path from `src` to `dst`, honoring turn restrictions.
///
/// `use_heuristic = true` runs A* (faster, point-to-point); `false` runs plain
/// edge-based Dijkstra. Both return the optimal route.
pub fn turn_aware_path(g: &Graph, src: u32, dst: u32, use_heuristic: bool) -> Option<Path> {
    if src == dst {
        return Some(Path { time_s: 0.0, length_m: 0.0, nodes: vec![src], geom: Vec::new() });
    }
    let m = g.num_edges();
    let restr = g.restrictions();
    let goal = g.coord(dst);
    let inv_max_speed = if use_heuristic { 1.0 / max_speed_mps(g) } else { 0.0 };
    let h = |node: u32| -> f64 {
        if use_heuristic {
            haversine(g.coord(node), goal) * inv_max_speed
        } else {
            0.0
        }
    };

    let mut dist = vec![f64::INFINITY; m];
    let mut pred = vec![u32::MAX; m]; // predecessor edge per edge
    let mut heap = BinaryHeap::new();

    // Seed: every edge leaving the source. The first edge has no incoming way,
    // so no turn restriction applies to departing the origin.
    for e in g.out_edges(src) {
        let t = g.edge_time(e) as f64;
        if t < dist[e] {
            dist[e] = t;
            heap.push(State { key: t + h(g.edge_target(e)), cost: t, edge: e as u32 });
        }
    }

    while let Some(State { cost, edge, .. }) = heap.pop() {
        let edge = edge as usize;
        if cost > dist[edge] {
            continue;
        }
        let via = g.edge_target(edge); // node we are now at
        if via == dst {
            return Some(reconstruct(g, &pred, src, edge));
        }
        let from_way = g.edge_way(edge);
        for f in g.out_edges(via) {
            let to_way = g.edge_way(f);
            if restr.forbids(via, from_way, to_way) {
                continue;
            }
            let nc = cost + g.edge_time(f) as f64;
            if nc < dist[f] {
                dist[f] = nc;
                pred[f] = edge as u32;
                heap.push(State { key: nc + h(g.edge_target(f)), cost: nc, edge: f as u32 });
            }
        }
    }
    None
}

/// Rebuild the route from the final edge by walking predecessor edges back to
/// a seed edge (whose predecessor is `u32::MAX`).
fn reconstruct(g: &Graph, pred: &[u32], src: u32, last_edge: usize) -> Path {
    let mut edges = vec![last_edge];
    let mut cur = last_edge;
    while pred[cur] != u32::MAX {
        cur = pred[cur] as usize;
        edges.push(cur);
    }
    edges.reverse();

    let mut nodes = Vec::with_capacity(edges.len() + 1);
    nodes.push(src);
    let mut time_s = 0.0;
    let mut length_m = 0.0;
    for &e in &edges {
        nodes.push(g.edge_target(e));
        time_s += g.edge_time(e) as f64;
        length_m += g.edge_length(e) as f64;
    }
    Path { time_s, length_m, nodes, geom: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::{Graph, RawEdge};
    use crate::restriction::TurnRestrictions;

    /// A 4-node graph used to test turn restrictions:
    ///
    ///   0 --w0--> 1 --w1--> 2        (preferred straight route, time 2)
    ///             |
    ///            w2 (1 -> 3, time 1)
    ///   3 --w3--> 2                    (detour, total 0->1->3->2 = time 3)
    fn turn_graph(restr: TurnRestrictions) -> Graph {
        let coords = vec![[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [1.0, -1.0]];
        let osm_ids = vec![0, 1, 2, 3];
        let e = |from, to, way| RawEdge { from, to, time_s: 1.0, length_m: 10.0, way };
        let edges = vec![
            e(0, 1, 0), // w0
            e(1, 2, 1), // w1 straight
            e(1, 3, 2), // w2 down
            e(3, 2, 3), // w3
        ];
        Graph::from_edges_with(coords, osm_ids, edges, restr, "test".into())
    }

    #[test]
    fn unrestricted_takes_straight_route() {
        let g = turn_graph(TurnRestrictions::default());
        let p = turn_aware_path(&g, 0, 2, true).unwrap();
        assert_eq!(p.nodes, vec![0, 1, 2]);
        assert!((p.time_s - 2.0).abs() < 1e-9);
    }

    #[test]
    fn no_turn_forces_detour() {
        // Forbid w0 -> via node 1 -> w1 (the straight turn). Router must detour
        // 0 -> 1 -> 3 -> 2.
        let mut r = TurnRestrictions::default();
        r.add_no(1, 0, 1);
        let g = turn_graph(r);
        let p = turn_aware_path(&g, 0, 2, true).unwrap();
        assert_eq!(p.nodes, vec![0, 1, 3, 2]);
        assert!((p.time_s - 3.0).abs() < 1e-9);
    }

    #[test]
    fn only_turn_restricts_alternatives() {
        // At node 1 coming from w0, ONLY w2 (the down turn) is allowed.
        let mut r = TurnRestrictions::default();
        r.add_only(1, 0, 2);
        let g = turn_graph(r);
        let p = turn_aware_path(&g, 0, 2, true).unwrap();
        assert_eq!(p.nodes, vec![0, 1, 3, 2]); // forced through the detour
    }

    #[test]
    fn astar_and_dijkstra_agree_with_restrictions() {
        let mut r = TurnRestrictions::default();
        r.add_no(1, 0, 1);
        let g = turn_graph(r);
        let a = turn_aware_path(&g, 0, 2, true).unwrap();
        let d = turn_aware_path(&g, 0, 2, false).unwrap();
        assert_eq!(a.nodes, d.nodes);
        assert!((a.time_s - d.time_s).abs() < 1e-9);
    }
}
