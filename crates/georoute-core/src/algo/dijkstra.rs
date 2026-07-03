//! Dijkstra's algorithm: point-to-point paths and one-to-all time fields.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::graph::Graph;

/// A computed route: total time, total length, and the node sequence.
///
/// `geom`, when non-empty, is the explicit `[lon, lat]` geometry — used by
/// snapped routes whose endpoints are projected points, not graph vertices.
/// When empty, geometry is the coordinates of `nodes`.
#[derive(Debug, Clone)]
pub struct Path {
    pub time_s: f64,
    pub length_m: f64,
    pub nodes: Vec<u32>,
    pub geom: Vec<[f64; 2]>,
}

impl Path {
    /// The route geometry as `[lon, lat]` points.
    pub fn geometry(&self, g: &Graph) -> Vec<[f64; 2]> {
        if self.geom.is_empty() {
            g.path_geometry(&self.nodes)
        } else {
            self.geom.clone()
        }
    }
}

/// Min-heap entry ordered by ascending cost.
#[derive(Copy, Clone, PartialEq)]
struct State {
    cost: f64,
    node: u32,
}
impl Eq for State {}
impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed so `BinaryHeap` (a max-heap) pops the smallest cost.
        other
            .cost
            .partial_cmp(&self.cost)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.node.cmp(&other.node))
    }
}
impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Shortest (minimum travel-time) path from `src` to `dst`.
///
/// Returns `None` if `dst` is unreachable. Use [`crate::algo::astar_path`] for
/// faster point-to-point queries on large graphs.
pub fn dijkstra_path(g: &Graph, src: u32, dst: u32) -> Option<Path> {
    let n = g.num_nodes();
    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    let mut heap = BinaryHeap::new();

    dist[src as usize] = 0.0;
    heap.push(State {
        cost: 0.0,
        node: src,
    });

    while let Some(State { cost, node }) = heap.pop() {
        if node == dst {
            return Some(reconstruct(g, &prev, src, dst, cost));
        }
        if cost > dist[node as usize] {
            continue;
        }
        for e in g.neighbors(node) {
            let next = cost + e.time_s as f64;
            if next < dist[e.to as usize] {
                dist[e.to as usize] = next;
                prev[e.to as usize] = node;
                heap.push(State {
                    cost: next,
                    node: e.to,
                });
            }
        }
    }
    None
}

/// One-to-all travel times from `src`, in seconds.
///
/// Entry `i` is the fastest time to node `i`, or `f64::INFINITY` if
/// unreachable. If `cutoff_s` is `Some(t)`, the search stops expanding nodes
/// beyond `t` seconds — the key primitive for isochrones and OD matrices.
pub fn one_to_all(g: &Graph, src: u32, cutoff_s: Option<f64>) -> Vec<f64> {
    let n = g.num_nodes();
    let mut dist = vec![f64::INFINITY; n];
    let mut heap = BinaryHeap::new();
    let cutoff = cutoff_s.unwrap_or(f64::INFINITY);

    dist[src as usize] = 0.0;
    heap.push(State {
        cost: 0.0,
        node: src,
    });

    while let Some(State { cost, node }) = heap.pop() {
        if cost > dist[node as usize] {
            continue;
        }
        for e in g.neighbors(node) {
            let next = cost + e.time_s as f64;
            if next <= cutoff && next < dist[e.to as usize] {
                dist[e.to as usize] = next;
                heap.push(State {
                    cost: next,
                    node: e.to,
                });
            }
        }
    }
    dist
}

/// One-to-all travel times from several sources, each with an initial offset.
///
/// `sources` are `(node, start_time)` pairs; entry `i` is the earliest time to
/// reach node `i` from *any* source, or `f64::INFINITY` if beyond `cutoff_s`.
/// This is the walk-network primitive for multimodal door-to-door isochrones:
/// seed the origin at 0 and every alighting stop at its elapsed travel time.
pub fn one_to_all_multi(g: &Graph, sources: &[(u32, f64)], cutoff_s: Option<f64>) -> Vec<f64> {
    let n = g.num_nodes();
    let mut dist = vec![f64::INFINITY; n];
    let mut heap = BinaryHeap::new();
    let cutoff = cutoff_s.unwrap_or(f64::INFINITY);

    for &(node, t) in sources {
        if t <= cutoff && t < dist[node as usize] {
            dist[node as usize] = t;
            heap.push(State { cost: t, node });
        }
    }

    while let Some(State { cost, node }) = heap.pop() {
        if cost > dist[node as usize] {
            continue;
        }
        for e in g.neighbors(node) {
            let next = cost + e.time_s as f64;
            if next <= cutoff && next < dist[e.to as usize] {
                dist[e.to as usize] = next;
                heap.push(State {
                    cost: next,
                    node: e.to,
                });
            }
        }
    }
    dist
}

/// Rebuild the path geometry and accumulate length once the target is settled.
fn reconstruct(g: &Graph, prev: &[u32], src: u32, dst: u32, time_s: f64) -> Path {
    let mut nodes = vec![dst];
    let mut cur = dst;
    while cur != src {
        cur = prev[cur as usize];
        nodes.push(cur);
    }
    nodes.reverse();

    // Sum edge lengths along the reconstructed path.
    let mut length_m = 0.0;
    for w in nodes.windows(2) {
        let (a, b) = (w[0], w[1]);
        if let Some(e) = g.neighbors(a).find(|e| e.to == b) {
            length_m += e.length_m as f64;
        }
    }
    Path {
        time_s,
        length_m,
        nodes,
        geom: Vec::new(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    #[test]
    fn finds_cheapest_path_around_the_ring() {
        let g = square_graph();
        // 0->1->2->3 costs 3; 0->3 directly costs 2. Shortest 0->3 is direct.
        let p = dijkstra_path(&g, 0, 3).unwrap();
        assert_eq!(p.nodes, vec![0, 3]);
        assert!((p.time_s - 2.0).abs() < 1e-9);
    }

    #[test]
    fn finds_cheapest_path_via_intermediate() {
        let g = square_graph();
        // 0->2: via 1 costs 2, direct edge absent. Shortest is 0->1->2.
        let p = dijkstra_path(&g, 0, 2).unwrap();
        assert!((p.time_s - 2.0).abs() < 1e-9);
        assert_eq!(*p.nodes.first().unwrap(), 0);
        assert_eq!(*p.nodes.last().unwrap(), 2);
    }

    #[test]
    fn one_to_all_respects_cutoff() {
        let g = square_graph();
        let d = one_to_all(&g, 0, Some(1.5));
        // node 0 reachable at 0, node 1 at 1.0, node 3 at... 2.0 (> cutoff)
        assert_eq!(d[0], 0.0);
        assert!((d[1] - 1.0).abs() < 1e-9);
        assert!(
            d[3].is_infinite(),
            "node 3 beyond cutoff should be unreached"
        );
    }
}
