//! A* search for fast point-to-point queries.
//!
//! The heuristic is the straight-line (haversine) distance to the target
//! divided by the graph's maximum edge speed. Because no edge can be faster
//! than that, the estimate never overshoots the true remaining time — it is
//! admissible, so A* returns the optimal path while exploring far fewer nodes
//! than plain Dijkstra.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use super::dijkstra::Path;
use crate::geo::haversine;
use crate::graph::Graph;

#[derive(Copy, Clone, PartialEq)]
struct State {
    /// Estimated total cost: g(n) + h(n).
    est: f64,
    /// Actual cost so far: g(n).
    cost: f64,
    node: u32,
}
impl Eq for State {}
impl Ord for State {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .est
            .partial_cmp(&self.est)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.node.cmp(&other.node))
    }
}
impl PartialOrd for State {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

/// Maximum edge speed in m/s across the graph (used for the heuristic).
fn max_speed_mps(g: &Graph) -> f64 {
    let mut best = f64::MIN_POSITIVE;
    for node in 0..g.num_nodes() as u32 {
        for e in g.neighbors(node) {
            if e.time_s > 0.0 {
                best = best.max(e.length_m as f64 / e.time_s as f64);
            }
        }
    }
    best
}

/// Optimal path from `src` to `dst` via A*. Equivalent result to
/// [`dijkstra_path`](super::dijkstra_path) but typically much faster.
pub fn astar_path(g: &Graph, src: u32, dst: u32) -> Option<Path> {
    let n = g.num_nodes();
    let inv_max_speed = 1.0 / max_speed_mps(g);
    let goal = g.coord(dst);
    let h = |node: u32| haversine(g.coord(node), goal) * inv_max_speed;

    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    let mut heap = BinaryHeap::new();

    dist[src as usize] = 0.0;
    heap.push(State { est: h(src), cost: 0.0, node: src });

    while let Some(State { cost, node, .. }) = heap.pop() {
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
                    est: next + h(e.to),
                    cost: next,
                    node: e.to,
                });
            }
        }
    }
    None
}

fn reconstruct(g: &Graph, prev: &[u32], src: u32, dst: u32, time_s: f64) -> Path {
    let mut nodes = vec![dst];
    let mut cur = dst;
    while cur != src {
        cur = prev[cur as usize];
        nodes.push(cur);
    }
    nodes.reverse();
    let mut length_m = 0.0;
    for w in nodes.windows(2) {
        if let Some(e) = g.neighbors(w[0]).find(|e| e.to == w[1]) {
            length_m += e.length_m as f64;
        }
    }
    Path { time_s, length_m, nodes, geom: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::algo::dijkstra_path;
    use crate::graph::tests::square_graph;

    #[test]
    fn astar_matches_dijkstra() {
        let g = square_graph();
        for (s, t) in [(0u32, 2u32), (0, 3), (1, 3), (2, 0)] {
            let a = astar_path(&g, s, t).unwrap();
            let d = dijkstra_path(&g, s, t).unwrap();
            assert!(
                (a.time_s - d.time_s).abs() < 1e-9,
                "{s}->{t}: astar {} vs dijkstra {}",
                a.time_s,
                d.time_s
            );
        }
    }
}
