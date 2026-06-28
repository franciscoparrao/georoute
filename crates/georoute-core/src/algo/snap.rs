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
//! Both a plain node-based search and a turn-aware (edge-based) search are
//! provided. The turn-aware variant honors restrictions at interior junctions;
//! the single turn at the origin/destination segment is left unconstrained (a
//! negligible, documented approximation).

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap};

use super::dijkstra::Path;
use crate::geo::haversine;
use crate::graph::Graph;
use crate::index::{SpatialIndex, Snap};

/// `(node, partial_time_s, partial_len_m)`.
type Endpoint = (u32, f64, f64);

/// Travel-time-minimizing route between two snapped points.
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
) -> Option<Path> {
    // Fast path: both ends on the same segment.
    if let Some(p) = same_segment(idx, origin, dest) {
        return Some(p);
    }
    let seeds = seeds_for(idx, origin);
    let targets = targets_for(idx, dest);
    if seeds.is_empty() || targets.is_empty() {
        return None;
    }

    let out = if use_turns {
        turn_search(g, &seeds, &targets, dest.point, use_heuristic)
    } else {
        node_search(g, &seeds, &targets, dest.point, use_heuristic)
    }?;

    Some(finish(g, origin, dest, &seeds, &targets, out))
}

/// Direct route when origin and destination lie on one segment.
fn same_segment(idx: &SpatialIndex, origin: &Snap, dest: &Snap) -> Option<Path> {
    if origin.seg != dest.seg {
        return None;
    }
    let s = idx.segment(origin.seg);
    let dt = dest.t - origin.t;
    let (time, len) = if dt >= 0.0 && s.fwd.is_some() {
        (dt * s.fwd_time as f64, dt * s.len_m as f64)
    } else if dt < 0.0 && s.rev.is_some() {
        (-dt * s.rev_time as f64, -dt * s.len_m as f64)
    } else {
        return None; // one-way the wrong direction: fall back to search
    };
    Some(Path { time_s: time, length_m: len, nodes: vec![], geom: vec![origin.point, dest.point] })
}

/// Endpoints to seed the search from, with partial cost in to each.
fn seeds_for(idx: &SpatialIndex, origin: &Snap) -> Vec<Endpoint> {
    let s = idx.segment(origin.seg);
    let (t, len) = (origin.t, s.len_m as f64);
    let mut v = Vec::new();
    if s.fwd.is_some() {
        v.push((s.v, (1.0 - t) * s.fwd_time as f64, (1.0 - t) * len)); // toward v
    }
    if s.rev.is_some() {
        v.push((s.u, t * s.rev_time as f64, t * len)); // toward u
    }
    v
}

/// Endpoints the destination can be reached through, with partial cost in.
fn targets_for(idx: &SpatialIndex, dest: &Snap) -> Vec<Endpoint> {
    let s = idx.segment(dest.seg);
    let (t, len) = (dest.t, s.len_m as f64);
    let mut v = Vec::new();
    if s.fwd.is_some() {
        v.push((s.u, t * s.fwd_time as f64, t * len)); // reach u, go forward to point
    }
    if s.rev.is_some() {
        v.push((s.v, (1.0 - t) * s.rev_time as f64, (1.0 - t) * len)); // reach v, go back
    }
    v
}

/// Common search output: total time, the interior node path, and the chosen
/// seed/target endpoints (to attach partial lengths).
struct SearchOut {
    time: f64,
    nodes: Vec<u32>,
    seed_node: u32,
    target_node: u32,
}

/// Assemble the final [`Path`] from a search result plus the snap partials.
fn finish(
    g: &Graph,
    origin: &Snap,
    dest: &Snap,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    out: SearchOut,
) -> Path {
    let seed_len = seeds.iter().find(|e| e.0 == out.seed_node).map(|e| e.2).unwrap_or(0.0);
    let tgt_len = targets.iter().find(|e| e.0 == out.target_node).map(|e| e.2).unwrap_or(0.0);

    let mut length = seed_len + tgt_len;
    for w in out.nodes.windows(2) {
        if let Some(e) = g.neighbors(w[0]).find(|e| e.to == w[1]) {
            length += e.length_m as f64;
        }
    }
    let mut geom = Vec::with_capacity(out.nodes.len() + 2);
    geom.push(origin.point);
    geom.extend(out.nodes.iter().map(|&n| g.coord(n)));
    geom.push(dest.point);

    Path { time_s: out.time, length_m: length, nodes: out.nodes, geom }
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
        o.key.partial_cmp(&self.key).unwrap_or(Ordering::Equal).then_with(|| self.id.cmp(&o.id))
    }
}
impl PartialOrd for St {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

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

// --- node-based multi-source / multi-target Dijkstra/A* --------------------

fn node_search(
    g: &Graph,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    goal: [f64; 2],
    use_heuristic: bool,
) -> Option<SearchOut> {
    let n = g.num_nodes();
    let inv = if use_heuristic { 1.0 / max_speed_mps(g) } else { 0.0 };
    let h = |node: u32| if use_heuristic { haversine(g.coord(node), goal) * inv } else { 0.0 };
    let tgt: HashMap<u32, f64> = targets.iter().map(|&(n, t, _)| (n, t)).collect();

    let mut dist = vec![f64::INFINITY; n];
    let mut prev = vec![u32::MAX; n];
    let mut heap = BinaryHeap::new();
    for &(node, t, _) in seeds {
        if t < dist[node as usize] {
            dist[node as usize] = t;
            prev[node as usize] = u32::MAX; // seed marker
            heap.push(St { key: t + h(node), cost: t, id: node });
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
            && cost + off < best {
                best = cost + off;
                best_node = node;
            }
        for e in g.neighbors(node) {
            let nc = cost + e.time_s as f64;
            if nc < dist[e.to as usize] {
                dist[e.to as usize] = nc;
                prev[e.to as usize] = node;
                heap.push(St { key: nc + h(e.to), cost: nc, id: e.to });
            }
        }
    }
    if best_node == u32::MAX {
        return None;
    }

    let mut nodes = vec![best_node];
    let mut cur = best_node;
    while prev[cur as usize] != u32::MAX {
        cur = prev[cur as usize];
        nodes.push(cur);
    }
    nodes.reverse();
    Some(SearchOut { time: best, seed_node: nodes[0], target_node: best_node, nodes })
}

// --- turn-aware (edge-based) multi-source / multi-target -------------------

fn turn_search(
    g: &Graph,
    seeds: &[Endpoint],
    targets: &[Endpoint],
    goal: [f64; 2],
    use_heuristic: bool,
) -> Option<SearchOut> {
    let m = g.num_edges();
    let restr = g.restrictions();
    let inv = if use_heuristic { 1.0 / max_speed_mps(g) } else { 0.0 };
    let h = |node: u32| if use_heuristic { haversine(g.coord(node), goal) * inv } else { 0.0 };
    let tgt: HashMap<u32, f64> = targets.iter().map(|&(n, t, _)| (n, t)).collect();

    let mut dist = vec![f64::INFINITY; m];
    let mut pred = vec![u32::MAX; m];
    let mut seed_node_of = HashMap::new();
    let mut heap = BinaryHeap::new();
    // Seed: depart each seed node in every direction (first turn unconstrained).
    for &(node, t, _) in seeds {
        for f in g.out_edges(node) {
            let nc = t + g.edge_time(f) as f64;
            if nc < dist[f] {
                dist[f] = nc;
                pred[f] = u32::MAX;
                seed_node_of.insert(f as u32, node);
                heap.push(St { key: nc + h(g.edge_target(f)), cost: nc, id: f as u32 });
            }
        }
    }

    let mut best = f64::INFINITY;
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
            && cost + off < best {
                best = cost + off;
                best_edge = edge as u32;
            }
        let from_way = g.edge_way(edge);
        for f in g.out_edges(via) {
            if restr.forbids(via, from_way, g.edge_way(f)) {
                continue;
            }
            let nc = cost + g.edge_time(f) as f64;
            if nc < dist[f] {
                dist[f] = nc;
                pred[f] = edge as u32;
                heap.push(St { key: nc + h(g.edge_target(f)), cost: nc, id: f as u32 });
            }
        }
    }
    if best_edge == u32::MAX {
        return None;
    }

    // Rebuild edge chain, then node path.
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
    Some(SearchOut { time: best, seed_node, target_node, nodes })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    #[test]
    fn snapped_route_includes_partial_edges() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        // Origin near middle of segment 0-1 (y=1), dest near middle of 2-3 (y=0).
        let o = idx.snap([0.5, 0.98]).unwrap();
        let d = idx.snap([0.5, 0.02]).unwrap();
        let p = route_snapped(&g, &idx, &o, &d, true, false).unwrap();
        let geom = p.geometry(&g);
        // Geometry starts at the snapped origin and ends at the snapped dest.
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
        let p = route_snapped(&g, &idx, &o, &d, false, false).unwrap();
        // No interior graph nodes — just the two snapped points.
        assert_eq!(p.geometry(&g).len(), 2);
    }

    #[test]
    fn turn_and_node_agree_without_restrictions() {
        let g = square_graph();
        let idx = SpatialIndex::build(&g);
        let o = idx.snap([0.1, 0.99]).unwrap();
        let d = idx.snap([0.9, 0.01]).unwrap();
        let a = route_snapped(&g, &idx, &o, &d, true, false).unwrap();
        let b = route_snapped(&g, &idx, &o, &d, true, true).unwrap();
        assert!((a.time_s - b.time_s).abs() < 1e-9);
    }
}
