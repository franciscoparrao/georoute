//! Contraction Hierarchies (CH) — preprocessing for fast point-to-point queries.
//!
//! CH contracts nodes one by one in order of increasing "importance". When a
//! node `v` is contracted, for every pair of remaining neighbors `u → v → w`
//! that forms a shortest path, a **shortcut** `u → w` (weight `w(u→v)+w(v→w)`,
//! remembering `v` as its midpoint) is inserted — unless a *witness* path
//! `u → … → w` not through `v` is already at least as short. Queries then run a
//! bidirectional Dijkstra that only ever relaxes edges toward higher-level
//! nodes, meeting at the apex of the path; shortcuts are unpacked to recover the
//! original geometry.
//!
//! Scope (v0.2): node-based on a single [`Metric`]. Turn restrictions are **not**
//! modeled by CH — use the turn-aware search ([`crate::algo::route_snapped`])
//! when restrictions matter. Adding a shortcut is always correct (it represents
//! a real path); the witness search only avoids *redundant* shortcuts, so its
//! bounds trade preprocessing quality for speed without affecting correctness.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use serde::{Deserialize, Serialize};

use crate::algo::Metric;
use crate::graph::Graph;

const NONE: u32 = u32::MAX;

/// A contracted hierarchy over a graph for one metric.
#[derive(Serialize, Deserialize)]
pub struct Ch {
    /// Forward up-graph (edges to strictly higher level), CSR.
    fwd: Csr,
    /// Backward up-graph (in-edges from strictly higher level), CSR.
    bwd: Csr,
    /// Every edge `(u,w) → (weight, midpoint)` for shortcut unpacking.
    edges: HashMap<(u32, u32), (f64, u32)>,
    shortcuts: usize,
}

/// Compressed adjacency: `off`, then parallel `to/weight/mid`.
#[derive(Serialize, Deserialize)]
struct Csr {
    off: Vec<u32>,
    to: Vec<u32>,
    w: Vec<f64>,
    mid: Vec<u32>,
}

impl Csr {
    fn range(&self, node: u32) -> std::ops::Range<usize> {
        self.off[node as usize] as usize..self.off[node as usize + 1] as usize
    }
}

/// Reusable query buffers, so repeated queries avoid reallocating O(n) arrays.
pub struct ChScratch {
    df: Vec<f64>,
    db: Vec<f64>,
    sf: Vec<u32>, // stamp: df[x] valid iff sf[x] == qid
    sb: Vec<u32>,
    pf: Vec<(u32, u32)>, // forward predecessor (parent, mid)
    pb: Vec<(u32, u32)>, // backward predecessor (child, mid)
    qid: u32,
}

impl ChScratch {
    pub fn new(n: usize) -> ChScratch {
        ChScratch {
            df: vec![f64::INFINITY; n],
            db: vec![f64::INFINITY; n],
            sf: vec![0; n],
            sb: vec![0; n],
            pf: vec![(NONE, NONE); n],
            pb: vec![(NONE, NONE); n],
            qid: 0,
        }
    }
}

impl Ch {
    pub fn num_shortcuts(&self) -> usize {
        self.shortcuts
    }

    /// Serialize to a binary blob (bincode).
    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        bincode::serialize(self)
    }

    /// Deserialize from a blob produced by [`Ch::to_bytes`].
    pub fn from_bytes(bytes: &[u8]) -> Result<Ch, bincode::Error> {
        bincode::deserialize(bytes)
    }

    /// Build a contraction hierarchy from `g` under `metric`.
    pub fn build(g: &Graph, metric: Metric) -> Ch {
        let n = g.num_nodes();
        // Dynamic adjacency: out[u] and inc[w], deduplicated to min weight.
        let mut out: Vec<Vec<(u32, f64, u32)>> = vec![Vec::new(); n];
        let mut inc: Vec<Vec<(u32, f64, u32)>> = vec![Vec::new(); n];
        let mut edges: HashMap<(u32, u32), (f64, u32)> = HashMap::new();
        for u in 0..n as u32 {
            for e in g.neighbors(u) {
                let w = metric.weight(e.time_s, e.length_m);
                add_edge(&mut out, &mut inc, &mut edges, u, e.to, w, NONE);
            }
        }

        let mut contracted = vec![false; n];
        let mut level = vec![0u32; n];
        let mut contracted_neighbors = vec![0u32; n];
        let mut scratch = WitnessScratch::new(n);

        // Initial priorities (edge difference) in a lazy min-heap.
        let mut heap: BinaryHeap<Reverse<(i64, u32)>> = BinaryHeap::new();
        for v in 0..n as u32 {
            let p = priority(v, &out, &inc, &contracted, contracted_neighbors[v as usize], &mut scratch);
            heap.push(Reverse((p, v)));
        }

        let mut order = 0u32;
        let mut shortcuts = 0usize;
        while let Some(Reverse((p, v))) = heap.pop() {
            if contracted[v as usize] {
                continue;
            }
            // Lazy update: recompute, and if it got worse than the next best,
            // defer this node instead of contracting it now.
            let np = priority(v, &out, &inc, &contracted, contracted_neighbors[v as usize], &mut scratch);
            if let Some(&Reverse((top, _))) = heap.peek()
                && np > top {
                    heap.push(Reverse((np, v)));
                    continue;
                }
            let _ = p;

            // Contract v: materialize the necessary shortcuts.
            shortcuts += contract(v, &mut out, &mut inc, &mut edges, &contracted, &mut scratch);
            contracted[v as usize] = true;
            level[v as usize] = order;
            order += 1;
            for &(nb, _, _) in out[v as usize].iter().chain(inc[v as usize].iter()) {
                if !contracted[nb as usize] {
                    contracted_neighbors[nb as usize] += 1;
                    let pp = priority(nb, &out, &inc, &contracted, contracted_neighbors[nb as usize], &mut scratch);
                    heap.push(Reverse((pp, nb)));
                }
            }
        }

        // Build the forward/backward up-graphs from the final edge set.
        let (fwd, bwd) = build_up_graphs(n, &edges, &level);
        Ch { fwd, bwd, edges, shortcuts }
    }

    /// Shortest weight and node path from `src` to `dst`, or `None` if
    /// unreachable. `scratch` must have been created with the same node count.
    pub fn query(&self, scratch: &mut ChScratch, src: u32, dst: u32) -> Option<(f64, Vec<u32>)> {
        if src == dst {
            return Some((0.0, vec![src]));
        }
        scratch.qid += 1;
        let qid = scratch.qid;
        let (df, db, sf, sb) = (&mut scratch.df, &mut scratch.db, &mut scratch.sf, &mut scratch.sb);
        let (pf, pb) = (&mut scratch.pf, &mut scratch.pb);

        let mut fq: BinaryHeap<Reverse<(OrdF, u32)>> = BinaryHeap::new();
        let mut bq: BinaryHeap<Reverse<(OrdF, u32)>> = BinaryHeap::new();
        df[src as usize] = 0.0;
        sf[src as usize] = qid;
        pf[src as usize] = (NONE, NONE);
        db[dst as usize] = 0.0;
        sb[dst as usize] = qid;
        pb[dst as usize] = (NONE, NONE);
        fq.push(Reverse((OrdF(0.0), src)));
        bq.push(Reverse((OrdF(0.0), dst)));

        let mut best = f64::INFINITY;
        let mut meet = NONE;

        while !fq.is_empty() || !bq.is_empty() {
            // Advance whichever frontier is cheaper; stop a side once it can no
            // longer improve `best`.
            let f_top = fq.peek().map(|Reverse((OrdF(d), _))| *d).unwrap_or(f64::INFINITY);
            let b_top = bq.peek().map(|Reverse((OrdF(d), _))| *d).unwrap_or(f64::INFINITY);
            if f_top >= best && b_top >= best {
                break;
            }
            let forward = f_top <= b_top;
            if forward {
                let Reverse((OrdF(d), u)) = fq.pop().unwrap();
                if sf[u as usize] != qid || d > df[u as usize] {
                    continue;
                }
                if sb[u as usize] == qid && d + db[u as usize] < best {
                    best = d + db[u as usize];
                    meet = u;
                }
                for e in self.fwd.range(u) {
                    let w = self.fwd.to[e];
                    let nd = d + self.fwd.w[e];
                    if sf[w as usize] != qid || nd < df[w as usize] {
                        df[w as usize] = nd;
                        sf[w as usize] = qid;
                        pf[w as usize] = (u, self.fwd.mid[e]);
                        fq.push(Reverse((OrdF(nd), w)));
                    }
                }
            } else {
                let Reverse((OrdF(d), u)) = bq.pop().unwrap();
                if sb[u as usize] != qid || d > db[u as usize] {
                    continue;
                }
                if sf[u as usize] == qid && d + df[u as usize] < best {
                    best = d + df[u as usize];
                    meet = u;
                }
                for e in self.bwd.range(u) {
                    let a = self.bwd.to[e]; // higher-level endpoint, edge a→u
                    let nd = d + self.bwd.w[e];
                    if sb[a as usize] != qid || nd < db[a as usize] {
                        db[a as usize] = nd;
                        sb[a as usize] = qid;
                        pb[a as usize] = (u, self.bwd.mid[e]);
                        bq.push(Reverse((OrdF(nd), a)));
                    }
                }
            }
        }

        if meet == NONE {
            return None;
        }
        Some((best, self.reconstruct(scratch, src, dst, meet)))
    }

    /// Rebuild the original node path from the predecessor arrays at `meet`.
    fn reconstruct(&self, s: &ChScratch, src: u32, dst: u32, meet: u32) -> Vec<u32> {
        // Forward shortcut-edges s → meet (collected reversed).
        let mut fwd_edges = Vec::new();
        let mut x = meet;
        while x != src {
            let (p, mid) = s.pf[x as usize];
            fwd_edges.push((p, x, mid));
            x = p;
        }
        fwd_edges.reverse();

        // Backward shortcut-edges meet → dst (already in forward order).
        let mut bwd_edges = Vec::new();
        let mut x = meet;
        while x != dst {
            let (nx, mid) = s.pb[x as usize];
            bwd_edges.push((x, nx, mid));
            x = nx;
        }

        let mut nodes = vec![src];
        for &(u, w, mid) in fwd_edges.iter().chain(bwd_edges.iter()) {
            self.unpack(u, w, mid, &mut nodes);
        }
        nodes
    }

    /// Expand a (possibly shortcut) edge `u→w` into original nodes, appending
    /// everything after `u`.
    fn unpack(&self, u: u32, w: u32, mid: u32, out: &mut Vec<u32>) {
        if mid == NONE {
            out.push(w);
            return;
        }
        let m1 = self.edges.get(&(u, mid)).map(|e| e.1).unwrap_or(NONE);
        self.unpack(u, mid, m1, out);
        let m2 = self.edges.get(&(mid, w)).map(|e| e.1).unwrap_or(NONE);
        self.unpack(mid, w, m2, out);
    }
}

// --- build helpers ---------------------------------------------------------

/// Insert or relax a directed edge in both adjacency lists and the edge map.
fn add_edge(
    out: &mut [Vec<(u32, f64, u32)>],
    inc: &mut [Vec<(u32, f64, u32)>],
    edges: &mut HashMap<(u32, u32), (f64, u32)>,
    u: u32,
    w: u32,
    weight: f64,
    mid: u32,
) {
    if u == w {
        return;
    }
    match edges.get_mut(&(u, w)) {
        Some(slot) if slot.0 <= weight => {}
        Some(slot) => {
            *slot = (weight, mid);
            relax_adj(&mut out[u as usize], w, weight, mid);
            relax_adj(&mut inc[w as usize], u, weight, mid);
        }
        None => {
            edges.insert((u, w), (weight, mid));
            out[u as usize].push((w, weight, mid));
            inc[w as usize].push((u, weight, mid));
        }
    }
}

fn relax_adj(adj: &mut [(u32, f64, u32)], other: u32, weight: f64, mid: u32) {
    if let Some(slot) = adj.iter_mut().find(|e| e.0 == other)
        && weight < slot.1 {
            slot.1 = weight;
            slot.2 = mid;
        }
}

/// Local witness Dijkstra over the non-contracted graph, from `source`, never
/// visiting `avoid`. Bounded by `max_dist` and `SETTLE_LIMIT`. Results are read
/// back through `scratch` (stamped).
struct WitnessScratch {
    dist: Vec<f64>,
    stamp: Vec<u32>,
    qid: u32,
}
impl WitnessScratch {
    fn new(n: usize) -> WitnessScratch {
        WitnessScratch { dist: vec![f64::INFINITY; n], stamp: vec![0; n], qid: 0 }
    }
    #[inline]
    fn get(&self, x: u32) -> f64 {
        if self.stamp[x as usize] == self.qid {
            self.dist[x as usize]
        } else {
            f64::INFINITY
        }
    }
}

const SETTLE_LIMIT: usize = 300;

fn witness(
    out: &[Vec<(u32, f64, u32)>],
    contracted: &[bool],
    source: u32,
    avoid: u32,
    max_dist: f64,
    sc: &mut WitnessScratch,
) {
    sc.qid += 1;
    let qid = sc.qid;
    sc.dist[source as usize] = 0.0;
    sc.stamp[source as usize] = qid;
    let mut heap: BinaryHeap<Reverse<(OrdF, u32)>> = BinaryHeap::new();
    heap.push(Reverse((OrdF(0.0), source)));
    let mut settled = 0;
    while let Some(Reverse((OrdF(d), u))) = heap.pop() {
        if d > sc.get(u) || d > max_dist {
            continue;
        }
        settled += 1;
        if settled > SETTLE_LIMIT {
            break;
        }
        for &(w, weight, _) in &out[u as usize] {
            if contracted[w as usize] || w == avoid {
                continue;
            }
            let nd = d + weight;
            if nd <= max_dist && (sc.stamp[w as usize] != qid || nd < sc.dist[w as usize]) {
                sc.dist[w as usize] = nd;
                sc.stamp[w as usize] = qid;
                heap.push(Reverse((OrdF(nd), w)));
            }
        }
    }
}

/// Count the shortcuts contracting `v` would add (no mutation).
fn priority(
    v: u32,
    out: &[Vec<(u32, f64, u32)>],
    inc: &[Vec<(u32, f64, u32)>],
    contracted: &[bool],
    contracted_nbrs: u32,
    sc: &mut WitnessScratch,
) -> i64 {
    let mut shortcuts = 0i64;
    let in_nb: Vec<(u32, f64)> =
        inc[v as usize].iter().filter(|e| !contracted[e.0 as usize]).map(|e| (e.0, e.1)).collect();
    let out_nb: Vec<(u32, f64)> =
        out[v as usize].iter().filter(|e| !contracted[e.0 as usize]).map(|e| (e.0, e.1)).collect();
    for &(u, wu) in &in_nb {
        let max_needed = out_nb
            .iter()
            .filter(|(w, _)| *w != u)
            .map(|(_, ww)| wu + ww)
            .fold(0.0_f64, f64::max);
        if max_needed == 0.0 {
            continue;
        }
        witness(out, contracted, u, v, max_needed, sc);
        for &(w, ww) in &out_nb {
            if w == u {
                continue;
            }
            if sc.get(w) > wu + ww {
                shortcuts += 1;
            }
        }
    }
    let removed = (in_nb.len() + out_nb.len()) as i64;
    shortcuts - removed + contracted_nbrs as i64
}

/// Materialize the shortcuts for contracting `v`; returns how many were added.
fn contract(
    v: u32,
    out: &mut [Vec<(u32, f64, u32)>],
    inc: &mut [Vec<(u32, f64, u32)>],
    edges: &mut HashMap<(u32, u32), (f64, u32)>,
    contracted: &[bool],
    sc: &mut WitnessScratch,
) -> usize {
    let in_nb: Vec<(u32, f64)> =
        inc[v as usize].iter().filter(|e| !contracted[e.0 as usize]).map(|e| (e.0, e.1)).collect();
    let out_nb: Vec<(u32, f64)> =
        out[v as usize].iter().filter(|e| !contracted[e.0 as usize]).map(|e| (e.0, e.1)).collect();
    let mut added = 0;
    for &(u, wu) in &in_nb {
        let max_needed = out_nb
            .iter()
            .filter(|(w, _)| *w != u)
            .map(|(_, ww)| wu + ww)
            .fold(0.0_f64, f64::max);
        if max_needed == 0.0 {
            continue;
        }
        witness(out, contracted, u, v, max_needed, sc);
        for &(w, ww) in &out_nb {
            if w == u {
                continue;
            }
            let needed = wu + ww;
            if sc.get(w) > needed {
                add_edge(out, inc, edges, u, w, needed, v);
                added += 1;
            }
        }
    }
    added
}

/// Partition the final edge set into forward/backward up-graphs by level.
fn build_up_graphs(
    n: usize,
    edges: &HashMap<(u32, u32), (f64, u32)>,
    level: &[u32],
) -> (Csr, Csr) {
    let mut f_cnt = vec![0u32; n + 1];
    let mut b_cnt = vec![0u32; n + 1];
    for &(u, w) in edges.keys() {
        if level[u as usize] < level[w as usize] {
            f_cnt[u as usize + 1] += 1;
        } else {
            b_cnt[w as usize + 1] += 1; // in-edge a→w from higher a, key by w
        }
    }
    for i in 0..n {
        f_cnt[i + 1] += f_cnt[i];
        b_cnt[i + 1] += b_cnt[i];
    }
    let (fm, bm) = (f_cnt[n] as usize, b_cnt[n] as usize);
    let mut fwd = Csr { off: f_cnt.clone(), to: vec![0; fm], w: vec![0.0; fm], mid: vec![NONE; fm] };
    let mut bwd = Csr { off: b_cnt.clone(), to: vec![0; bm], w: vec![0.0; bm], mid: vec![NONE; bm] };
    let mut fc = f_cnt;
    let mut bc = b_cnt;
    for (&(u, w), &(weight, mid)) in edges {
        if level[u as usize] < level[w as usize] {
            let s = fc[u as usize] as usize;
            fwd.to[s] = w;
            fwd.w[s] = weight;
            fwd.mid[s] = mid;
            fc[u as usize] += 1;
        } else {
            let s = bc[w as usize] as usize;
            bwd.to[s] = u; // store the higher-level endpoint
            bwd.w[s] = weight;
            bwd.mid[s] = mid;
            bc[w as usize] += 1;
        }
    }
    (fwd, bwd)
}

/// Total-ordered f64 wrapper for the heaps (weights are finite and ≥ 0).
#[derive(Copy, Clone, PartialEq)]
struct OrdF(f64);
impl Eq for OrdF {}
impl PartialOrd for OrdF {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for OrdF {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.0.partial_cmp(&o.0).unwrap_or(std::cmp::Ordering::Equal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::algo::dijkstra_path;
    use crate::graph::{Graph, RawEdge};

    /// Build a random-ish connected directed graph for differential testing.
    fn random_graph(n: u32, seed: u64) -> Graph {
        let coords: Vec<[f64; 2]> = (0..n)
            .map(|i| [(i as f64 * 0.013).sin(), (i as f64 * 0.017).cos()])
            .collect();
        let osm_ids: Vec<i64> = (0..n as i64).collect();
        let mut edges = Vec::new();
        // ring to guarantee connectivity
        for i in 0..n {
            let j = (i + 1) % n;
            let w = 1.0 + ((i as u64 ^ seed) % 7) as f32;
            edges.push(RawEdge { from: i, to: j, time_s: w, length_m: w, way: 0 });
            edges.push(RawEdge { from: j, to: i, time_s: w, length_m: w, way: 0 });
        }
        // extra chords
        let mut x = seed;
        for _ in 0..n * 3 {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let a = (x >> 33) as u32 % n;
            x = x.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let b = (x >> 33) as u32 % n;
            if a == b {
                continue;
            }
            let w = 1.0 + ((x >> 20) % 9) as f32;
            edges.push(RawEdge { from: a, to: b, time_s: w, length_m: w, way: 0 });
        }
        Graph::from_edges(coords, osm_ids, edges, "rng".into())
    }

    #[test]
    fn ch_matches_dijkstra_on_random_graphs() {
        for seed in 0..8u64 {
            let n = 40 + (seed as u32) * 7;
            let g = random_graph(n, seed);
            let ch = Ch::build(&g, Metric::Time);
            let mut sc = ChScratch::new(g.num_nodes());
            for s in 0..n {
                for t in 0..n {
                    let dij = dijkstra_path(&g, s, t).map(|p| p.time_s);
                    let chr = ch.query(&mut sc, s, t).map(|(w, _)| w);
                    match (dij, chr) {
                        (None, None) => {}
                        (Some(a), Some(b)) => assert!(
                            (a - b).abs() < 1e-6,
                            "seed {seed} {s}->{t}: dijkstra {a} vs ch {b}"
                        ),
                        (a, b) => panic!("seed {seed} {s}->{t}: reachability mismatch {a:?} {b:?}"),
                    }
                }
            }
        }
    }

    #[test]
    fn ch_unpacks_a_valid_node_path() {
        let g = random_graph(60, 99);
        let ch = Ch::build(&g, Metric::Time);
        let mut sc = ChScratch::new(g.num_nodes());
        let (w, nodes) = ch.query(&mut sc, 0, 30).unwrap();
        // Endpoints correct and consecutive nodes are connected by real edges
        // whose weights sum to the reported distance.
        assert_eq!(*nodes.first().unwrap(), 0);
        assert_eq!(*nodes.last().unwrap(), 30);
        let mut sum = 0.0;
        for pair in nodes.windows(2) {
            let e = g.neighbors(pair[0]).find(|e| e.to == pair[1]).expect("edge exists");
            sum += e.time_s as f64;
        }
        assert!((sum - w).abs() < 1e-6, "path sum {sum} vs reported {w}");
    }
}
