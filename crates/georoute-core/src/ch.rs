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
    /// Metric this hierarchy was built (and must be queried) under.
    #[serde(default)]
    metric: Metric,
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

    /// Metric this hierarchy was built under; queries implicitly use it.
    pub fn metric(&self) -> Metric {
        self.metric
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
            let p = priority(
                v,
                &out,
                &inc,
                &contracted,
                contracted_neighbors[v as usize],
                &mut scratch,
            );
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
            let np = priority(
                v,
                &out,
                &inc,
                &contracted,
                contracted_neighbors[v as usize],
                &mut scratch,
            );
            if let Some(&Reverse((top, _))) = heap.peek()
                && np > top
            {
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
                    let pp = priority(
                        nb,
                        &out,
                        &inc,
                        &contracted,
                        contracted_neighbors[nb as usize],
                        &mut scratch,
                    );
                    heap.push(Reverse((pp, nb)));
                }
            }
        }

        // Build the forward/backward up-graphs from the final edge set.
        let (fwd, bwd) = build_up_graphs(n, &edges, &level);
        Ch {
            fwd,
            bwd,
            edges,
            shortcuts,
            metric,
        }
    }

    /// Shortest weight and node path from `src` to `dst`, or `None` if
    /// unreachable. `scratch` must have been created with the same node count.
    pub fn query(&self, scratch: &mut ChScratch, src: u32, dst: u32) -> Option<(f64, Vec<u32>)> {
        if src == dst {
            return Some((0.0, vec![src]));
        }
        self.query_multi(scratch, &[(src, 0.0)], &[(dst, 0.0)])
    }

    /// Shortest weight and node path from any of `srcs` to any of `dsts`,
    /// each seeded with its own initial offset cost — the CH equivalent of
    /// [`crate::algo::one_to_all_multi`]'s multi-source search. Lets a
    /// segment-snapped query seed both endpoints of the origin/destination
    /// segment with their partial walk/drive cost in, exactly like
    /// [`crate::algo::route_snapped`], instead of rounding to the single
    /// nearest vertex at zero cost. `scratch` must have been created with the
    /// same node count.
    pub fn query_multi(
        &self,
        scratch: &mut ChScratch,
        srcs: &[(u32, f64)],
        dsts: &[(u32, f64)],
    ) -> Option<(f64, Vec<u32>)> {
        scratch.qid += 1;
        let qid = scratch.qid;
        let (df, db, sf, sb) = (
            &mut scratch.df,
            &mut scratch.db,
            &mut scratch.sf,
            &mut scratch.sb,
        );
        let (pf, pb) = (&mut scratch.pf, &mut scratch.pb);

        let mut fq: BinaryHeap<Reverse<(OrdF, u32)>> = BinaryHeap::new();
        let mut bq: BinaryHeap<Reverse<(OrdF, u32)>> = BinaryHeap::new();
        for &(s, off) in srcs {
            if sf[s as usize] != qid || off < df[s as usize] {
                df[s as usize] = off;
                sf[s as usize] = qid;
                pf[s as usize] = (NONE, NONE);
                fq.push(Reverse((OrdF(off), s)));
            }
        }
        for &(d, off) in dsts {
            if sb[d as usize] != qid || off < db[d as usize] {
                db[d as usize] = off;
                sb[d as usize] = qid;
                pb[d as usize] = (NONE, NONE);
                bq.push(Reverse((OrdF(off), d)));
            }
        }

        let mut best = f64::INFINITY;
        let mut meet = NONE;

        while !fq.is_empty() || !bq.is_empty() {
            // Advance whichever frontier is cheaper; stop a side once it can no
            // longer improve `best`.
            let f_top = fq
                .peek()
                .map(|Reverse((OrdF(d), _))| *d)
                .unwrap_or(f64::INFINITY);
            let b_top = bq
                .peek()
                .map(|Reverse((OrdF(d), _))| *d)
                .unwrap_or(f64::INFINITY);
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
        Some((best, self.reconstruct(scratch, meet)))
    }

    /// Rebuild the original node path from the predecessor arrays at `meet`,
    /// walking each side back to whichever seed it actually started from
    /// (identified by the `(NONE, NONE)` sentinel `query_multi` plants at
    /// every seed — real predecessors are always valid node ids).
    fn reconstruct(&self, s: &ChScratch, meet: u32) -> Vec<u32> {
        // Forward shortcut-edges src → meet (collected reversed).
        let mut fwd_edges = Vec::new();
        let mut x = meet;
        while s.pf[x as usize].0 != NONE {
            let (p, mid) = s.pf[x as usize];
            fwd_edges.push((p, x, mid));
            x = p;
        }
        let src = x;
        fwd_edges.reverse();

        // Backward shortcut-edges meet → dst (already in forward order).
        let mut bwd_edges = Vec::new();
        let mut x = meet;
        while s.pb[x as usize].0 != NONE {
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
        && weight < slot.1
    {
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
        WitnessScratch {
            dist: vec![f64::INFINITY; n],
            stamp: vec![0; n],
            qid: 0,
        }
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
    let in_nb: Vec<(u32, f64)> = inc[v as usize]
        .iter()
        .filter(|e| !contracted[e.0 as usize])
        .map(|e| (e.0, e.1))
        .collect();
    let out_nb: Vec<(u32, f64)> = out[v as usize]
        .iter()
        .filter(|e| !contracted[e.0 as usize])
        .map(|e| (e.0, e.1))
        .collect();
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
    let in_nb: Vec<(u32, f64)> = inc[v as usize]
        .iter()
        .filter(|e| !contracted[e.0 as usize])
        .map(|e| (e.0, e.1))
        .collect();
    let out_nb: Vec<(u32, f64)> = out[v as usize]
        .iter()
        .filter(|e| !contracted[e.0 as usize])
        .map(|e| (e.0, e.1))
        .collect();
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
fn build_up_graphs(n: usize, edges: &HashMap<(u32, u32), (f64, u32)>, level: &[u32]) -> (Csr, Csr) {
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
    let mut fwd = Csr {
        off: f_cnt.clone(),
        to: vec![0; fm],
        w: vec![0.0; fm],
        mid: vec![NONE; fm],
    };
    let mut bwd = Csr {
        off: b_cnt.clone(),
        to: vec![0; bm],
        w: vec![0.0; bm],
        mid: vec![NONE; bm],
    };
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
        self.0
            .partial_cmp(&o.0)
            .unwrap_or(std::cmp::Ordering::Equal)
    }
}

// --- turn-aware (edge-based) CH --------------------------------------------

use crate::algo::Path;
use crate::graph::RawEdge;
use crate::index::{Snap, SpatialIndex};

/// Best candidate during a turn-aware snapped query:
/// `(metric_cost, expanded_node_path, (dep_time, dep_len), (arr_time, arr_len))`.
type BestRoute = (f64, Vec<u32>, (f64, f64), (f64, f64));

/// Turn-aware contraction hierarchy.
///
/// Built over the **edge-expanded** graph: each directed edge of the original
/// graph becomes a node, and a transition `e=(u→v) → f=(v→w)` exists iff the
/// turn `way(e) → v → way(f)` is permitted. A standard node-based [`Ch`] over
/// that expanded graph therefore encodes turn restrictions exactly, at the cost
/// of a larger graph (|V'| = |E|). Queries snap to the original road segments
/// and try each (departure-edge, arrival-edge) combination, attaching partial
/// edge costs just like [`crate::algo::route_snapped`].
#[derive(Serialize, Deserialize)]
pub struct TurnCh {
    ch: Ch,
    metric: Metric,
}

impl TurnCh {
    pub fn num_shortcuts(&self) -> usize {
        self.ch.num_shortcuts()
    }

    /// Metric this hierarchy was built under; queries implicitly use it.
    pub fn metric(&self) -> Metric {
        self.metric
    }

    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        bincode::serialize(self)
    }
    pub fn from_bytes(bytes: &[u8]) -> Result<TurnCh, bincode::Error> {
        bincode::deserialize(bytes)
    }

    /// Build a turn-aware CH from `g` under `metric`.
    pub fn build(g: &Graph, metric: Metric) -> TurnCh {
        let e_count = g.num_edges();
        let restr = g.restrictions();
        // Expanded graph: node = original edge id; edge = permitted turn.
        let mut raw: Vec<RawEdge> = Vec::with_capacity(e_count * 2);
        for e in 0..e_count {
            let v = g.edge_target(e);
            let we = g.edge_way(e);
            let src = g.edge_source(e);
            for f in g.out_edges(v) {
                let wf = g.edge_way(f);
                let is_reversal = we == wf && g.edge_target(f) == src;
                if restr.forbids(v, we, wf, is_reversal) {
                    continue;
                }
                let w = metric.weight(g.edge_time(f), g.edge_length(f)) as f32;
                raw.push(RawEdge::new(e as u32, f as u32, w, w, 0));
            }
        }
        let coords: Vec<[f64; 2]> = (0..e_count).map(|e| g.coord(g.edge_target(e))).collect();
        let osm_ids: Vec<i64> = (0..e_count as i64).collect();
        let expanded = Graph::from_edges(coords, osm_ids, raw, "expanded".into());
        let ch = Ch::build(&expanded, Metric::Time); // weights already baked in
        TurnCh { ch, metric }
    }

    /// Snapped turn-aware route between two projected points, or `None`.
    pub fn route(
        &self,
        g: &Graph,
        idx: &SpatialIndex,
        scratch: &mut ChScratch,
        origin: &Snap,
        dest: &Snap,
    ) -> Option<Path> {
        let m = self.metric;
        let cost = |e: usize| m.weight(g.edge_time(e), g.edge_length(e));

        // Same segment: travel directly along it (no junctions in between).
        if origin.seg == dest.seg {
            let s = idx.segment(origin.seg);
            let dt = dest.t - origin.t;
            let (time, len) = if dt >= 0.0 && s.fwd.is_some() {
                (dt * s.fwd_time as f64, dt * s.fwd_len_m as f64)
            } else if dt < 0.0 && s.rev.is_some() {
                (-dt * s.rev_time as f64, -dt * s.rev_len_m as f64)
            } else {
                return None;
            };
            return Some(Path {
                time_s: time,
                length_m: len,
                nodes: vec![],
                geom: vec![origin.point, dest.point],
            });
        }

        // Departure edges (original) with partial cost out of the origin.
        let so = idx.segment(origin.seg);
        let mut deps: Vec<(u32, f64, f64, f64)> = Vec::new(); // (edge, metric, time, len)
        if let Some(e) = so.fwd {
            let f = 1.0 - origin.t;
            deps.push((
                e,
                f * cost(e as usize),
                f * so.fwd_time as f64,
                f * so.fwd_len_m as f64,
            ));
        }
        if let Some(e) = so.rev {
            let f = origin.t;
            deps.push((
                e,
                f * cost(e as usize),
                f * so.rev_time as f64,
                f * so.rev_len_m as f64,
            ));
        }
        // Arrival edges (original) with partial cost in to the destination.
        let sd = idx.segment(dest.seg);
        let mut arrs: Vec<(u32, f64, f64, f64)> = Vec::new();
        if let Some(e) = sd.fwd {
            let f = dest.t;
            arrs.push((
                e,
                f * cost(e as usize),
                f * sd.fwd_time as f64,
                f * sd.fwd_len_m as f64,
            ));
        }
        if let Some(e) = sd.rev {
            let f = 1.0 - dest.t;
            arrs.push((
                e,
                f * cost(e as usize),
                f * sd.rev_time as f64,
                f * sd.rev_len_m as f64,
            ));
        }

        // (metric, expanded_nodes, dep(time,len), arr(time,len))
        let mut best: Option<BestRoute> = None;
        for &(eo, dep_m, dep_t, dep_l) in &deps {
            for &(ed, arr_m, arr_t, arr_l) in &arrs {
                let Some((w, nodes)) = self.ch.query(scratch, eo, ed) else {
                    continue;
                };
                // `w` includes the full cost of the arrival edge `ed`; the
                // interior cost is `w − cost(ed)`.
                let total = dep_m + (w - cost(ed as usize)) + arr_m;
                if best.as_ref().is_none_or(|b| total < b.0) {
                    best = Some((total, nodes, (dep_t, dep_l), (arr_t, arr_l)));
                }
            }
        }

        let (_total, expanded_nodes, (dep_t, dep_l), (arr_t, arr_l)) = best?;
        // expanded_nodes = [e_o, e_1, ..., e_d]: original edge ids actually
        // traversed by the search (a node in the expanded/edge-based graph
        // *is* an original edge). Map to interior original nodes (targets of
        // all but the last expanded node) for geometry, then sum e_1..=e_d-1
        // directly by edge id for time/length — not by re-deriving the edge
        // from node adjacency, which picks the wrong one when two nodes are
        // joined by more than one directed edge (parallel OSM ways).
        let mut time = dep_t + arr_t;
        let mut length = dep_l + arr_l;
        let interior: Vec<u32> = if expanded_nodes.len() <= 1 {
            Vec::new()
        } else {
            expanded_nodes[..expanded_nodes.len() - 1]
                .iter()
                .map(|&e| g.edge_target(e as usize))
                .collect()
        };
        if expanded_nodes.len() > 2 {
            for &e in &expanded_nodes[1..expanded_nodes.len() - 1] {
                time += g.edge_time(e as usize) as f64;
                length += g.edge_length(e as usize) as f64;
            }
        }
        let mut geom = Vec::with_capacity(interior.len() + 2);
        geom.push(origin.point);
        geom.extend(g.path_geometry(&interior));
        geom.push(dest.point);
        Some(Path {
            time_s: time,
            length_m: length,
            nodes: interior,
            geom,
        })
    }
}

/// Either CH flavor, for a single serialized `.chg` file.
#[derive(Serialize, Deserialize)]
pub enum StoredCh {
    Node(Ch),
    Turn(TurnCh),
}

/// 4-byte magic header for [`StoredCh::to_bytes`] (`"CHG" + format version 2`,
/// bumped from `CHG1` when `TurnCh` dropped its unused `edge_src` field).
const CH_MAGIC: &[u8; 4] = b"CHG2";

/// Errors deserializing a [`StoredCh`] from bytes.
#[derive(Debug, thiserror::Error)]
pub enum ChDecodeError {
    #[error(
        "not a georoute CH file: expected magic b\"CHG2\", found {0:?} (wrong file, a graph \
         handed to --ch, or built with an incompatible georoute version)"
    )]
    BadMagic([u8; 4]),
    #[error("corrupt CH file: {0}")]
    Bincode(#[from] bincode::Error),
}

impl StoredCh {
    /// Serialize to a compact binary blob (bincode), prefixed with a 4-byte
    /// magic header identifying the format and its version.
    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        let mut out = CH_MAGIC.to_vec();
        bincode::serialize_into(&mut out, self)?;
        Ok(out)
    }

    /// Deserialize from a binary blob produced by [`StoredCh::to_bytes`].
    /// Rejects files missing the `CHG2` magic header with a clear error
    /// instead of bincode's opaque decode failure.
    pub fn from_bytes(bytes: &[u8]) -> Result<StoredCh, ChDecodeError> {
        let body = bytes.strip_prefix(CH_MAGIC).ok_or_else(|| {
            let mut got = [0u8; 4];
            let n = bytes.len().min(4);
            got[..n].copy_from_slice(&bytes[..n]);
            ChDecodeError::BadMagic(got)
        })?;
        Ok(bincode::deserialize(body)?)
    }

    /// Metric this hierarchy was built under; queries implicitly use it.
    pub fn metric(&self) -> Metric {
        match self {
            StoredCh::Node(ch) => ch.metric(),
            StoredCh::Turn(tch) => tch.metric(),
        }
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
            edges.push(RawEdge::new(i, j, w, w, 0));
            edges.push(RawEdge::new(j, i, w, w, 0));
        }
        // extra chords
        let mut x = seed;
        for _ in 0..n * 3 {
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let a = (x >> 33) as u32 % n;
            x = x
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let b = (x >> 33) as u32 % n;
            if a == b {
                continue;
            }
            let w = 1.0 + ((x >> 20) % 9) as f32;
            edges.push(RawEdge::new(a, b, w, w, 0));
        }
        Graph::from_edges(coords, osm_ids, edges, "rng".into())
    }

    use crate::algo::route_snapped;
    use crate::index::SpatialIndex;
    use crate::restriction::TurnRestrictions;

    /// A 3×3 grid of bidirectional roads, optionally with a turn restriction,
    /// for validating the turn-aware CH against the reference turn-aware search.
    fn grid3(restr: TurnRestrictions) -> Graph {
        let mut coords = Vec::new();
        let mut osm_ids = Vec::new();
        for y in 0..3 {
            for x in 0..3 {
                coords.push([x as f64, y as f64]);
                osm_ids.push((y * 3 + x) as i64);
            }
        }
        let id = |x: i32, y: i32| (y * 3 + x) as u32;
        let mut edges = Vec::new();
        let mut way = 0u32;
        let road = |a: u32, b: u32, w: &mut u32, edges: &mut Vec<RawEdge>| {
            edges.push(RawEdge::new(a, b, 1.0, 10.0, *w));
            edges.push(RawEdge::new(b, a, 1.0, 10.0, *w));
            *w += 1;
        };
        for y in 0..3 {
            for x in 0..3 {
                if x + 1 < 3 {
                    road(id(x, y), id(x + 1, y), &mut way, &mut edges);
                }
                if y + 1 < 3 {
                    road(id(x, y), id(x, y + 1), &mut way, &mut edges);
                }
            }
        }
        Graph::from_edges_with(coords, osm_ids, edges, restr, "grid".into())
    }

    #[test]
    fn turn_ch_matches_reference_turn_aware_search() {
        // Forbid a turn at the center node to exercise restriction handling.
        let mut r = TurnRestrictions::default();
        r.add_no(4, 0, 0); // arbitrary (via=center); harmless if no such ways meet
        for restr in [TurnRestrictions::default(), r] {
            let g = grid3(restr);
            let idx = SpatialIndex::build(&g);
            let tch = TurnCh::build(&g, Metric::Time);
            let mut sc = ChScratch::new(g.num_edges());
            // Snap a grid of query points and compare to the reference search.
            let pts = [[0.2, 0.0], [2.0, 0.3], [0.0, 1.7], [1.5, 2.0], [2.0, 2.0]];
            for &o in &pts {
                for &d in &pts {
                    let (so, sd) = (idx.snap(o).unwrap(), idx.snap(d).unwrap());
                    let reference = route_snapped(&g, &idx, &so, &sd, false, true, Metric::Time);
                    let viach = tch.route(&g, &idx, &mut sc, &so, &sd);
                    match (reference, viach) {
                        (None, None) => {}
                        (Some(a), Some(b)) => assert!(
                            (a.time_s - b.time_s).abs() < 1e-6,
                            "{o:?}->{d:?}: ref {} vs turn-ch {}",
                            a.time_s,
                            b.time_s
                        ),
                        (a, b) => {
                            panic!(
                                "{o:?}->{d:?}: reachability mismatch {:?} {:?}",
                                a.is_some(),
                                b.is_some()
                            )
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn turn_ch_route_reports_the_traversed_parallel_edge_not_the_first_csr_match() {
        // Same failure mode as the plain snapped search: a slow/long edge
        // inserted first between the same node pair as a fast/short one.
        // Reconstruction must sum the edge the CH search actually traversed
        // (via the expanded path's own edge ids), not whichever parallel
        // edge happens to come first in CSR order.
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
        let tch = TurnCh::build(&g, Metric::Time);
        let mut sc = ChScratch::new(g.num_edges());
        let o = idx.snap([0.5, 0.0]).unwrap(); // mid of 0-1
        let d = idx.snap([2.5, 0.0]).unwrap(); // mid of 2-3
        let p = tch.route(&g, &idx, &mut sc, &o, &d).unwrap();
        // 0.5 (partial 0->1) + 1.0 (fast 1->2) + 0.5 (partial 2->3) = 2.0.
        assert!((p.time_s - 2.0).abs() < 1e-6, "time_s={}", p.time_s);
        assert!((p.length_m - 20.0).abs() < 1e-6, "length_m={}", p.length_m);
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
    fn query_multi_matches_best_of_all_seed_target_combinations() {
        // Two candidate sources with different offsets (as if seeding both
        // endpoints of an origin segment, each with its own partial cost in)
        // and two candidate targets likewise — mirrors how a segment-snapped
        // CH route (M3) seeds `query_multi`. Uses the 3×3 `grid3` (uniform
        // unit-weight edges, no parallel edges between any pair) rather than
        // `random_graph`, whose extra chords can duplicate a ring edge —
        // naive edge-by-edge reconstruction picking the wrong parallel twin
        // is the separate, already-catalogued L2 finding, not what this test
        // is after.
        let g = grid3(TurnRestrictions::default());
        let ch = Ch::build(&g, Metric::Time);
        let mut sc = ChScratch::new(g.num_nodes());
        // Grid ids (y*3+x): 0 1 2 / 3 4 5 / 6 7 8. Corner-to-corner Manhattan
        // distances are 2 or 4 hops; offsets are picked so the true minimum
        // is the *second* src paired with the *first* dst, not the naive
        // first-listed combination.
        let srcs = [(0u32, 5.0), (2u32, 0.0)];
        let dsts = [(6u32, 0.0), (8u32, 5.0)];

        let (got, nodes) = ch.query_multi(&mut sc, &srcs, &dsts).expect("reachable");

        // Reference: brute-force every (src, dst) combination with plain
        // Dijkstra, offsets added in.
        let mut best = f64::INFINITY;
        for &(s, s_off) in &srcs {
            for &(d, d_off) in &dsts {
                if let Some(p) = dijkstra_path(&g, s, d) {
                    best = best.min(s_off + p.time_s + d_off);
                }
            }
        }
        assert!(
            (got - best).abs() < 1e-6,
            "query_multi {got} vs brute force {best}"
        );
        assert!(
            (got - 4.0).abs() < 1e-6,
            "expected the (2,0.0)->(6,0.0) combo to win, got {got}"
        );

        // The returned path must actually start/end at one of the seeds, and
        // its true edge-summed weight plus that seed's offsets must equal
        // the reported total.
        let first = *nodes.first().unwrap();
        let last = *nodes.last().unwrap();
        let s_off = srcs
            .iter()
            .find(|&&(n, _)| n == first)
            .expect("starts at a src")
            .1;
        let d_off = dsts
            .iter()
            .find(|&&(n, _)| n == last)
            .expect("ends at a dst")
            .1;
        let mut sum = 0.0;
        for pair in nodes.windows(2) {
            let e = g
                .neighbors(pair[0])
                .find(|e| e.to == pair[1])
                .expect("edge exists");
            sum += e.time_s as f64;
        }
        assert!(
            (sum + s_off + d_off - got).abs() < 1e-6,
            "path sum {sum} + offsets vs reported {got}"
        );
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
            let e = g
                .neighbors(pair[0])
                .find(|e| e.to == pair[1])
                .expect("edge exists");
            sum += e.time_s as f64;
        }
        assert!((sum - w).abs() < 1e-6, "path sum {sum} vs reported {w}");
    }
}
