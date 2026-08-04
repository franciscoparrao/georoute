//! Routable graph in compressed-sparse-row (CSR) form.
//!
//! Nodes are dense `u32` indices; the original OSM ids are kept for reference.
//! Edges store both travel time (the routing weight) and length, so the same
//! graph answers "fastest" and "how far" questions.

use serde::{Deserialize, Serialize};

use crate::geo::haversine;
use crate::restriction::TurnRestrictions;

/// A directed edge as produced by the OSM builder, before CSR packing.
#[derive(Debug, Clone)]
pub struct RawEdge {
    pub from: u32,
    pub to: u32,
    /// Travel time in seconds (the Dijkstra weight).
    pub time_s: f32,
    /// Geometric length in meters.
    pub length_m: f32,
    /// Dense id of the OSM way this edge belongs to (for turn restrictions).
    pub way: u32,
    /// Interior `[lon, lat]` points in travel direction, excluding the
    /// endpoints — non-empty when this edge represents a compacted chain of
    /// plain geometry nodes (see `osm::graph_from_pbf`). Empty for a plain
    /// single-hop edge.
    pub geom: Vec<[f64; 2]>,
}

impl RawEdge {
    /// A directed edge with no interior geometry — the common case for
    /// hand-built graphs (tests, the turn-aware CH's expanded graph) where
    /// every edge spans exactly one hop.
    pub fn new(from: u32, to: u32, time_s: f32, length_m: f32, way: u32) -> RawEdge {
        RawEdge {
            from,
            to,
            time_s,
            length_m,
            way,
            geom: Vec::new(),
        }
    }
}

/// Immutable routable graph in CSR layout.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Graph {
    /// `[lon, lat]` per node, indexed by node id.
    pub coords: Vec<[f64; 2]>,
    /// Original OSM node id per node index (for cross-referencing).
    pub osm_ids: Vec<i64>,
    /// CSR row offsets, length `num_nodes + 1`.
    offsets: Vec<u32>,
    /// Edge endpoints, length `num_edges`.
    targets: Vec<u32>,
    /// Edge travel times in seconds, parallel to `targets`.
    times: Vec<f32>,
    /// Edge lengths in meters, parallel to `targets`.
    lengths: Vec<f32>,
    /// Dense way id per edge, parallel to `targets` (for turn restrictions).
    edge_ways: Vec<u32>,
    /// CSR offsets into `geom_pool` per edge, length `num_edges + 1`.
    geom_offsets: Vec<u32>,
    /// Interior `[lon, lat]` points of compacted edges, concatenated; see
    /// [`Graph::edge_interior`].
    geom_pool: Vec<[f64; 2]>,
    /// Turn restrictions over `(via_node, from_way, to_way)`. Empty ⇒ none.
    #[serde(default)]
    restrictions: TurnRestrictions,
    /// Name of the profile used to build this graph.
    pub profile: String,
    /// Maximum edge speed in m/s across the whole graph — a constant of the
    /// graph, computed once here rather than rescanned by every A*-style
    /// search that needs an admissible heuristic (`algo::astar`/`turn`/`snap`).
    max_speed_mps: f64,
}

/// One outgoing edge as yielded while iterating a node's neighbors.
#[derive(Debug, Clone, Copy)]
pub struct Edge {
    pub to: u32,
    pub time_s: f32,
    pub length_m: f32,
}

impl Graph {
    /// Number of nodes.
    #[inline]
    pub fn num_nodes(&self) -> usize {
        self.coords.len()
    }

    /// Number of directed edges.
    #[inline]
    pub fn num_edges(&self) -> usize {
        self.targets.len()
    }

    /// Outgoing edges of `node`.
    #[inline]
    pub fn neighbors(&self, node: u32) -> impl Iterator<Item = Edge> + '_ {
        let start = self.offsets[node as usize] as usize;
        let end = self.offsets[node as usize + 1] as usize;
        (start..end).map(move |e| Edge {
            to: self.targets[e],
            time_s: self.times[e],
            length_m: self.lengths[e],
        })
    }

    /// Coordinates `[lon, lat]` of a node.
    #[inline]
    pub fn coord(&self, node: u32) -> [f64; 2] {
        self.coords[node as usize]
    }

    /// Maximum edge speed in m/s across the graph — an admissible upper
    /// bound for any A*-style haversine/speed heuristic.
    #[inline]
    pub fn max_speed_mps(&self) -> f64 {
        self.max_speed_mps
    }

    /// Turn restrictions attached to this graph.
    #[inline]
    pub fn restrictions(&self) -> &TurnRestrictions {
        &self.restrictions
    }

    /// Whether this graph carries any turn restrictions.
    #[inline]
    pub fn has_restrictions(&self) -> bool {
        !self.restrictions.is_empty()
    }

    // --- Edge-based accessors (for turn-aware search) ----------------------

    /// CSR edge-id range of a node's outgoing edges.
    #[inline]
    pub fn out_edges(&self, node: u32) -> std::ops::Range<usize> {
        self.offsets[node as usize] as usize..self.offsets[node as usize + 1] as usize
    }

    /// Head (destination) node of edge `e`.
    #[inline]
    pub fn edge_target(&self, e: usize) -> u32 {
        self.targets[e]
    }

    /// Source (tail) node of edge `e` — the node whose `out_edges` range
    /// contains it. `O(log V)` via binary search over the CSR offsets; only
    /// used on the cold path of disambiguating a same-way turn-restriction
    /// transition (reversal vs. continuing straight), not in a search's hot
    /// loop.
    #[inline]
    pub fn edge_source(&self, e: usize) -> u32 {
        (self.offsets.partition_point(|&o| o as usize <= e) - 1) as u32
    }

    /// Travel time of edge `e` in seconds.
    #[inline]
    pub fn edge_time(&self, e: usize) -> f32 {
        self.times[e]
    }

    /// Length of edge `e` in meters.
    #[inline]
    pub fn edge_length(&self, e: usize) -> f32 {
        self.lengths[e]
    }

    /// Dense way id of edge `e`.
    #[inline]
    pub fn edge_way(&self, e: usize) -> u32 {
        self.edge_ways[e]
    }

    /// Interior `[lon, lat]` points of edge `e`, in travel direction,
    /// excluding its endpoints. Empty for a plain single-hop edge; non-empty
    /// when the edge represents a compacted chain of OSM geometry nodes.
    #[inline]
    pub fn edge_interior(&self, e: usize) -> &[[f64; 2]] {
        &self.geom_pool[self.geom_offsets[e] as usize..self.geom_offsets[e + 1] as usize]
    }

    /// Full-fidelity `[lon, lat]` geometry of a node path: each node's
    /// coordinate, with any traversed edge's compacted interior polyline
    /// spliced in between — so a route or CH-reconstructed path renders the
    /// true road curve, not a straight chord between distant junctions.
    pub fn path_geometry(&self, nodes: &[u32]) -> Vec<[f64; 2]> {
        let Some(&first) = nodes.first() else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(nodes.len());
        out.push(self.coord(first));
        for w in nodes.windows(2) {
            if let Some(e) = self.out_edges(w[0]).find(|&e| self.edge_target(e) == w[1]) {
                out.extend_from_slice(self.edge_interior(e));
            }
            out.push(self.coord(w[1]));
        }
        out
    }

    /// Snap a `[lon, lat]` query point to the nearest graph node by
    /// great-circle distance. Brute force — fine for city-scale graphs; a
    /// spatial index is a v0.2 optimization. Returns `(node, distance_m)`.
    pub fn nearest_node(&self, point: [f64; 2]) -> Option<(u32, f64)> {
        self.coords
            .iter()
            .enumerate()
            .map(|(i, &c)| (i as u32, haversine(point, c)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
    }

    /// Build a CSR graph from a raw edge list and node attributes, with no
    /// turn restrictions. Convenience wrapper over [`Graph::from_edges_with`].
    pub fn from_edges(
        coords: Vec<[f64; 2]>,
        osm_ids: Vec<i64>,
        edges: Vec<RawEdge>,
        profile: String,
    ) -> Graph {
        Self::from_edges_with(coords, osm_ids, edges, TurnRestrictions::default(), profile)
    }

    /// Build a CSR graph from a raw edge list, node attributes and turn
    /// restrictions.
    pub fn from_edges_with(
        coords: Vec<[f64; 2]>,
        osm_ids: Vec<i64>,
        mut edges: Vec<RawEdge>,
        restrictions: TurnRestrictions,
        profile: String,
    ) -> Graph {
        let n = coords.len();
        edges.sort_by_key(|e| e.from);

        let mut offsets = vec![0u32; n + 1];
        for e in &edges {
            offsets[e.from as usize + 1] += 1;
        }
        for i in 0..n {
            offsets[i + 1] += offsets[i];
        }

        let m = edges.len();
        let mut targets = vec![0u32; m];
        let mut times = vec![0f32; m];
        let mut lengths = vec![0f32; m];
        let mut edge_ways = vec![0u32; m];
        let mut geom_lens = vec![0u32; m];
        // Edges are sorted by `from`, so a running cursor per source fills CSR.
        let mut cursor = offsets.clone();
        for e in &edges {
            let slot = cursor[e.from as usize] as usize;
            targets[slot] = e.to;
            times[slot] = e.time_s;
            lengths[slot] = e.length_m;
            edge_ways[slot] = e.way;
            geom_lens[slot] = e.geom.len() as u32;
            cursor[e.from as usize] += 1;
        }

        // Second pass: now that every edge's final slot and geometry length
        // is known, prefix-sum the offsets and copy each edge's interior
        // points into the pool at its slot (same cursor progression as above,
        // so the same edge lands in the same slot both times).
        let mut geom_offsets = vec![0u32; m + 1];
        for i in 0..m {
            geom_offsets[i + 1] = geom_offsets[i] + geom_lens[i];
        }
        let mut geom_pool = vec![[0.0f64; 2]; geom_offsets[m] as usize];
        let mut cursor = offsets.clone();
        for e in &edges {
            let slot = cursor[e.from as usize] as usize;
            let start = geom_offsets[slot] as usize;
            geom_pool[start..start + e.geom.len()].copy_from_slice(&e.geom);
            cursor[e.from as usize] += 1;
        }

        // A constant of the graph — computed once here instead of rescanned
        // by every A*-style search that needs an admissible speed heuristic.
        let mut max_speed_mps = f64::MIN_POSITIVE;
        for i in 0..m {
            if times[i] > 0.0 {
                max_speed_mps = max_speed_mps.max(lengths[i] as f64 / times[i] as f64);
            }
        }

        Graph {
            coords,
            osm_ids,
            offsets,
            targets,
            times,
            lengths,
            edge_ways,
            geom_offsets,
            geom_pool,
            restrictions,
            profile,
            max_speed_mps,
        }
    }

    /// Serialize to a compact binary blob (bincode), prefixed with a 4-byte
    /// magic header identifying the format and its version.
    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        let mut out = GRAPH_MAGIC.to_vec();
        bincode::serialize_into(&mut out, self)?;
        Ok(out)
    }

    /// Deserialize from a binary blob produced by [`Graph::to_bytes`]. Rejects
    /// files missing the `GRT3` magic header (wrong file, a `.chg` handed to
    /// `build`, or a future incompatible format) with a clear error instead of
    /// bincode's opaque decode failure.
    pub fn from_bytes(bytes: &[u8]) -> Result<Graph, GraphDecodeError> {
        let body = bytes.strip_prefix(GRAPH_MAGIC).ok_or_else(|| {
            let mut got = [0u8; 4];
            let n = bytes.len().min(4);
            got[..n].copy_from_slice(&bytes[..n]);
            GraphDecodeError::BadMagic(got)
        })?;
        Ok(bincode::deserialize(body)?)
    }
}

/// 4-byte magic header for [`Graph::to_bytes`] (`"GRT" + format version 3`,
/// bumped from `GRT2` when `Graph` gained the precomputed `max_speed_mps`).
const GRAPH_MAGIC: &[u8; 4] = b"GRT3";

/// Errors deserializing a [`Graph`] from bytes.
#[derive(Debug, thiserror::Error)]
pub enum GraphDecodeError {
    #[error(
        "not a georoute graph file: expected magic b\"GRT3\", found {0:?} (wrong file, or built \
         with an incompatible georoute version)"
    )]
    BadMagic([u8; 4]),
    #[error("corrupt graph file: {0}")]
    Bincode(#[from] bincode::Error),
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    /// A tiny 4-node square for algorithm tests:
    /// 0 --1-- 1
    /// |       |
    /// 2       1   (weights in seconds)
    /// |       |
    /// 3 --1-- 2
    pub(crate) fn square_graph() -> Graph {
        let coords = vec![[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
        let osm_ids = vec![10, 11, 12, 13];
        let mk = |from, to, t| RawEdge::new(from, to, t, t * 10.0, 0);
        // bidirectional ring 0-1-2-3-0
        let edges = vec![
            mk(0, 1, 1.0),
            mk(1, 0, 1.0),
            mk(1, 2, 1.0),
            mk(2, 1, 1.0),
            mk(2, 3, 1.0),
            mk(3, 2, 1.0),
            mk(3, 0, 2.0),
            mk(0, 3, 2.0),
        ];
        Graph::from_edges(coords, osm_ids, edges, "test".into())
    }

    #[test]
    fn csr_structure_is_consistent() {
        let g = square_graph();
        assert_eq!(g.num_nodes(), 4);
        assert_eq!(g.num_edges(), 8);
        // node 0 has edges to 1 and 3
        let mut ns: Vec<u32> = g.neighbors(0).map(|e| e.to).collect();
        ns.sort();
        assert_eq!(ns, vec![1, 3]);
    }

    #[test]
    fn edge_source_finds_the_owning_node_for_every_edge() {
        let g = square_graph();
        for node in 0..g.num_nodes() as u32 {
            for e in g.out_edges(node) {
                assert_eq!(g.edge_source(e), node, "edge {e}");
            }
        }
    }

    #[test]
    fn roundtrip_serialization() {
        let g = square_graph();
        let bytes = g.to_bytes().unwrap();
        let g2 = Graph::from_bytes(&bytes).unwrap();
        assert_eq!(g.num_nodes(), g2.num_nodes());
        assert_eq!(g.num_edges(), g2.num_edges());
    }

    #[test]
    fn nearest_node_snaps_to_closest() {
        let g = square_graph();
        let (node, _d) = g.nearest_node([0.01, 0.99]).unwrap();
        assert_eq!(node, 0);
    }

    #[test]
    fn compacted_edge_carries_interior_geometry() {
        // 0 -> 1, a two-hop chain compacted into a single edge whose
        // interior polyline is [0.5, 0.1] (what osm.rs would produce for a
        // chain through one plain geometry node).
        let coords = vec![[0.0, 0.0], [1.0, 0.0]];
        let osm_ids = vec![100, 101];
        let mut edge = RawEdge::new(0, 1, 2.0, 20.0, 0);
        edge.geom = vec![[0.5, 0.1]];
        let g = Graph::from_edges(coords, osm_ids, vec![edge], "test".into());

        assert_eq!(g.num_nodes(), 2);
        assert_eq!(g.num_edges(), 1);
        assert_eq!(g.edge_interior(0), &[[0.5, 0.1]]);
        assert_eq!(
            g.path_geometry(&[0, 1]),
            vec![[0.0, 0.0], [0.5, 0.1], [1.0, 0.0]],
            "path_geometry should splice in the compacted edge's interior point"
        );
    }

    #[test]
    fn path_geometry_of_plain_edges_has_no_splicing() {
        let g = square_graph();
        // 0 -> 1 is a plain (uncompacted) edge: no interior points to splice.
        assert_eq!(g.path_geometry(&[0, 1]), vec![g.coord(0), g.coord(1)]);
    }
}
