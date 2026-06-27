//! Routable graph in compressed-sparse-row (CSR) form.
//!
//! Nodes are dense `u32` indices; the original OSM ids are kept for reference.
//! Edges store both travel time (the routing weight) and length, so the same
//! graph answers "fastest" and "how far" questions.

use serde::{Deserialize, Serialize};

use crate::geo::haversine;
use crate::restriction::TurnRestrictions;

/// A directed edge as produced by the OSM builder, before CSR packing.
#[derive(Debug, Clone, Copy)]
pub struct RawEdge {
    pub from: u32,
    pub to: u32,
    /// Travel time in seconds (the Dijkstra weight).
    pub time_s: f32,
    /// Geometric length in meters.
    pub length_m: f32,
    /// Dense id of the OSM way this edge belongs to (for turn restrictions).
    pub way: u32,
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
    /// Turn restrictions over `(via_node, from_way, to_way)`. Empty ⇒ none.
    #[serde(default)]
    restrictions: TurnRestrictions,
    /// Name of the profile used to build this graph.
    pub profile: String,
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

    /// Snap a `[lon, lat]` query point to the nearest graph node by
    /// great-circle distance. Brute force — fine for city-scale graphs; a
    /// spatial index is a v0.2 optimization. Returns `(node, distance_m)`.
    pub fn nearest_node(&self, point: [f64; 2]) -> Option<(u32, f64)> {
        self.coords
            .iter()
            .enumerate()
            .map(|(i, &c)| (i as u32, haversine(point, c)))
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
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
        // Edges are sorted by `from`, so a running cursor per source fills CSR.
        let mut cursor = offsets.clone();
        for e in &edges {
            let slot = cursor[e.from as usize] as usize;
            targets[slot] = e.to;
            times[slot] = e.time_s;
            lengths[slot] = e.length_m;
            edge_ways[slot] = e.way;
            cursor[e.from as usize] += 1;
        }

        Graph {
            coords,
            osm_ids,
            offsets,
            targets,
            times,
            lengths,
            edge_ways,
            restrictions,
            profile,
        }
    }

    /// Serialize to a compact binary blob (bincode).
    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        bincode::serialize(self)
    }

    /// Deserialize from a binary blob produced by [`Graph::to_bytes`].
    pub fn from_bytes(bytes: &[u8]) -> Result<Graph, bincode::Error> {
        bincode::deserialize(bytes)
    }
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
        let mk = |from, to, t| RawEdge {
            from,
            to,
            time_s: t,
            length_m: t * 10.0,
            way: 0,
        };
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
}
