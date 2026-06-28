//! Accessibility analysis: origin–destination travel-time matrices and the
//! two-step floating catchment area (2SFCA) method for measuring spatial access
//! to services (hospitals, schools), the headline use case for georoute.

use rayon::prelude::*;

use crate::algo::one_to_all;
use crate::graph::Graph;
use crate::index::SpatialIndex;

/// A georeferenced point of interest snapped onto the network.
#[derive(Debug, Clone)]
pub struct Place {
    pub id: String,
    pub coord: [f64; 2],
    /// Demand population (origins) or service capacity (supply).
    pub value: f64,
    /// Snapped graph node, filled by [`snap_places`].
    pub node: u32,
}

/// Snap every place to its nearest network node. Places whose nearest node is
/// farther than `max_snap_m` are dropped (returned in the second vector as
/// `(id, distance)`), since a hospital 5 km from any road is a data error.
pub fn snap_places(
    g: &Graph,
    places: impl IntoIterator<Item = (String, [f64; 2], f64)>,
    max_snap_m: f64,
) -> (Vec<Place>, Vec<(String, f64)>) {
    let mut snapped = Vec::new();
    let mut dropped = Vec::new();
    for (id, coord, value) in places {
        match g.nearest_node(coord) {
            Some((node, d)) if d <= max_snap_m => {
                snapped.push(Place { id, coord, value, node });
            }
            Some((_, d)) => dropped.push((id, d)),
            None => dropped.push((id, f64::INFINITY)),
        }
    }
    (snapped, dropped)
}

/// Snap places using a [`SpatialIndex`] — O(1) per point instead of the O(n)
/// scan in [`snap_places`]. Each place takes the endpoint of its nearest road
/// segment closer to the projection. Use this for large origin/destination sets.
pub fn snap_places_indexed(
    idx: &SpatialIndex,
    places: impl IntoIterator<Item = (String, [f64; 2], f64)>,
    max_snap_m: f64,
) -> (Vec<Place>, Vec<(String, f64)>) {
    let mut snapped = Vec::new();
    let mut dropped = Vec::new();
    for (id, coord, value) in places {
        match idx.snap(coord) {
            Some(s) if s.dist_m <= max_snap_m => {
                let seg = idx.segment(s.seg);
                let node = if s.t <= 0.5 { seg.u } else { seg.v };
                snapped.push(Place { id, coord, value, node });
            }
            Some(s) => dropped.push((id, s.dist_m)),
            None => dropped.push((id, f64::INFINITY)),
        }
    }
    (snapped, dropped)
}

/// Full origin–destination travel-time matrix in seconds.
///
/// Row `i` holds times from `origins[i]` to every destination. Each row is one
/// one-to-all Dijkstra; rows run in parallel across cores. Unreachable pairs
/// are `f64::INFINITY`.
pub fn od_matrix(g: &Graph, origins: &[Place], destinations: &[Place]) -> Vec<Vec<f64>> {
    origins
        .par_iter()
        .map(|o| {
            let dist = one_to_all(g, o.node, None);
            destinations.iter().map(|d| dist[d.node as usize]).collect()
        })
        .collect()
}

/// Result of a 2SFCA run: an accessibility score per demand location.
#[derive(Debug, Clone)]
pub struct AccessScore {
    pub id: String,
    pub coord: [f64; 2],
    /// Accessibility = sum of supply-to-demand ratios reachable within the
    /// catchment. Higher ⇒ better access. Units: supply per person.
    pub access: f64,
}

/// Classic two-step floating catchment area.
///
/// `catchment_s` is the travel-time threshold (seconds) defining a catchment.
/// Step 1: for each supply `j`, ratio `Rj = capacity_j / Σ demand within Tj`.
/// Step 2: for each demand `i`, `Ai = Σ Rj` over supplies within `Ti`.
///
/// The supply side drives the search: one one-to-all per supply node, run in
/// parallel, gives the times from each service to all demand origins.
pub fn two_sfca(
    g: &Graph,
    demand: &[Place],
    supply: &[Place],
    catchment_s: f64,
) -> Vec<AccessScore> {
    // Step 1 — supply-to-demand ratio for each service, plus the per-demand
    // contributions it makes. Computed independently per supply, in parallel.
    let per_supply: Vec<(f64, Vec<f64>)> = supply
        .par_iter()
        .map(|s| {
            let dist = one_to_all(g, s.node, Some(catchment_s));
            let within: Vec<f64> = demand
                .iter()
                .map(|d| dist[d.node as usize])
                .collect();
            let pop_sum: f64 = demand
                .iter()
                .zip(&within)
                .filter(|&(_, &t)| t <= catchment_s)
                .map(|(d, _)| d.value)
                .sum();
            let ratio = if pop_sum > 0.0 { s.value / pop_sum } else { 0.0 };
            (ratio, within)
        })
        .collect();

    // Step 2 — sum the ratios of every supply that reaches each demand point.
    demand
        .iter()
        .enumerate()
        .map(|(i, d)| {
            let access: f64 = per_supply
                .iter()
                .filter(|(_, within)| within[i] <= catchment_s)
                .map(|(ratio, _)| ratio)
                .sum();
            AccessScore {
                id: d.id.clone(),
                coord: d.coord,
                access,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    fn place(id: &str, node: u32, coord: [f64; 2], value: f64) -> Place {
        Place { id: id.into(), coord, value, node }
    }

    #[test]
    fn od_matrix_dimensions_and_values() {
        let g = square_graph();
        let o = vec![place("o0", 0, g.coord(0), 0.0)];
        let d = vec![
            place("d1", 1, g.coord(1), 0.0),
            place("d3", 3, g.coord(3), 0.0),
        ];
        let m = od_matrix(&g, &o, &d);
        assert_eq!(m.len(), 1);
        assert_eq!(m[0].len(), 2);
        assert!((m[0][0] - 1.0).abs() < 1e-9); // 0->1
        assert!((m[0][1] - 2.0).abs() < 1e-9); // 0->3
    }

    #[test]
    fn two_sfca_concentrates_access_near_supply() {
        let g = square_graph();
        // One hospital at node 0 with capacity 100; population of 10 at each node.
        let supply = vec![place("hosp", 0, g.coord(0), 100.0)];
        let demand = vec![
            place("d0", 0, g.coord(0), 10.0),
            place("d1", 1, g.coord(1), 10.0),
            place("d2", 2, g.coord(2), 10.0),
            place("d3", 3, g.coord(3), 10.0),
        ];
        // Catchment of 1.5s reaches nodes 0 and 1 (pop 20). Ratio = 100/20 = 5.
        let scores = two_sfca(&g, &demand, &supply, 1.5);
        let by_id = |id: &str| scores.iter().find(|s| s.id == id).unwrap().access;
        assert!((by_id("d0") - 5.0).abs() < 1e-9);
        assert!((by_id("d1") - 5.0).abs() < 1e-9);
        // node 2 (2s) and node 3 (2s) lie outside the catchment ⇒ no access.
        assert_eq!(by_id("d2"), 0.0);
        assert_eq!(by_id("d3"), 0.0);
    }
}
