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
                snapped.push(Place {
                    id,
                    coord,
                    value,
                    node,
                });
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
                snapped.push(Place {
                    id,
                    coord,
                    value,
                    node,
                });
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
/// Uses a binary (step) catchment. For distance-decay weighting (E2SFCA) see
/// [`two_sfca_decay`].
pub fn two_sfca(
    g: &Graph,
    demand: &[Place],
    supply: &[Place],
    catchment_s: f64,
) -> Vec<AccessScore> {
    two_sfca_decay(g, demand, supply, catchment_s, Decay::Step)
}

/// Distance-decay weighting for the enhanced 2SFCA (E2SFCA). A weight in
/// `[0, 1]` is applied to both the population a supply serves and the ratio a
/// demand point receives, falling off with travel time inside the catchment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decay {
    /// Classic binary catchment: weight 1 inside, 0 outside.
    Step,
    /// Normalized Gaussian (the standard E2SFCA kernel): smooth 1 → 0.
    Gaussian,
    /// Linear falloff: `1 − t/catchment`.
    Linear,
}

impl Decay {
    /// Weight for travel time `t` under catchment `c` (both seconds). `0.0`
    /// for any non-finite or non-positive `c`, or non-finite `t` — without
    /// this guard, `c == 0.0` (a demand point colocated with a supply node)
    /// divides by zero in `Linear`/`Gaussian`, and `c.is_nan()` makes `t > c`
    /// always false, silently disabling even the `Step` cutoff.
    #[inline]
    pub fn weight(self, t: f64, c: f64) -> f64 {
        if !c.is_finite() || c <= 0.0 || !t.is_finite() || t > c {
            return 0.0;
        }
        match self {
            Decay::Step => 1.0,
            Decay::Linear => 1.0 - t / c,
            // Normalized Gaussian: W(0)=1, W(c)=0 (Luo & Qi 2009).
            Decay::Gaussian => {
                let k = (-0.5f64).exp();
                ((-0.5 * (t / c).powi(2)).exp() - k) / (1.0 - k)
            }
        }
    }
}

/// Two-step floating catchment area with a configurable distance-[`Decay`].
///
/// The supply side drives the search: one one-to-all per supply node, run in
/// parallel, gives the times from each service to all demand origins.
pub fn two_sfca_decay(
    g: &Graph,
    demand: &[Place],
    supply: &[Place],
    catchment_s: f64,
    decay: Decay,
) -> Vec<AccessScore> {
    // Step 1 — weighted supply-to-demand ratio for each service.
    let per_supply: Vec<(f64, Vec<f64>)> = supply
        .par_iter()
        .map(|s| {
            let dist = one_to_all(g, s.node, Some(catchment_s));
            let within: Vec<f64> = demand.iter().map(|d| dist[d.node as usize]).collect();
            let pop_sum: f64 = demand
                .iter()
                .zip(&within)
                .map(|(d, &t)| d.value * decay.weight(t, catchment_s))
                .sum();
            let ratio = if pop_sum > 0.0 {
                s.value / pop_sum
            } else {
                0.0
            };
            (ratio, within)
        })
        .collect();

    // Step 2 — weighted sum of the ratios of every supply reaching each demand.
    demand
        .iter()
        .enumerate()
        .map(|(i, d)| {
            let access: f64 = per_supply
                .iter()
                .map(|(ratio, within)| ratio * decay.weight(within[i], catchment_s))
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
        Place {
            id: id.into(),
            coord,
            value,
            node,
        }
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
    fn decay_weights_are_well_behaved() {
        for d in [Decay::Step, Decay::Gaussian, Decay::Linear] {
            assert!(
                (d.weight(0.0, 100.0) - 1.0).abs() < 1e-9,
                "W(0) should be 1"
            );
            assert_eq!(d.weight(150.0, 100.0), 0.0, "outside catchment ⇒ 0");
        }
        // Gaussian and linear decay strictly between the endpoints.
        let g = Decay::Gaussian.weight(50.0, 100.0);
        assert!(g > 0.0 && g < 1.0, "midpoint Gaussian weight {g}");
        assert!((Decay::Linear.weight(50.0, 100.0) - 0.5).abs() < 1e-9);
        assert_eq!(Decay::Step.weight(50.0, 100.0), 1.0);
    }

    #[test]
    fn decay_weight_never_produces_nan_or_silently_disables_the_cutoff() {
        for d in [Decay::Step, Decay::Gaussian, Decay::Linear] {
            // A demand point colocated with the supply node (t=0) under a
            // zero-length catchment: `1.0 - 0.0/0.0` etc. must not leak NaN.
            assert_eq!(d.weight(0.0, 0.0), 0.0, "{d:?} zero catchment");
            // A NaN catchment (e.g. from an unvalidated `minutes=NaN`) must
            // not disable the cutoff -- `t > c` is always false for NaN `c`.
            assert_eq!(d.weight(50.0, f64::NAN), 0.0, "{d:?} NaN catchment");
            assert_eq!(d.weight(f64::NAN, 100.0), 0.0, "{d:?} NaN travel time");
            assert_eq!(
                d.weight(50.0, f64::INFINITY),
                0.0,
                "{d:?} infinite catchment"
            );
        }
    }

    #[test]
    fn gaussian_e2sfca_downweights_distant_demand() {
        let g = square_graph();
        // Hospital at node 0; demand at node 0 (t=0) and node 1 (t=1).
        let supply = vec![place("h", 0, g.coord(0), 100.0)];
        let demand = vec![
            place("near", 0, g.coord(0), 10.0),
            place("far", 1, g.coord(1), 10.0),
        ];
        // Step: both within 2s ⇒ pop_sum 20, ratio 5, both get 5.
        let step = two_sfca_decay(&g, &demand, &supply, 2.0, Decay::Step);
        assert!((step[0].access - 5.0).abs() < 1e-9);
        assert!((step[1].access - 5.0).abs() < 1e-9);
        // Gaussian: the far demand is down-weighted, so the near point — which
        // the hospital reaches at t=0 (weight 1) — gets more access than the far.
        let gauss = two_sfca_decay(&g, &demand, &supply, 2.0, Decay::Gaussian);
        assert!(gauss[0].access > gauss[1].access, "{gauss:?}");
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
