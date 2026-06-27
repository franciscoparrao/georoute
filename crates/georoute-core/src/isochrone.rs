//! Isochrones: polygons enclosing everything reachable within a time budget.
//!
//! v0.1 uses the convex hull of all reachable nodes, which slightly
//! over-estimates the area near concave boundaries (coastlines, dead-end
//! valleys). Concave hulls / alpha shapes are a v0.2 refinement.

use crate::algo::one_to_all;
use crate::geo::convex_hull;
use crate::graph::Graph;

/// One isochrone band: the cutoff and its boundary polygon ring.
#[derive(Debug, Clone)]
pub struct Isochrone {
    /// Travel-time cutoff in seconds.
    pub cutoff_s: f64,
    /// Closed polygon ring as `[lon, lat]` vertices.
    pub ring: Vec<[f64; 2]>,
    /// Number of network nodes reachable within the cutoff.
    pub reached_nodes: usize,
}

/// Compute nested isochrones from `src` for each cutoff in `cutoffs_s`.
///
/// A single one-to-all search (to the largest cutoff) feeds every band, so
/// adding more rings is nearly free.
pub fn isochrones(g: &Graph, src: u32, cutoffs_s: &[f64]) -> Vec<Isochrone> {
    let max_cut = cutoffs_s.iter().cloned().fold(0.0_f64, f64::max);
    let dist = one_to_all(g, src, Some(max_cut));

    cutoffs_s
        .iter()
        .map(|&cut| {
            let pts: Vec<[f64; 2]> = (0..g.num_nodes())
                .filter(|&i| dist[i] <= cut)
                .map(|i| g.coord(i as u32))
                .collect();
            Isochrone {
                cutoff_s: cut,
                reached_nodes: pts.len(),
                ring: convex_hull(&pts),
            }
        })
        .collect()
}

/// Render isochrones as a GeoJSON `FeatureCollection` string. Each feature is a
/// `Polygon` with a `minutes` property; features are emitted largest-first so
/// smaller bands draw on top.
pub fn isochrones_to_geojson(isos: &[Isochrone]) -> String {
    let mut features = Vec::new();
    let mut sorted: Vec<&Isochrone> = isos.iter().collect();
    sorted.sort_by(|a, b| b.cutoff_s.partial_cmp(&a.cutoff_s).unwrap());

    for iso in sorted {
        let coords: Vec<String> = iso
            .ring
            .iter()
            .map(|p| format!("[{:.6},{:.6}]", p[0], p[1]))
            .collect();
        features.push(format!(
            r#"{{"type":"Feature","properties":{{"minutes":{:.2},"reached_nodes":{}}},"geometry":{{"type":"Polygon","coordinates":[[{}]]}}}}"#,
            iso.cutoff_s / 60.0,
            iso.reached_nodes,
            coords.join(",")
        ));
    }
    format!(
        r#"{{"type":"FeatureCollection","features":[{}]}}"#,
        features.join(",")
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::graph::tests::square_graph;

    #[test]
    fn nested_isochrones_grow_with_time() {
        let g = square_graph();
        let isos = isochrones(&g, 0, &[1.5, 10.0]);
        assert_eq!(isos.len(), 2);
        // Larger cutoff reaches at least as many nodes.
        assert!(isos[1].reached_nodes >= isos[0].reached_nodes);
        assert_eq!(isos[1].reached_nodes, 4);
    }

    #[test]
    fn geojson_is_nonempty_and_well_formed() {
        let g = square_graph();
        let isos = isochrones(&g, 0, &[10.0]);
        let gj = isochrones_to_geojson(&isos);
        assert!(gj.starts_with(r#"{"type":"FeatureCollection""#));
        assert!(gj.contains("Polygon"));
    }
}
