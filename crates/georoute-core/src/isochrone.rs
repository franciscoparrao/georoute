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
///
/// A ring needs at least 3 distinct points plus the closing repeat (4 total)
/// to bound any area — `convex_hull` returns fewer for 0/1/2 reachable nodes,
/// and collapses to the same degenerate 2-point case when every reachable
/// node is exactly collinear (common for the smallest, tightest band, more so
/// after grade-2 chain compaction thinned the vertex set). Emitting that
/// straight into a `Polygon` would violate RFC 7946 §3.1.6; such a band gets
/// `null` geometry instead, keeping its `minutes`/`reached_nodes` properties.
pub fn isochrones_to_geojson(isos: &[Isochrone]) -> String {
    let mut features = Vec::new();
    let mut sorted: Vec<&Isochrone> = isos.iter().collect();
    sorted.sort_by(|a, b| b.cutoff_s.total_cmp(&a.cutoff_s));

    for iso in sorted {
        let geometry = if iso.ring.len() < 4 {
            "null".to_string()
        } else {
            let coords: Vec<String> = iso
                .ring
                .iter()
                .map(|p| format!("[{:.6},{:.6}]", p[0], p[1]))
                .collect();
            format!(
                r#"{{"type":"Polygon","coordinates":[[{}]]}}"#,
                coords.join(",")
            )
        };
        features.push(format!(
            r#"{{"type":"Feature","properties":{{"minutes":{:.2},"reached_nodes":{}}},"geometry":{geometry}}}"#,
            iso.cutoff_s / 60.0,
            iso.reached_nodes,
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

    #[test]
    fn degenerate_rings_get_null_geometry_instead_of_an_invalid_polygon() {
        // 0, 1, 2, and 3-collinear reachable nodes all leave `convex_hull`
        // with fewer than the 4 positions (3 distinct + closing repeat) a
        // GeoJSON linear ring needs.
        let degenerate = [
            convex_hull(&[]),
            convex_hull(&[[0.0, 0.0]]),
            convex_hull(&[[0.0, 0.0], [1.0, 0.0]]),
            convex_hull(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]]), // 3 collinear nodes
        ];
        for ring in degenerate {
            assert!(ring.len() < 4, "test setup: {ring:?}");
            let iso = Isochrone {
                cutoff_s: 60.0,
                ring,
                reached_nodes: 1,
            };
            let gj = isochrones_to_geojson(std::slice::from_ref(&iso));
            assert!(gj.contains(r#""geometry":null"#), "{gj}");
            assert!(!gj.contains("Polygon"), "{gj}");
            // Properties must survive even without geometry.
            assert!(gj.contains(r#""reached_nodes":1"#), "{gj}");
        }
    }
}
