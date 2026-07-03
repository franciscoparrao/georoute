//! End-to-end library example: build a graph, route, isochrones and 2SFCA.
//!
//! Run with a small extract:
//!     cargo run -p georoute-core --example santiago_access -- area.osm.pbf
//!
//! It snaps two arbitrary points (the first and last graph nodes) so the
//! example works on any extract without hard-coded coordinates.

use georoute_core::accessibility::{snap_places, two_sfca};
use georoute_core::algo::{astar_path, one_to_all};
use georoute_core::isochrone::isochrones;
use georoute_core::{Profile, osm, path_to_geojson};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .expect("usage: santiago_access <area.osm.pbf>");

    let (g, _stats) = osm::graph_from_pbf(&path, &Profile::car())?;
    println!("Graph: {} nodes, {} edges", g.num_nodes(), g.num_edges());

    // Reference points: node 0 and the farthest node *reachable* from it, so
    // the demo works regardless of disconnected components in the extract.
    let a = 0u32;
    let dist = one_to_all(&g, a, None);
    let b = (0..g.num_nodes())
        .filter(|&i| dist[i].is_finite())
        .max_by(|&i, &j| dist[i].partial_cmp(&dist[j]).unwrap())
        .unwrap_or(0) as u32;
    let (ca, cb) = (g.coord(a), g.coord(b));

    if let Some(p) = astar_path(&g, a, b) {
        println!(
            "\nRoute {ca:?} -> {cb:?}: {:.1} min, {:.0} m",
            p.time_s / 60.0,
            p.length_m
        );
        println!(
            "GeoJSON: {}",
            &path_to_geojson(&g, &p)[..80.min(path_to_geojson(&g, &p).len())]
        );
    }

    println!("\nIsochrones from {ca:?}:");
    for iso in isochrones(&g, a, &[5.0 * 60.0, 10.0 * 60.0, 15.0 * 60.0]) {
        println!(
            "  {:>4.0} min  ->  {} nodes reached",
            iso.cutoff_s / 60.0,
            iso.reached_nodes
        );
    }

    // 2SFCA with `b` as the sole "hospital" (capacity 100) and `a` as demand.
    let (demand, _) = snap_places(&g, [("zoneA".into(), ca, 500.0)], f64::INFINITY);
    let (supply, _) = snap_places(&g, [("hospital".into(), cb, 100.0)], f64::INFINITY);
    let scores = two_sfca(&g, &demand, &supply, 30.0 * 60.0);
    println!("\n2SFCA access (30 min catchment):");
    for s in scores {
        println!("  {}: {:.3e} beds/person", s.id, s.access);
    }

    Ok(())
}
