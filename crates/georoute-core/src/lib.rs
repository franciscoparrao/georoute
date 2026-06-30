//! # georoute-core
//!
//! Routing and accessibility over OpenStreetMap networks — a lightweight,
//! pure-Rust alternative to OSRM/Valhalla/r5 focused on territorial-equity
//! analysis (access to health, schools) rather than turn-by-turn navigation.
//!
//! Pipeline: [`osm::graph_from_pbf`] turns a `.osm.pbf` extract plus a
//! [`profile::Profile`] into a CSR [`graph::Graph`], over which you can run
//! [`algo`] shortest paths, [`isochrone`] reachability polygons, and
//! [`accessibility`] OD matrices and 2SFCA scores.
//!
//! ```no_run
//! use georoute_core::{osm, profile::Profile, algo};
//! let g = osm::graph_from_pbf("santiago.osm.pbf", &Profile::car()).unwrap();
//! let from = g.nearest_node([-70.65, -33.44]).unwrap().0;
//! let to = g.nearest_node([-70.60, -33.40]).unwrap().0;
//! let path = algo::astar_path(&g, from, to).unwrap();
//! println!("{:.1} min, {:.0} m", path.time_s / 60.0, path.length_m);
//! ```

pub mod accessibility;
pub mod algo;
pub mod ch;
pub mod geo;
pub mod graph;
pub mod index;
pub mod isochrone;
pub mod multimodal;
pub mod osm;
pub mod profile;
pub mod restriction;
#[cfg(feature = "gtfs-rt")]
pub mod rt;
pub mod transit;

pub use graph::Graph;
pub use profile::Profile;

use algo::Path;
use index::{Snap, SpatialIndex};

/// Endpoint node of a snap's segment closer to the projection — the node a
/// node-based query should start/end at.
pub fn endpoint_node(idx: &SpatialIndex, snap: &Snap) -> u32 {
    let seg = idx.segment(snap.seg);
    if snap.t <= 0.5 { seg.u } else { seg.v }
}

/// Build a routed [`Path`] from a sequence of graph nodes, summing the true
/// time and length and attaching the snapped origin/destination points to the
/// geometry. Used to turn a CH node path into a reportable route.
pub fn path_from_nodes(g: &Graph, origin: &Snap, dest: &Snap, nodes: &[u32]) -> Path {
    let mut time = 0.0;
    let mut length = 0.0;
    for w in nodes.windows(2) {
        if let Some(e) = g.neighbors(w[0]).find(|e| e.to == w[1]) {
            time += e.time_s as f64;
            length += e.length_m as f64;
        }
    }
    let mut geom = Vec::with_capacity(nodes.len() + 2);
    geom.push(origin.point);
    geom.extend(nodes.iter().map(|&n| g.coord(n)));
    geom.push(dest.point);
    Path { time_s: time, length_m: length, nodes: nodes.to_vec(), geom }
}

/// Render a routed [`Path`] as a GeoJSON `Feature` with a `LineString`
/// geometry and `time_s` / `length_m` properties.
pub fn path_to_geojson(g: &Graph, path: &Path) -> String {
    let coords: Vec<String> = path
        .geometry(g)
        .iter()
        .map(|c| format!("[{:.6},{:.6}]", c[0], c[1]))
        .collect();
    format!(
        r#"{{"type":"Feature","properties":{{"time_s":{:.1},"length_m":{:.1}}},"geometry":{{"type":"LineString","coordinates":[{}]}}}}"#,
        path.time_s,
        path.length_m,
        coords.join(",")
    )
}
