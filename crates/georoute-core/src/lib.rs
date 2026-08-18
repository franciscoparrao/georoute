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
//! let (g, _stats) = osm::graph_from_pbf("santiago.osm.pbf", &Profile::car()).unwrap();
//! let from = g.nearest_node([-70.65, -33.44]).unwrap().0;
//! let to = g.nearest_node([-70.60, -33.40]).unwrap().0;
//! let path = algo::astar_path(&g, from, to).unwrap();
//! println!("{:.1} min, {:.0} m", path.time_s / 60.0, path.length_m);
//! ```

pub mod accessibility;
pub mod algo;
pub mod ch;
pub mod geo;
pub mod geocode;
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

/// Like [`endpoint_node`], but also returns the real walking time from the
/// query point to that endpoint: the straight-line "off-road" distance to
/// the road (`snap.dist_m`) plus the along-segment distance to the endpoint,
/// at the graph's walking speed. Plain `endpoint_node` implicitly treats that
/// distance as zero, which biases every door-to-door multimodal time
/// optimistic by up to half a block per endpoint (origin, destination, each
/// transit stop, each 2SFCA demand point) — a systematic bias, not noise, for
/// accessibility scoring. Meant for a **foot**-profile graph, where this
/// matters; for driving, the equivalent partial cost is already handled by
/// [`algo::route_snapped`]'s segment-endpoint seeding.
pub fn endpoint_seed(g: &Graph, idx: &SpatialIndex, snap: &Snap) -> (u32, f64) {
    let seg = idx.segment(snap.seg);
    // The physical length of the segment doesn't depend on travel direction;
    // fall back to whichever direction's edge actually exists.
    let len_m = if seg.fwd.is_some() {
        seg.fwd_len_m
    } else {
        seg.rev_len_m
    };
    let (node, along_m) = if snap.t <= 0.5 {
        (seg.u, snap.t * f64::from(len_m))
    } else {
        (seg.v, (1.0 - snap.t) * f64::from(len_m))
    };
    (node, (snap.dist_m + along_m) / g.max_speed_mps())
}

/// Build a routed [`Path`] from a sequence of graph nodes, summing the true
/// time and length and attaching the snapped origin/destination points to the
/// geometry — including the partial cost of the bits of road before the
/// first junction and after the last, the same accounting
/// [`algo::route_snapped`] applies, so a CH-node route and a snapped search
/// report identical numbers for the same query. `seeds`/`targets` are
/// [`algo::seeds_for`]`(idx, origin)` / [`algo::targets_for`]`(idx, dest)`;
/// pass `&[]` for a raw node path with no snap context (partial costs are
/// then zero, as before this existed). Used to turn a CH node path into a
/// reportable route.
pub fn path_from_nodes(
    g: &Graph,
    origin: &Snap,
    dest: &Snap,
    seeds: &[algo::Endpoint],
    targets: &[algo::Endpoint],
    metric: algo::Metric,
    nodes: &[u32],
) -> Path {
    let seed_node = nodes.first().copied().unwrap_or(0);
    let target_node = nodes.last().copied().unwrap_or(0);
    algo::finish(
        g,
        origin,
        dest,
        seeds,
        targets,
        metric,
        algo::SearchOut {
            nodes: nodes.to_vec(),
            // A CH node-based path only has nodes, no edge ids — `finish`
            // falls back to node adjacency, disambiguated by `metric`.
            edges: Vec::new(),
            seed_node,
            target_node,
        },
    )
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
