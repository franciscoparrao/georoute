//! Build a routable [`Graph`] from an OpenStreetMap `.osm.pbf` extract.
//!
//! Two passes over the file:
//!   1. Scan ways, keep those whose `highway` tag the profile can traverse,
//!      remember their node references and per-way speed / oneway flags, and
//!      record which nodes are needed.
//!   2. Scan nodes, collecting coordinates for the needed ids.
//!
//! Then stitch consecutive node pairs of each way into directed edges.

use std::collections::{HashMap, HashSet};
use std::path::Path;

use osmpbf::{Element, ElementReader};

use crate::geo::haversine;
use crate::graph::{Graph, RawEdge};
use crate::profile::Profile;

/// Errors that can arise while building a graph from PBF.
#[derive(Debug, thiserror::Error)]
pub enum OsmError {
    #[error("PBF read error: {0}")]
    Pbf(#[from] osmpbf::Error),
    #[error("no routable ways found for profile '{0}' — wrong area or profile?")]
    Empty(String),
}

/// A routable way retained from pass 1.
struct WaySkeleton {
    refs: Vec<i64>,
    /// Forward traversal speed in m/s.
    speed_mps: f64,
    /// Whether a backward edge should also be created.
    bidirectional: bool,
}

/// Build a [`Graph`] from a PBF file for the given routing profile.
pub fn graph_from_pbf<P: AsRef<Path>>(path: P, profile: &Profile) -> Result<Graph, OsmError> {
    let path = path.as_ref();

    // --- Pass 1: routable ways + needed node ids ---------------------------
    let mut ways: Vec<WaySkeleton> = Vec::new();
    let mut needed: HashSet<i64> = HashSet::new();

    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| {
        if let Element::Way(w) = element {
            let mut highway: Option<String> = None;
            let mut oneway_tag: Option<String> = None;
            let mut roundabout = false;
            let mut maxspeed: Option<String> = None;
            for (k, v) in w.tags() {
                match k {
                    "highway" => highway = Some(v.to_string()),
                    "oneway" => oneway_tag = Some(v.to_string()),
                    "junction" => roundabout = v == "roundabout" || v == "circular",
                    "maxspeed" => maxspeed = Some(v.to_string()),
                    _ => {}
                }
            }
            let Some(highway) = highway else { return };
            let Some(base_kmh) = profile.speed_kmh(&highway) else {
                return;
            };

            // maxspeed override (cars only; pedestrians walk a fixed pace).
            let kmh = if profile.respect_oneway {
                maxspeed.as_deref().and_then(parse_maxspeed).unwrap_or(base_kmh)
            } else {
                base_kmh
            };

            let (forward, backward) = resolve_direction(
                profile.respect_oneway,
                oneway_tag.as_deref(),
                roundabout,
                &highway,
            );

            let refs: Vec<i64> = w.refs().collect();
            if refs.len() < 2 {
                return;
            }
            for &r in &refs {
                needed.insert(r);
            }
            // `refs` is stored in forward order; flip for reverse-only ways.
            let refs = if !forward && backward {
                refs.into_iter().rev().collect()
            } else {
                refs
            };
            ways.push(WaySkeleton {
                refs,
                speed_mps: kmh / 3.6,
                bidirectional: forward && backward,
            });
        }
    })?;

    if ways.is_empty() {
        return Err(OsmError::Empty(profile.name.clone()));
    }

    // --- Pass 2: coordinates for needed nodes ------------------------------
    let mut coords_by_osm: HashMap<i64, [f64; 2]> = HashMap::with_capacity(needed.len());
    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| match element {
        Element::Node(n) => {
            if needed.contains(&n.id()) {
                coords_by_osm.insert(n.id(), [n.lon(), n.lat()]);
            }
        }
        Element::DenseNode(n) => {
            if needed.contains(&n.id()) {
                coords_by_osm.insert(n.id(), [n.lon(), n.lat()]);
            }
        }
        _ => {}
    })?;

    // --- Assign dense indices and build edges ------------------------------
    let mut index_of: HashMap<i64, u32> = HashMap::with_capacity(coords_by_osm.len());
    let mut coords: Vec<[f64; 2]> = Vec::new();
    let mut osm_ids: Vec<i64> = Vec::new();
    let mut intern = |osm: i64, coords: &mut Vec<[f64; 2]>, osm_ids: &mut Vec<i64>| -> Option<u32> {
        if let Some(&idx) = index_of.get(&osm) {
            return Some(idx);
        }
        let c = *coords_by_osm.get(&osm)?;
        let idx = coords.len() as u32;
        index_of.insert(osm, idx);
        coords.push(c);
        osm_ids.push(osm);
        Some(idx)
    };

    let mut edges: Vec<RawEdge> = Vec::new();
    for way in &ways {
        for pair in way.refs.windows(2) {
            let (Some(a), Some(b)) = (
                intern(pair[0], &mut coords, &mut osm_ids),
                intern(pair[1], &mut coords, &mut osm_ids),
            ) else {
                continue; // a node without coordinates (clipped extract)
            };
            if a == b {
                continue;
            }
            let len_m = haversine(coords[a as usize], coords[b as usize]);
            let time_s = (len_m / way.speed_mps) as f32;
            edges.push(RawEdge { from: a, to: b, time_s, length_m: len_m as f32 });
            if way.bidirectional {
                edges.push(RawEdge { from: b, to: a, time_s, length_m: len_m as f32 });
            }
        }
    }

    Ok(Graph::from_edges(coords, osm_ids, edges, profile.name.clone()))
}

/// Resolve whether a way is traversable forward and/or backward.
fn resolve_direction(
    respect_oneway: bool,
    oneway: Option<&str>,
    roundabout: bool,
    highway: &str,
) -> (bool, bool) {
    if !respect_oneway {
        return (true, true); // pedestrians ignore oneway
    }
    // Implicit oneways: roundabouts and motorways flow in digitization order.
    let implicit = roundabout || highway == "motorway" || highway == "motorway_link";
    match oneway {
        Some("yes") | Some("true") | Some("1") => (true, false),
        Some("-1") | Some("reverse") => (false, true),
        Some("no") | Some("false") | Some("0") => (true, true),
        _ if implicit => (true, false),
        _ => (true, true),
    }
}

/// Parse a `maxspeed` tag into km/h. Handles bare numbers and `"50 mph"`;
/// returns `None` for zone codes like `"RO:urban"` or `"walk"`.
fn parse_maxspeed(value: &str) -> Option<f64> {
    let v = value.trim();
    let is_mph = v.to_ascii_lowercase().contains("mph");
    let num: String = v.chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect();
    let n: f64 = num.parse().ok()?;
    if n <= 0.0 {
        return None;
    }
    Some(if is_mph { n * 1.609_344 } else { n })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maxspeed_parsing() {
        assert_eq!(parse_maxspeed("50"), Some(50.0));
        assert!((parse_maxspeed("30 mph").unwrap() - 48.28).abs() < 0.1);
        assert_eq!(parse_maxspeed("RO:urban"), None);
        assert_eq!(parse_maxspeed("none"), None);
    }

    #[test]
    fn direction_rules() {
        // Pedestrian: always both ways.
        assert_eq!(resolve_direction(false, Some("yes"), false, "residential"), (true, true));
        // Car oneway=yes: forward only.
        assert_eq!(resolve_direction(true, Some("yes"), false, "primary"), (true, false));
        // Car oneway=-1: backward only.
        assert_eq!(resolve_direction(true, Some("-1"), false, "primary"), (false, true));
        // Motorway with no tag: implicit oneway.
        assert_eq!(resolve_direction(true, None, false, "motorway"), (true, false));
        // Plain residential: bidirectional.
        assert_eq!(resolve_direction(true, None, false, "residential"), (true, true));
    }
}
