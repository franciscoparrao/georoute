//! Build a routable [`Graph`] from an OpenStreetMap `.osm.pbf` extract.
//!
//! Two passes over the file:
//!   1. Scan ways, keep those whose `highway` tag the profile can traverse,
//!      remember their node references and per-way speed / oneway flags, record
//!      which nodes are needed, and (for motorized profiles) collect
//!      `type=restriction` relations.
//!   2. Scan nodes, collecting coordinates for the needed ids.
//!
//! Then stitch consecutive node pairs of each way into directed edges and
//! resolve the turn restrictions onto the dense node/way ids.

use std::collections::{HashMap, HashSet};
use std::path::Path;

use osmpbf::{Element, ElementReader, RelMemberType};

use crate::geo::haversine;
use crate::graph::{Graph, RawEdge};
use crate::profile::Profile;
use crate::restriction::TurnRestrictions;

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
    /// Dense way id (compact, assigned in first-seen order).
    way_id: u32,
}

/// A turn restriction as read from a relation, before id resolution.
struct RawRestriction {
    from_way: i64,
    via_node: i64,
    to_way: i64,
    /// `true` ⇒ `only_*` (whitelist), `false` ⇒ `no_*` (blacklist).
    only: bool,
}

/// Build a [`Graph`] from a PBF file for the given routing profile.
pub fn graph_from_pbf<P: AsRef<Path>>(path: P, profile: &Profile) -> Result<Graph, OsmError> {
    let path = path.as_ref();

    // --- Pass 1: routable ways, needed nodes, way-id interning, relations ---
    let mut ways: Vec<WaySkeleton> = Vec::new();
    let mut needed: HashSet<i64> = HashSet::new();
    let mut way_index: HashMap<i64, u32> = HashMap::new();
    let mut raw_restrictions: Vec<RawRestriction> = Vec::new();
    // Turn restrictions apply to motorized travel; pedestrians turn freely.
    let parse_restrictions = profile.respect_oneway;

    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| match element {
        Element::Way(w) => {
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
            let refs = if !forward && backward {
                refs.into_iter().rev().collect()
            } else {
                refs
            };

            let way_id = ways.len() as u32;
            way_index.insert(w.id(), way_id);
            ways.push(WaySkeleton {
                refs,
                speed_mps: kmh / 3.6,
                bidirectional: forward && backward,
                way_id,
            });
        }
        Element::Relation(r) if parse_restrictions => {
            if let Some(rr) = parse_restriction(&r) {
                raw_restrictions.push(rr);
            }
        }
        _ => {}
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

    // --- Assign dense node indices and build edges -------------------------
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
                continue;
            };
            if a == b {
                continue;
            }
            let len_m = haversine(coords[a as usize], coords[b as usize]);
            let time_s = (len_m / way.speed_mps) as f32;
            edges.push(RawEdge { from: a, to: b, time_s, length_m: len_m as f32, way: way.way_id });
            if way.bidirectional {
                edges.push(RawEdge {
                    from: b,
                    to: a,
                    time_s,
                    length_m: len_m as f32,
                    way: way.way_id,
                });
            }
        }
    }

    // --- Resolve turn restrictions onto dense ids --------------------------
    let mut restrictions = TurnRestrictions::default();
    let mut resolved = 0usize;
    for rr in &raw_restrictions {
        let (Some(&from_way), Some(&to_way)) =
            (way_index.get(&rr.from_way), way_index.get(&rr.to_way))
        else {
            continue; // a way outside this profile's routable set
        };
        let Some(&via) = index_of.get(&rr.via_node) else {
            continue; // via node clipped from the extract
        };
        if rr.only {
            restrictions.add_only(via, from_way, to_way);
        } else {
            restrictions.add_no(via, from_way, to_way);
        }
        resolved += 1;
    }
    if parse_restrictions && !raw_restrictions.is_empty() {
        eprintln!(
            "  {} turn restrictions ({} of {} relations resolved)",
            restrictions.len(),
            resolved,
            raw_restrictions.len()
        );
    }

    Ok(Graph::from_edges_with(coords, osm_ids, edges, restrictions, profile.name.clone()))
}

/// Parse a single `type=restriction` relation into a [`RawRestriction`].
///
/// Returns `None` for non-restriction relations, `via`-way restrictions
/// (unsupported in v0.2), restrictions that don't apply to motor cars
/// (`except=motorcar`), or malformed members.
fn parse_restriction(r: &osmpbf::Relation) -> Option<RawRestriction> {
    let mut is_restriction = false;
    let mut kind: Option<String> = None;
    let mut except_motorcar = false;
    for (k, v) in r.tags() {
        match k {
            "type" if v == "restriction" => is_restriction = true,
            // `restriction` and the car-specific `restriction:motorcar` both apply.
            "restriction" | "restriction:motorcar" | "restriction:motor_vehicle" => {
                kind = Some(v.to_string())
            }
            "except" if v.contains("motorcar") || v.contains("motor_vehicle") => {
                except_motorcar = true
            }
            _ => {}
        }
    }
    if !is_restriction || except_motorcar {
        return None;
    }
    let kind = kind?;
    let only = if kind.starts_with("only_") {
        true
    } else if kind.starts_with("no_") {
        false
    } else {
        return None; // e.g. unrecognized restriction value
    };

    let (mut from_way, mut via_node, mut to_way) = (None, None, None);
    for m in r.members() {
        let role = m.role().unwrap_or("");
        match (role, m.member_type) {
            ("from", RelMemberType::Way) => from_way = Some(m.member_id),
            ("to", RelMemberType::Way) => to_way = Some(m.member_id),
            ("via", RelMemberType::Node) => via_node = Some(m.member_id),
            ("via", RelMemberType::Way) => return None, // via-way unsupported
            _ => {}
        }
    }
    Some(RawRestriction {
        from_way: from_way?,
        via_node: via_node?,
        to_way: to_way?,
        only,
    })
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
        assert_eq!(resolve_direction(false, Some("yes"), false, "residential"), (true, true));
        assert_eq!(resolve_direction(true, Some("yes"), false, "primary"), (true, false));
        assert_eq!(resolve_direction(true, Some("-1"), false, "primary"), (false, true));
        assert_eq!(resolve_direction(true, None, false, "motorway"), (true, false));
        assert_eq!(resolve_direction(true, None, false, "residential"), (true, true));
    }
}
