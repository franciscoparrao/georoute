//! Build a routable [`Graph`] from an OpenStreetMap `.osm.pbf` extract.
//!
//! Two passes over the file:
//!   1. Scan ways, keep those whose `highway` tag the profile can traverse,
//!      remember their node references and per-way speed / oneway flags, record
//!      which nodes are needed, and (for motorized profiles) collect
//!      `type=restriction` relations.
//!   2. Scan nodes, collecting coordinates for the needed ids.
//!
//! Then stitch each way into directed edges and resolve the turn restrictions
//! onto the dense node/way ids. A node becomes a graph vertex only if it's a
//! way endpoint, referenced by more than one way (a junction), or a turn
//! restriction's via-node — every other node is pure OSM geometry, folded
//! into the edge that spans it (accumulated time/length, interior polyline
//! kept for route/isochrone geometry). See `emit_chain`. On real extracts
//! most nodes are plain curvature points, so this typically cuts the graph's
//! vertex and edge counts several-fold, speeding up every algorithm that
//! runs over it (Dijkstra/A*, CH preprocessing, isochrones).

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

/// Diagnostics from [`graph_from_pbf`], returned alongside the graph instead
/// of printed to stderr — a library with PyO3/WASM bindings in its future
/// shouldn't assume a console exists (WASM has none at all). Callers that
/// want the old CLI-style summary just print this themselves.
#[derive(Debug, Clone, Copy, Default)]
pub struct BuildStats {
    /// Nodes, and edges touching them, dropped because they fell outside
    /// every strongly connected component kept (see `keep_giant_component`).
    pub disconnected_nodes_discarded: usize,
    /// Number of strongly connected components kept — normally 1 (the
    /// giant); more when a second component also cleared the size floor
    /// (e.g. a real town/island reachable only by a bridge road that fell
    /// outside this extract).
    pub components_kept: usize,
    /// `type=restriction` relations successfully resolved onto dense node/way
    /// ids and kept.
    pub restrictions_resolved: usize,
    /// Total `type=restriction` relations parsed, resolved or not (a `to`/
    /// `from` way outside the profile's routable set, a via-node clipped
    /// from the extract, or one that fell outside the giant component all
    /// count here but not in `restrictions_resolved`).
    pub restrictions_total: usize,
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
    /// `true` ⇒ `no_u_turn`/`only_u_turn`, which need reversal-aware
    /// handling (see `restriction` module docs) instead of plain way
    /// matching, since `from_way == to_way` is otherwise ambiguous with
    /// continuing straight through an unsplit way at `via`.
    is_u_turn: bool,
}

/// Build a [`Graph`] from a PBF file for the given routing profile.
pub fn graph_from_pbf<P: AsRef<Path>>(
    path: P,
    profile: &Profile,
) -> Result<(Graph, BuildStats), OsmError> {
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
            let mut access: Option<String> = None;
            let mut vehicle: Option<String> = None;
            let mut motor_vehicle: Option<String> = None;
            let mut foot: Option<String> = None;
            for (k, v) in w.tags() {
                match k {
                    "highway" => highway = Some(v.to_string()),
                    "oneway" => oneway_tag = Some(v.to_string()),
                    "junction" => roundabout = v == "roundabout" || v == "circular",
                    "maxspeed" => maxspeed = Some(v.to_string()),
                    "access" => access = Some(v.to_string()),
                    "vehicle" => vehicle = Some(v.to_string()),
                    "motor_vehicle" => motor_vehicle = Some(v.to_string()),
                    "foot" => foot = Some(v.to_string()),
                    _ => {}
                }
            }
            let Some(highway) = highway else { return };
            let Some(base_kmh) = profile.speed_kmh(&highway) else {
                return;
            };
            if effective_access(
                access.as_deref(),
                vehicle.as_deref(),
                motor_vehicle.as_deref(),
                foot.as_deref(),
                profile.motorized,
            )
            .is_some_and(|v| !access_permits(v))
            {
                return;
            }

            let kmh = if profile.respect_oneway {
                maxspeed
                    .as_deref()
                    .and_then(parse_maxspeed)
                    .unwrap_or(base_kmh)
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

    // --- Pass 2: coordinates for needed nodes, and blocking barriers -------
    let mut coords_by_osm: HashMap<i64, [f64; 2]> = HashMap::with_capacity(needed.len());
    let mut blocked_nodes: HashSet<i64> = HashSet::new();
    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| match element {
        Element::Node(n) if needed.contains(&n.id()) => {
            coords_by_osm.insert(n.id(), [n.lon(), n.lat()]);
            if node_is_blocked(n.tags(), profile.motorized) {
                blocked_nodes.insert(n.id());
            }
        }
        Element::DenseNode(n) if needed.contains(&n.id()) => {
            coords_by_osm.insert(n.id(), [n.lon(), n.lat()]);
            if node_is_blocked(n.tags(), profile.motorized) {
                blocked_nodes.insert(n.id());
            }
        }
        _ => {}
    })?;

    // --- Determine which nodes must remain graph vertices -------------------
    // A node stays a vertex if it's a way endpoint (may connect to another
    // way or be a routing target), referenced more than once across all
    // routable ways (a junction, or a self-touching way), or a turn
    // restriction's via-node (turn-aware search needs it as a real vertex to
    // attach the restriction to). Everything else is a plain OSM geometry
    // node with no routing meaning — it gets folded into the edge that spans
    // it (see `emit_chain`), carrying the accumulated time/length and the
    // interior polyline so routes and isochrones still trace the true curve.
    let mut node_refs: HashMap<i64, u32> = HashMap::with_capacity(needed.len());
    for way in &ways {
        for &r in &way.refs {
            *node_refs.entry(r).or_insert(0) += 1;
        }
    }
    let via_nodes: HashSet<i64> = raw_restrictions.iter().map(|r| r.via_node).collect();
    let is_vertex = |id: i64| {
        node_refs.get(&id).copied().unwrap_or(0) > 1
            || via_nodes.contains(&id)
            || blocked_nodes.contains(&id)
    };

    // --- Assign dense node indices and build edges (compacting chains) -----
    let mut index_of: HashMap<i64, u32> = HashMap::with_capacity(coords_by_osm.len());
    let mut coords: Vec<[f64; 2]> = Vec::new();
    let mut osm_ids: Vec<i64> = Vec::new();
    let mut edges: Vec<RawEdge> = Vec::new();
    for way in &ways {
        let refs = &way.refs;
        let n = refs.len();
        let mut start = 0usize;
        for i in 1..n {
            if i == n - 1 || is_vertex(refs[i]) {
                emit_chain(
                    &refs[start..=i],
                    way,
                    &coords_by_osm,
                    &blocked_nodes,
                    &mut index_of,
                    &mut coords,
                    &mut osm_ids,
                    &mut edges,
                );
                start = i;
            }
        }
    }

    // --- Discard everything outside the giant strongly-connected component -
    // Real extracts routinely carry disconnected slivers — parking lots,
    // service roads severed by bounding-box clipping — that the nearest
    // node/segment snap can still pick, so a perfectly ordinary-looking point
    // yields "no route found". A directed graph needs *strongly* connected
    // components, not just weakly connected ones: a one-way bridge into a
    // side loop lets you drive in but never back out.
    let before = coords.len();
    let (component_of, components_kept) =
        keep_giant_component(&mut coords, &mut osm_ids, &mut edges);
    let disconnected_nodes_discarded = before - coords.len();

    // --- Resolve turn restrictions onto dense ids --------------------------
    let mut restrictions = TurnRestrictions::default();
    let mut resolved = 0usize;
    for rr in &raw_restrictions {
        let (Some(&from_way), Some(&to_way)) =
            (way_index.get(&rr.from_way), way_index.get(&rr.to_way))
        else {
            continue; // a way outside this profile's routable set
        };
        let Some(&via_before_filter) = index_of.get(&rr.via_node) else {
            continue; // via node clipped from the extract
        };
        let Some(via) = component_of[via_before_filter as usize] else {
            continue; // via node fell outside the giant component
        };
        // A genuine u_turn restriction always has from_way == to_way; if a
        // malformed relation tags `*_u_turn` with distinct ways there's no
        // reversal ambiguity to resolve, so fall back to plain way matching.
        if rr.is_u_turn && from_way == to_way {
            if rr.only {
                restrictions.add_only_u_turn(via, from_way);
            } else {
                restrictions.add_no_u_turn(via, from_way);
            }
        } else if rr.only {
            restrictions.add_only(via, from_way, to_way);
        } else {
            restrictions.add_no(via, from_way, to_way);
        }
        resolved += 1;
    }

    let stats = BuildStats {
        disconnected_nodes_discarded,
        components_kept,
        restrictions_resolved: resolved,
        restrictions_total: raw_restrictions.len(),
    };
    let graph = Graph::from_edges_with(coords, osm_ids, edges, restrictions, profile.name.clone());
    Ok((graph, stats))
}

/// Discard every node not in the graph's giant strongly connected component,
/// or another one large enough to matter (see `MIN_COMPONENT_NODES`/
/// `MIN_COMPONENT_FRACTION`) — Kosaraju, two `O(V+E)` DFS passes — remapping
/// `coords`/`osm_ids`/`edges` down to the survivors in place. Returns the
/// per-old-node remap (`None` ⇒ dropped), so callers can translate ids
/// collected before filtering (e.g. turn-restriction via-nodes, resolved
/// from OSM ids independently of `edges`), and the number of components kept.
fn keep_giant_component(
    coords: &mut Vec<[f64; 2]>,
    osm_ids: &mut Vec<i64>,
    edges: &mut Vec<RawEdge>,
) -> (Vec<Option<u32>>, usize) {
    let n = coords.len();
    if n == 0 {
        return (Vec::new(), 0);
    }

    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); n];
    let mut radj: Vec<Vec<u32>> = vec![Vec::new(); n];
    for e in edges.iter() {
        adj[e.from as usize].push(e.to);
        radj[e.to as usize].push(e.from);
    }

    // Pass 1: finishing order of an iterative post-order DFS on the forward
    // graph (the stack frame's second element is the next child to visit).
    let mut visited = vec![false; n];
    let mut order: Vec<u32> = Vec::with_capacity(n);
    let mut stack: Vec<(u32, usize)> = Vec::new();
    for start in 0..n as u32 {
        if visited[start as usize] {
            continue;
        }
        visited[start as usize] = true;
        stack.push((start, 0));
        while let Some(&(node, child)) = stack.last() {
            if let Some(&next) = adj[node as usize].get(child) {
                stack.last_mut().unwrap().1 += 1;
                if !visited[next as usize] {
                    visited[next as usize] = true;
                    stack.push((next, 0));
                }
            } else {
                order.push(node);
                stack.pop();
            }
        }
    }

    // Pass 2: walk nodes in reverse finishing order over the *reverse* graph;
    // each resulting DFS tree is exactly one strongly connected component.
    let mut component: Vec<u32> = vec![u32::MAX; n];
    let mut sizes: Vec<usize> = Vec::new();
    let mut visited2 = vec![false; n];
    for &start in order.iter().rev() {
        if visited2[start as usize] {
            continue;
        }
        let comp_id = sizes.len() as u32;
        let mut size = 0usize;
        visited2[start as usize] = true;
        let mut stack2 = vec![start];
        while let Some(node) = stack2.pop() {
            component[node as usize] = comp_id;
            size += 1;
            for &next in &radj[node as usize] {
                if !visited2[next as usize] {
                    visited2[next as usize] = true;
                    stack2.push(next);
                }
            }
        }
        sizes.push(size);
    }

    let Some(giant) = sizes
        .iter()
        .enumerate()
        .max_by_key(|&(_, &s)| s)
        .map(|(i, _)| i as u32)
    else {
        return (vec![None; n], 0);
    };

    // Keeping only the single largest component silently discards a second
    // real, internally-connected component (a separate town/island reachable
    // only by a bridge road that fell outside this extract) — not just the
    // routing-artifact slivers this filter targets. Keep the giant
    // unconditionally, plus any other component clearing an absolute or
    // relative size floor. The relative floor also requires
    // `MIN_COMPONENT_FRACTION_FLOOR` nodes so it can't be satisfied trivially
    // on a tiny total graph (1% of a 7-node test graph is a fraction of a
    // node) — it only kicks in once the extract is large enough for "1% of
    // it" to mean something.
    let keep: Vec<bool> = sizes
        .iter()
        .enumerate()
        .map(|(i, &s)| {
            i as u32 == giant
                || s >= MIN_COMPONENT_NODES
                || (s >= MIN_COMPONENT_FRACTION_FLOOR
                    && (s as f64) >= n as f64 * MIN_COMPONENT_FRACTION)
        })
        .collect();
    let components_kept = keep.iter().filter(|&&k| k).count();

    let mut remap: Vec<Option<u32>> = vec![None; n];
    let mut new_coords = Vec::with_capacity(n);
    let mut new_osm_ids = Vec::with_capacity(n);
    for i in 0..n {
        if keep[component[i] as usize] {
            remap[i] = Some(new_coords.len() as u32);
            new_coords.push(coords[i]);
            new_osm_ids.push(osm_ids[i]);
        }
    }
    *coords = new_coords;
    *osm_ids = new_osm_ids;

    edges.retain_mut(|e| match (remap[e.from as usize], remap[e.to as usize]) {
        (Some(from), Some(to)) => {
            e.from = from;
            e.to = to;
            true
        }
        _ => false,
    });

    (remap, components_kept)
}

/// Absolute floor (nodes) for a non-giant strongly connected component to
/// survive `keep_giant_component`.
const MIN_COMPONENT_NODES: usize = 500;
/// Relative floor (fraction of the whole extract's nodes) for the same.
const MIN_COMPONENT_FRACTION: f64 = 0.01;
/// Minimum absolute size before the relative floor applies at all (see
/// `keep_giant_component`).
const MIN_COMPONENT_FRACTION_FLOOR: usize = 50;

/// Look up (or intern) the dense node index for OSM node `osm`, allocating a
/// new one and recording its coordinate on first sight. Returns `None` if
/// `osm`'s coordinate wasn't collected (missing from the extract).
fn intern(
    osm: i64,
    coords_by_osm: &HashMap<i64, [f64; 2]>,
    index_of: &mut HashMap<i64, u32>,
    coords: &mut Vec<[f64; 2]>,
    osm_ids: &mut Vec<i64>,
) -> Option<u32> {
    if let Some(&idx) = index_of.get(&osm) {
        return Some(idx);
    }
    let c = *coords_by_osm.get(&osm)?;
    let idx = coords.len() as u32;
    index_of.insert(osm, idx);
    coords.push(c);
    osm_ids.push(osm);
    Some(idx)
}

/// Emit the edge(s) for one uninterrupted chain `refs[start..=end]` of a way
/// — interning its two endpoints as graph vertices and folding any interior
/// nodes into the edge's interior polyline instead of the graph itself.
/// A chain touching a blocked barrier node at either end is dropped: the
/// barrier physically stops passage, so no edge should cross it.
#[allow(clippy::too_many_arguments)]
fn emit_chain(
    refs: &[i64],
    way: &WaySkeleton,
    coords_by_osm: &HashMap<i64, [f64; 2]>,
    blocked: &HashSet<i64>,
    index_of: &mut HashMap<i64, u32>,
    coords: &mut Vec<[f64; 2]>,
    osm_ids: &mut Vec<i64>,
    edges: &mut Vec<RawEdge>,
) {
    if blocked.contains(&refs[0]) || blocked.contains(refs.last().unwrap()) {
        return;
    }
    let (Some(a), Some(b)) = (
        intern(refs[0], coords_by_osm, index_of, coords, osm_ids),
        intern(
            *refs.last().unwrap(),
            coords_by_osm,
            index_of,
            coords,
            osm_ids,
        ),
    ) else {
        return;
    };
    if a == b {
        return;
    }

    // Interior points are pure geometry — looked up directly, never interned
    // as graph vertices (that's the whole point of compaction).
    let interior: Vec<[f64; 2]> = refs[1..refs.len() - 1]
        .iter()
        .filter_map(|id| coords_by_osm.get(id).copied())
        .collect();

    let mut len_m = 0.0;
    let mut prev = coords[a as usize];
    for &p in interior.iter().chain(std::iter::once(&coords[b as usize])) {
        len_m += haversine(prev, p);
        prev = p;
    }
    let time_s = (len_m / way.speed_mps) as f32;

    let mut fwd = RawEdge::new(a, b, time_s, len_m as f32, way.way_id);
    fwd.geom = interior.clone();
    edges.push(fwd);
    if way.bidirectional {
        let mut rev_geom = interior;
        rev_geom.reverse();
        let mut bwd = RawEdge::new(b, a, time_s, len_m as f32, way.way_id);
        bwd.geom = rev_geom;
        edges.push(bwd);
    }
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
    let is_u_turn = kind.ends_with("u_turn");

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
        is_u_turn,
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
    let num: String = v
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    let n: f64 = num.parse().ok()?;
    if n <= 0.0 {
        return None;
    }
    Some(if is_mph { n * 1.609_344 } else { n })
}

/// OSM access-tag hierarchy: more specific tags override more general ones.
/// Motorized profiles read `motor_vehicle` → `vehicle` → `access`; pedestrian
/// profiles read `foot` → `access`. Returns `None` when no relevant tag is
/// present on the way/node.
fn effective_access<'a>(
    access: Option<&'a str>,
    vehicle: Option<&'a str>,
    motor_vehicle: Option<&'a str>,
    foot: Option<&'a str>,
    motorized: bool,
) -> Option<&'a str> {
    if motorized {
        motor_vehicle.or(vehicle).or(access)
    } else {
        foot.or(access)
    }
}

/// Whether an OSM access value permits traversal. `no`/`private` block;
/// every other value (`yes`, `permissive`, `destination`, `designated`, ...)
/// is treated as passable.
fn access_permits(value: &str) -> bool {
    !matches!(value, "no" | "private")
}

/// Whether a node blocks this profile: an explicit access override on the
/// node wins, then `locked=yes`, and absent both, each `barrier` value's usual
/// default (e.g. a bollard stops cars but not pedestrians; a wall stops
/// everyone; an unlocked gate stops no one).
fn node_is_blocked<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>, motorized: bool) -> bool {
    let (mut barrier, mut access, mut vehicle, mut motor_vehicle, mut foot, mut locked) =
        (None, None, None, None, None, None);
    for (k, v) in tags {
        match k {
            "barrier" => barrier = Some(v),
            "access" => access = Some(v),
            "vehicle" => vehicle = Some(v),
            "motor_vehicle" => motor_vehicle = Some(v),
            "foot" => foot = Some(v),
            "locked" => locked = Some(v),
            _ => {}
        }
    }
    let Some(barrier) = barrier else { return false };
    if let Some(v) = effective_access(access, vehicle, motor_vehicle, foot, motorized) {
        return !access_permits(v);
    }
    // `locked=yes` is how OSM says a gate is shut for good. It only matters for
    // the barriers that are otherwise passable — a locked wall is still a wall.
    if locked == Some("yes") {
        return true;
    }
    barrier_blocks_by_default(barrier, motorized)
}

/// Default passability of a `barrier=*` value absent an explicit access tag.
///
/// The guiding rule is that the *barrier* tag describes what is physically
/// there, while `access=*` and `locked=*` describe whether you may pass. A
/// gate exists in order to be opened, so a bare `barrier=gate` says nothing
/// about permission and must not be read as a closure — that is what the
/// access tags are for, and mappers do use them: in the Santiago extract 15 758
/// gates carry `access=private` against 3 716 with no access tag at all.
/// Treating the untagged remainder as shut disconnected real streets and
/// systematically overstated travel times. OSRM, GraphHopper and Valhalla all
/// route through an untagged gate.
fn barrier_blocks_by_default(barrier: &str, motorized: bool) -> bool {
    match barrier {
        // Openings and control points: you pass through, at most slowing down.
        // `entrance` in particular is a *gap* in a wall or fence, not an
        // obstacle — the previous catch-all read it as impassable.
        "no" | "kerb" | "cattle_grid" | "entrance" | "border_control" | "toll_booth"
        | "toll_gate" | "sally_port" | "height_restrictor" | "arch" | "bump_gate" => false,
        // Gates: passable unless `access`/`locked` says otherwise (handled above).
        "gate" | "lift_gate" | "swing_gate" | "hampshire_gate" | "wicket_gate" => false,
        // Meant to stop vehicles; pedestrians pass through by default.
        "bollard"
        | "cycle_barrier"
        | "kissing_gate"
        | "stile"
        | "block"
        | "chain"
        | "bar"
        | "turnstile"
        | "full-height_turnstile"
        | "motorcycle_barrier"
        | "debris" => motorized,
        // wall, fence, hedge, ditch, jersey_barrier, ... stop everyone.
        _ => true,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// End-to-end `graph_from_pbf` over the repo's tiny real-world test
    /// extract — the only integration test of the full build pipeline
    /// (parsing, compaction, giant-component filtering) rather than its
    /// individual helpers. Also pins `BuildStats` to the counts M12 used to
    /// only print via `eprintln!`.
    #[test]
    fn build_stats_reports_giant_component_discards() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/sample.osm.pbf");
        let (g, stats) = graph_from_pbf(path, &Profile::car()).unwrap();
        assert_eq!(
            g.num_nodes(),
            32,
            "sample.osm.pbf's giant component, after H2/H5"
        );
        assert_eq!(stats.disconnected_nodes_discarded, 20);
        assert_eq!(
            stats.restrictions_total, 0,
            "this extract carries no turn restrictions"
        );
        assert_eq!(stats.restrictions_resolved, 0);
    }

    #[test]
    fn maxspeed_parsing() {
        assert_eq!(parse_maxspeed("50"), Some(50.0));
        assert!((parse_maxspeed("30 mph").unwrap() - 48.28).abs() < 0.1);
        assert_eq!(parse_maxspeed("RO:urban"), None);
        assert_eq!(parse_maxspeed("none"), None);
    }

    #[test]
    fn direction_rules() {
        assert_eq!(
            resolve_direction(false, Some("yes"), false, "residential"),
            (true, true)
        );
        assert_eq!(
            resolve_direction(true, Some("yes"), false, "primary"),
            (true, false)
        );
        assert_eq!(
            resolve_direction(true, Some("-1"), false, "primary"),
            (false, true)
        );
        assert_eq!(
            resolve_direction(true, None, false, "motorway"),
            (true, false)
        );
        assert_eq!(
            resolve_direction(true, None, false, "residential"),
            (true, true)
        );
    }

    #[test]
    fn compaction_folds_interior_nodes_into_one_edge() {
        // A 4-node way where 2 and 3 are plain interior geometry: the whole
        // way should collapse into one edge per direction, endpoints 1 and 4
        // interned as vertices, 2/3 kept only as interior polyline points.
        let coords_by_osm: HashMap<i64, [f64; 2]> = [
            (1, [-70.0, -33.0]),
            (2, [-70.001, -33.0]),
            (3, [-70.002, -33.0]),
            (4, [-70.003, -33.0]),
        ]
        .into_iter()
        .collect();
        let way = WaySkeleton {
            refs: vec![1, 2, 3, 4],
            speed_mps: 10.0,
            bidirectional: true,
            way_id: 0,
        };

        let mut index_of = HashMap::new();
        let mut coords = Vec::new();
        let mut osm_ids = Vec::new();
        let mut edges = Vec::new();
        emit_chain(
            &way.refs,
            &way,
            &coords_by_osm,
            &HashSet::new(),
            &mut index_of,
            &mut coords,
            &mut osm_ids,
            &mut edges,
        );

        assert_eq!(
            coords.len(),
            2,
            "only the two endpoints should be interned as vertices"
        );
        assert_eq!(osm_ids, vec![1, 4]);
        assert_eq!(
            edges.len(),
            2,
            "one forward + one backward edge (bidirectional)"
        );

        let expected_len = haversine([-70.0, -33.0], [-70.001, -33.0])
            + haversine([-70.001, -33.0], [-70.002, -33.0])
            + haversine([-70.002, -33.0], [-70.003, -33.0]);
        let fwd = &edges[0];
        assert_eq!((fwd.from, fwd.to), (0, 1));
        assert_eq!(fwd.geom, vec![[-70.001, -33.0], [-70.002, -33.0]]);
        // `length_m`/`time_s` are f32; at ~300 m magnitude that's a coarser
        // ULP than 1e-6, so compare with a millimeter-scale tolerance.
        assert!((fwd.length_m as f64 - expected_len).abs() < 1e-3);
        assert!((fwd.time_s as f64 - expected_len / way.speed_mps).abs() < 1e-3);

        let bwd = &edges[1];
        assert_eq!((bwd.from, bwd.to), (1, 0));
        assert_eq!(
            bwd.geom,
            vec![[-70.002, -33.0], [-70.001, -33.0]],
            "backward geometry is reversed"
        );
        assert!((bwd.length_m - fwd.length_m).abs() < 1e-3);
    }

    #[test]
    fn via_node_forces_a_vertex_split() {
        // Same shape, but node 3 is a turn-restriction via-node: it must stay
        // a vertex even though nothing else references it, splitting the way
        // into 1->3 (interior [2]) and 3->4 (no interior left).
        let coords_by_osm: HashMap<i64, [f64; 2]> = [
            (1, [0.0, 0.0]),
            (2, [1.0, 0.0]),
            (3, [2.0, 0.0]),
            (4, [3.0, 0.0]),
        ]
        .into_iter()
        .collect();
        let way = WaySkeleton {
            refs: vec![1, 2, 3, 4],
            speed_mps: 10.0,
            bidirectional: false,
            way_id: 0,
        };
        let via_nodes: HashSet<i64> = [3].into_iter().collect();
        let node_refs: HashMap<i64, u32> = way.refs.iter().map(|&r| (r, 1)).collect();
        let is_vertex =
            |id: i64| node_refs.get(&id).copied().unwrap_or(0) > 1 || via_nodes.contains(&id);

        let mut index_of = HashMap::new();
        let mut coords = Vec::new();
        let mut osm_ids = Vec::new();
        let mut edges = Vec::new();
        let refs = &way.refs;
        let n = refs.len();
        let mut start = 0usize;
        for i in 1..n {
            if i == n - 1 || is_vertex(refs[i]) {
                emit_chain(
                    &refs[start..=i],
                    &way,
                    &coords_by_osm,
                    &HashSet::new(),
                    &mut index_of,
                    &mut coords,
                    &mut osm_ids,
                    &mut edges,
                );
                start = i;
            }
        }

        assert_eq!(coords.len(), 3, "endpoints plus the forced via-node vertex");
        assert_eq!(osm_ids, vec![1, 3, 4]);
        assert_eq!(edges.len(), 2, "the via-node split the way into two edges");
        assert_eq!(edges[0].geom, vec![[1.0, 0.0]]);
        assert!(edges[1].geom.is_empty());
    }

    #[test]
    fn blocked_node_drops_the_edges_touching_it() {
        // Same shape, but node 3 is a gate the car profile can't pass: both
        // 1->3 and 3->4 must be dropped even though 3 is now forced to be a
        // vertex, leaving no edge at all (no edge should ever cross a barrier).
        let coords_by_osm: HashMap<i64, [f64; 2]> = [
            (1, [0.0, 0.0]),
            (2, [1.0, 0.0]),
            (3, [2.0, 0.0]),
            (4, [3.0, 0.0]),
        ]
        .into_iter()
        .collect();
        let way = WaySkeleton {
            refs: vec![1, 2, 3, 4],
            speed_mps: 10.0,
            bidirectional: false,
            way_id: 0,
        };
        let blocked: HashSet<i64> = [3].into_iter().collect();
        let node_refs: HashMap<i64, u32> = way.refs.iter().map(|&r| (r, 1)).collect();
        let is_vertex =
            |id: i64| node_refs.get(&id).copied().unwrap_or(0) > 1 || blocked.contains(&id);

        let mut index_of = HashMap::new();
        let mut coords = Vec::new();
        let mut osm_ids = Vec::new();
        let mut edges = Vec::new();
        let refs = &way.refs;
        let n = refs.len();
        let mut start = 0usize;
        for i in 1..n {
            if i == n - 1 || is_vertex(refs[i]) {
                emit_chain(
                    &refs[start..=i],
                    &way,
                    &coords_by_osm,
                    &blocked,
                    &mut index_of,
                    &mut coords,
                    &mut osm_ids,
                    &mut edges,
                );
                start = i;
            }
        }

        assert!(edges.is_empty(), "no edge may cross a blocked barrier node");
    }

    #[test]
    fn access_hierarchy_prefers_the_most_specific_tag() {
        assert_eq!(
            effective_access(Some("no"), None, Some("yes"), None, true),
            Some("yes")
        );
        assert_eq!(
            effective_access(Some("no"), Some("yes"), None, None, true),
            Some("yes")
        );
        assert_eq!(
            effective_access(Some("private"), None, None, Some("yes"), false),
            Some("yes")
        );
        assert_eq!(
            effective_access(Some("yes"), None, None, None, false),
            Some("yes")
        );
        assert_eq!(effective_access(None, None, None, None, true), None);
    }

    #[test]
    fn access_permits_blocks_only_no_and_private() {
        assert!(!access_permits("no"));
        assert!(!access_permits("private"));
        assert!(access_permits("yes"));
        assert!(access_permits("permissive"));
        assert!(access_permits("destination"));
    }

    #[test]
    fn barrier_defaults_let_pedestrians_through_but_not_cars() {
        assert!(barrier_blocks_by_default("bollard", true));
        assert!(!barrier_blocks_by_default("bollard", false));
        assert!(barrier_blocks_by_default("block", true));
        assert!(!barrier_blocks_by_default("block", false));
    }

    #[test]
    fn kerb_and_cattle_grid_never_block_by_default() {
        assert!(!barrier_blocks_by_default("kerb", true));
        assert!(!barrier_blocks_by_default("kerb", false));
        assert!(!barrier_blocks_by_default("cattle_grid", true));
        assert!(!barrier_blocks_by_default("cattle_grid", false));
    }

    /// Regression: an untagged gate used to block everyone, which disconnected
    /// real streets. A gate exists to be opened — `access=*` and `locked=*`
    /// carry the restriction, not the bare `barrier` tag.
    #[test]
    fn an_untagged_gate_does_not_block() {
        for g in ["gate", "lift_gate", "swing_gate"] {
            assert!(!barrier_blocks_by_default(g, true), "{g} blocked a car");
            assert!(
                !barrier_blocks_by_default(g, false),
                "{g} blocked a pedestrian"
            );
        }
        assert!(!node_is_blocked(
            vec![("barrier", "gate")].into_iter(),
            true
        ));
    }

    /// Regression: `barrier=entrance` is a *gap* in a wall or fence, not an
    /// obstacle. The old catch-all read every unlisted value as impassable.
    #[test]
    fn openings_and_control_points_do_not_block() {
        for b in [
            "entrance",
            "border_control",
            "toll_booth",
            "sally_port",
            "height_restrictor",
            "arch",
        ] {
            assert!(!barrier_blocks_by_default(b, true), "{b} blocked a car");
        }
    }

    #[test]
    fn solid_barriers_still_block_everyone() {
        for b in ["wall", "fence", "hedge", "jersey_barrier", "ditch"] {
            assert!(barrier_blocks_by_default(b, true), "{b} let a car through");
            assert!(
                barrier_blocks_by_default(b, false),
                "{b} let a pedestrian through"
            );
        }
    }

    #[test]
    fn a_locked_gate_blocks() {
        // `locked=yes` is how OSM says a passable-by-default barrier is shut.
        let tags = vec![("barrier", "gate"), ("locked", "yes")];
        assert!(node_is_blocked(tags.into_iter(), true));
        // ... but an explicit access tag still outranks it.
        let tags = vec![
            ("barrier", "gate"),
            ("locked", "yes"),
            ("motor_vehicle", "yes"),
        ];
        assert!(!node_is_blocked(tags.into_iter(), true));
        // `locked=no` says nothing new.
        let tags = vec![("barrier", "gate"), ("locked", "no")];
        assert!(!node_is_blocked(tags.into_iter(), true));
    }

    #[test]
    fn node_is_blocked_respects_explicit_access_override() {
        // A gate explicitly tagged motor_vehicle=yes should not block cars.
        let tags = vec![("barrier", "gate"), ("motor_vehicle", "yes")];
        assert!(!node_is_blocked(tags.into_iter(), true));
        // ... and one tagged access=private still does.
        let tags = vec![("barrier", "gate"), ("access", "private")];
        assert!(node_is_blocked(tags.into_iter(), true));
        let tags = vec![("barrier", "bollard")];
        assert!(!node_is_blocked(tags.into_iter(), false));
    }

    #[test]
    fn giant_component_survives_untouched_when_fully_connected() {
        // A single bidirectional 4-cycle: everything is one SCC already, so
        // nothing should be discarded or remapped.
        let mut coords = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let mut osm_ids = vec![10, 11, 12, 13];
        let mut edges = vec![
            RawEdge::new(0, 1, 1.0, 10.0, 0),
            RawEdge::new(1, 0, 1.0, 10.0, 0),
            RawEdge::new(1, 2, 1.0, 10.0, 0),
            RawEdge::new(2, 1, 1.0, 10.0, 0),
            RawEdge::new(2, 3, 1.0, 10.0, 0),
            RawEdge::new(3, 2, 1.0, 10.0, 0),
            RawEdge::new(3, 0, 1.0, 10.0, 0),
            RawEdge::new(0, 3, 1.0, 10.0, 0),
        ];

        let (remap, components_kept) = keep_giant_component(&mut coords, &mut osm_ids, &mut edges);

        assert_eq!(coords.len(), 4);
        assert_eq!(osm_ids, vec![10, 11, 12, 13]);
        assert_eq!(edges.len(), 8);
        assert_eq!(remap, vec![Some(0), Some(1), Some(2), Some(3)]);
        assert_eq!(components_kept, 1);
    }

    #[test]
    fn giant_component_drops_a_one_way_reachable_but_unreturnable_island() {
        // A 4-node bidirectional loop (0..3), plus a one-way bridge 0->4 into
        // a smaller 3-node bidirectional loop (4..6). 4/5/6 are reachable
        // *from* the big loop but can never route back — two distinct SCCs,
        // sizes 4 and 3. The smaller one, and the one-way bridge, must go.
        let mut coords = vec![
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
            [5.0, 0.0],
            [6.0, 0.0],
            [6.0, 1.0],
        ];
        let mut osm_ids = vec![0, 1, 2, 3, 4, 5, 6];
        let mut edges = vec![
            RawEdge::new(0, 1, 1.0, 10.0, 0),
            RawEdge::new(1, 0, 1.0, 10.0, 0),
            RawEdge::new(1, 2, 1.0, 10.0, 0),
            RawEdge::new(2, 1, 1.0, 10.0, 0),
            RawEdge::new(2, 3, 1.0, 10.0, 0),
            RawEdge::new(3, 2, 1.0, 10.0, 0),
            RawEdge::new(3, 0, 1.0, 10.0, 0),
            RawEdge::new(0, 3, 1.0, 10.0, 0),
            RawEdge::new(0, 4, 1.0, 10.0, 0), // one-way bridge, no return
            RawEdge::new(4, 5, 1.0, 10.0, 0),
            RawEdge::new(5, 4, 1.0, 10.0, 0),
            RawEdge::new(5, 6, 1.0, 10.0, 0),
            RawEdge::new(6, 5, 1.0, 10.0, 0),
            RawEdge::new(6, 4, 1.0, 10.0, 0),
            RawEdge::new(4, 6, 1.0, 10.0, 0),
        ];

        let (remap, components_kept) = keep_giant_component(&mut coords, &mut osm_ids, &mut edges);

        assert_eq!(
            osm_ids,
            vec![0, 1, 2, 3],
            "only the giant 4-node loop survives"
        );
        assert_eq!(
            edges.len(),
            8,
            "the bridge and the 3-node island's edges are gone"
        );
        assert_eq!(remap[4], None);
        assert_eq!(remap[5], None);
        assert_eq!(remap[6], None);
        assert_eq!(
            components_kept, 1,
            "the 3-node island is far below both size floors"
        );
        for e in &edges {
            assert!(
                e.from < 4 && e.to < 4,
                "no surviving edge should reference a dropped node"
            );
        }
    }

    /// A bidirectional ring of `n` nodes starting at `offset`, as its own
    /// strongly connected component disjoint from everything else.
    fn ring(offset: u32, n: u32) -> (Vec<[f64; 2]>, Vec<i64>, Vec<RawEdge>) {
        let coords = (0..n).map(|i| [offset as f64, i as f64]).collect();
        let osm_ids = (offset..offset + n).map(i64::from).collect();
        let mut edges = Vec::new();
        for i in 0..n {
            let j = (i + 1) % n;
            edges.push(RawEdge::new(offset + i, offset + j, 1.0, 10.0, 0));
            edges.push(RawEdge::new(offset + j, offset + i, 1.0, 10.0, 0));
        }
        (coords, osm_ids, edges)
    }

    #[test]
    fn a_second_large_component_survives_alongside_the_giant() {
        // Giant (600 nodes) and a second, fully disjoint component (550
        // nodes) both clear MIN_COMPONENT_NODES (500) — e.g. two towns whose
        // connecting road fell outside the extract. A 3-node island stays
        // far below any floor and must still be dropped.
        let (c1, o1, e1) = ring(0, 600);
        let (c2, o2, e2) = ring(600, 550);
        let (c3, o3, e3) = ring(1150, 3);

        let mut coords = c1;
        coords.extend(c2);
        coords.extend(c3);
        let mut osm_ids = o1;
        osm_ids.extend(o2);
        osm_ids.extend(o3);
        let mut edges = e1;
        edges.extend(e2);
        edges.extend(e3);

        let (remap, components_kept) = keep_giant_component(&mut coords, &mut osm_ids, &mut edges);

        assert_eq!(components_kept, 2, "both size-500+ rings survive");
        assert_eq!(coords.len(), 1150, "600 + 550, the 3-node island dropped");
        assert!(
            remap[0..600].iter().all(Option::is_some),
            "giant ring node dropped"
        );
        assert!(
            remap[600..1150].iter().all(Option::is_some),
            "second ring node dropped"
        );
        assert!(
            remap[1150..1153].iter().all(Option::is_none),
            "3-node island should still be dropped"
        );
    }
}
