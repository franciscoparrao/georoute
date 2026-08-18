//! Forward and reverse geocoding from OSM data.
//!
//! [`osm`](crate::osm) builds a *routable* graph and keeps only what routing
//! needs — it never looks at an `addr:*` tag. This module makes a second,
//! independent pass over the same `.pbf` collecting exactly what routing throws
//! away (addresses, named places, street names) into a [`Gazetteer`]: a token
//! index for `address → coordinate` plus a uniform grid for the reverse
//! direction.
//!
//! The gazetteer is built and saved separately from the graph (`.gaz` next to
//! `.grt`), because the two have different lifetimes — you re-cut a graph when
//! the routing profile changes, and re-cut a gazetteer when the address data
//! does.
//!
//! Normalization is tuned for Chilean addressing (`Av.`/`Avda.` → `avenida`,
//! `Gral.` → `general`, accent folding, `N°`/`#` house-number markers), since
//! that is the data this engine is validated against.

use std::collections::{HashMap, HashSet};
use std::path::Path;

use osmpbf::{Element, ElementReader};
use serde::{Deserialize, Serialize};

use crate::geo::haversine;
use crate::osm::OsmError;

/// What kind of thing an entry describes. Ranking uses this as a prior: a query
/// carrying a house number wants a [`House`](EntryKind::House), a bare-name
/// query usually wants a [`Poi`](EntryKind::Poi).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EntryKind {
    /// An address point: `addr:housenumber` + `addr:street`.
    House,
    /// A named place: shop, clinic, school, park, suburb…
    Poi,
    /// A named street, merged across all the ways carrying that name in one
    /// city. Coordinate is the centroid of those ways.
    Street,
}

/// One searchable place.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Entry {
    pub kind: EntryKind,
    /// Place name, for [`Poi`](EntryKind::Poi) and [`Street`](EntryKind::Street).
    pub name: Option<String>,
    /// `addr:street`, for [`House`](EntryKind::House).
    pub street: Option<String>,
    /// `addr:housenumber`, verbatim (may carry a letter suffix, e.g. `1234B`).
    pub housenumber: Option<String>,
    /// `addr:city`, else `addr:suburb` — in Chile, the comuna.
    pub city: Option<String>,
    pub coord: [f64; 2],
    /// "What" tokens — name and street, normalized. Kept on the entry so
    /// scoring never re-parses.
    tokens: Vec<String>,
    /// "Where" tokens — the city/comuna, normalized. Deliberately a *separate*
    /// bag from [`tokens`](Entry::tokens): a comuna named like a street is
    /// common in Santiago (Providencia, Vitacura, Independencia), and merging
    /// the two bags makes `Av. Providencia 1234` match any address in the
    /// comuna of Providencia as strongly as one on the avenue itself.
    city_tokens: Vec<String>,
    /// `housenumber` parsed to an integer when it starts with digits, for
    /// nearest-number ranking on streets whose exact number is not mapped.
    number: Option<u32>,
}

impl Entry {
    /// Human-readable one-line label, e.g. `Avenida Providencia 1234,
    /// Providencia`, or `Normandie, Avenida Providencia 1234, Providencia` when
    /// the place is also named.
    ///
    /// The street is kept even when the entry has a name: a named building
    /// reduced to just its name reads as a *different* address than the one
    /// asked for, which makes a correct match look like a wrong one.
    pub fn label(&self) -> String {
        let mut parts: Vec<String> = Vec::new();
        if let Some(n) = &self.name {
            parts.push(n.clone());
        }
        match (&self.street, &self.housenumber) {
            (Some(st), Some(no)) => parts.push(format!("{st} {no}")),
            (Some(st), None) => parts.push(st.clone()),
            // A bare number belongs to whatever came before it.
            (None, Some(no)) => match parts.pop() {
                Some(prev) => parts.push(format!("{prev} {no}")),
                None => parts.push(no.clone()),
            },
            (None, None) => {}
        }
        if let Some(c) = &self.city {
            parts.push(c.clone());
        }
        parts.join(", ")
    }
}

/// A scored search result.
#[derive(Debug, Clone, Serialize)]
pub struct Match {
    pub label: String,
    pub coord: [f64; 2],
    pub kind: EntryKind,
    pub score: f64,
    pub street: Option<String>,
    pub housenumber: Option<String>,
    pub city: Option<String>,
    /// Metres from the query point. Only set by [`Gazetteer::reverse`].
    pub distance_m: Option<f64>,
}

impl Match {
    fn from_entry(e: &Entry, score: f64, distance_m: Option<f64>) -> Match {
        Match {
            label: e.label(),
            coord: e.coord,
            kind: e.kind,
            score,
            street: e.street.clone(),
            housenumber: e.housenumber.clone(),
            city: e.city.clone(),
            distance_m,
        }
    }
}

/// Render matches as a GeoJSON `FeatureCollection` of points, mirroring
/// [`isochrones_to_geojson`](crate::isochrone::isochrones_to_geojson).
pub fn matches_to_geojson(matches: &[Match]) -> String {
    let features: Vec<serde_json::Value> = matches
        .iter()
        .map(|m| {
            serde_json::json!({
                "type": "Feature",
                "geometry": {"type": "Point", "coordinates": m.coord},
                "properties": {
                    "label": m.label,
                    "score": m.score,
                    "kind": format!("{:?}", m.kind).to_lowercase(),
                    "street": m.street,
                    "housenumber": m.housenumber,
                    "city": m.city,
                    "distance_m": m.distance_m,
                },
            })
        })
        .collect();
    serde_json::json!({"type": "FeatureCollection", "features": features}).to_string()
}

/// A searchable set of places extracted from an OSM extract.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Gazetteer {
    entries: Vec<Entry>,
    /// Inverted index: normalized token → entry ids carrying it.
    postings: HashMap<String, Vec<u32>>,
    /// Uniform grid over entry coordinates, for [`reverse`](Gazetteer::reverse).
    grid: HashMap<(i32, i32), Vec<u32>>,
    cell: f64,
    min_lon: f64,
    min_lat: f64,
}

/// 4-byte magic header for [`Gazetteer::to_bytes`].
const GAZ_MAGIC: &[u8; 4] = b"GAZ1";

/// A token that appears in a large share of entries carries almost no signal
/// but drags a huge posting list through scoring. Skip such tokens during
/// *candidate retrieval* (they still count when scoring a candidate found by a
/// rarer token), so `avenida` alone does not scan the whole gazetteer.
const RETRIEVAL_STOP_RATIO: f64 = 0.15;

/// Floor under the [`RETRIEVAL_STOP_RATIO`] cutoff. Without it, a small
/// gazetteer (one comuna, a test fixture) computes a cutoff of ~0 and skips
/// *every* token after the first, silently dropping the right answer whenever
/// it is only reachable through the second word of the query.
const MIN_POSTING_SCAN: usize = 1_000;

/// Cap on candidates pulled from postings before scoring. Retrieval walks
/// tokens rarest-first, so this truncates the long tail, not the good matches.
const MAX_CANDIDATES: usize = 20_000;

/// Weight of a query word matched only by an entry's comuna, relative to one
/// matched by its street or name. Low but non-zero: `Providencia 1234` with no
/// comma is genuinely ambiguous between the avenue and the comuna, so a
/// comuna-only hit stays in the running — it just cannot outrank the avenue.
const CITY_ONLY_CREDIT: f64 = 0.25;

/// Two ways carrying the same street name farther apart than this are treated
/// as different streets. Santiago repeats names across comunas (a "Los Leones"
/// in Providencia and another in Maipú); averaging them into one centroid puts
/// the answer on neither. Comfortably larger than the longest single avenue in
/// a metro area, so a genuine avenue split across dozens of ways still merges.
const STREET_MERGE_M: f64 = 6_000.0;

/// Bonus when an entry's name matches the query word-for-word with nothing left
/// over. Sized to outweigh the comuna bonus, so a place tagged with its comuna
/// cannot outrank the exactly-named place that lacks one.
const EXACT_NAME_BONUS: f64 = 0.4;

impl Gazetteer {
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entry(&self, i: usize) -> &Entry {
        &self.entries[i]
    }

    /// How many entries of each kind, for reporting after a build.
    pub fn counts(&self) -> (usize, usize, usize) {
        let mut c = (0, 0, 0);
        for e in &self.entries {
            match e.kind {
                EntryKind::House => c.0 += 1,
                EntryKind::Poi => c.1 += 1,
                EntryKind::Street => c.2 += 1,
            }
        }
        c
    }

    /// Forward geocode: free-text address or place name → ranked coordinates.
    ///
    /// Understands a trailing house number (`Providencia 1234`) and a comuna
    /// after a comma (`Providencia 1234, Providencia`). Returns at most `limit`
    /// matches, best first; empty when nothing scores above zero.
    pub fn search(&self, query: &str, limit: usize) -> Vec<Match> {
        let q = Query::parse(query);
        if q.tokens.is_empty() && q.number.is_none() {
            return Vec::new();
        }

        // --- Candidate retrieval -------------------------------------------
        // Walk query tokens rarest-first so the cap truncates the long tail.
        let max_posting =
            ((self.entries.len() as f64 * RETRIEVAL_STOP_RATIO) as usize).max(MIN_POSTING_SCAN);
        let mut by_rarity: Vec<&String> = q.tokens.iter().collect();
        by_rarity.sort_by_key(|t| self.postings.get(*t).map_or(usize::MAX, |p| p.len()));

        let mut candidates: HashSet<u32> = HashSet::new();
        for t in &by_rarity {
            let Some(posting) = self.postings.get(*t) else {
                continue;
            };
            // Skip a near-ubiquitous token unless it is all we have.
            if posting.len() > max_posting && !candidates.is_empty() {
                continue;
            }
            for &id in posting {
                candidates.insert(id);
                if candidates.len() >= MAX_CANDIDATES {
                    break;
                }
            }
            if candidates.len() >= MAX_CANDIDATES {
                break;
            }
        }

        // --- Scoring --------------------------------------------------------
        let mut scored: Vec<(f64, u32)> = candidates
            .into_iter()
            .filter_map(|id| {
                let s = self.score(&self.entries[id as usize], &q);
                (s > 0.0).then_some((s, id))
            })
            .collect();

        scored.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        scored.truncate(limit);
        scored
            .into_iter()
            .map(|(s, id)| Match::from_entry(&self.entries[id as usize], s, None))
            .collect()
    }

    /// Score one candidate against a parsed query. Range is roughly 0..2.
    fn score(&self, e: &Entry, q: &Query) -> f64 {
        // Base: what fraction of the query's words this entry accounts for.
        // A word matched only by the entry's comuna counts for much less than
        // one matched by its street or name — otherwise every address in
        // Providencia ties with the one actually on Avenida Providencia.
        let mut matched = 0usize;
        let mut city_only = 0usize;
        for t in &q.tokens {
            if e.tokens.contains(t) {
                matched += 1;
            } else if e.city_tokens.contains(t) {
                city_only += 1;
            }
        }
        if matched == 0 && city_only == 0 {
            return 0.0;
        }
        let effective = matched as f64 + CITY_ONLY_CREDIT * city_only as f64;
        let mut score = effective / q.tokens.len() as f64;

        // Reward a tight entry over a sprawling one that merely contains the
        // words: "clinica alemana" should beat "clinica alemana de santiago
        // centro medico apoquindo".
        score *= 0.7 + 0.3 * (matched as f64 / e.tokens.len().max(matched.max(1)) as f64);

        // The entry's name is *exactly* the query, no extra words: strong
        // evidence this is the place itself and not something named after it.
        // Without this, "Clínica Alemana" loses to "Estacionamiento de la
        // Clínica Alemana" whenever only the latter carries an `addr:city`.
        if matched == e.tokens.len() && matched == q.tokens.len() {
            score += EXACT_NAME_BONUS;
        }

        // House number: exact match is the strongest signal in the whole
        // ranking; a near miss on the same street still beats an unnumbered
        // hit, because OSM maps only a fraction of house numbers.
        match (q.number, e.number) {
            (Some(qn), Some(en)) if qn == en => score += 1.0,
            (Some(qn), Some(en)) => {
                let diff = qn.abs_diff(en) as f64;
                score += 0.35 / (1.0 + diff / 200.0);
            }
            // Query wants a number, entry has none: a street entry is still a
            // useful answer, a numberless POI much less so.
            (Some(_), None) if e.kind == EntryKind::Street => score += 0.15,
            _ => {}
        }

        // Comuna / city, when the query named one after a comma.
        if let Some(city) = &q.city {
            if e.city_tokens.is_empty() {
                score -= 0.05;
            } else if city
                .split_whitespace()
                .any(|w| e.city_tokens.contains(&expand_abbreviation(w)))
            {
                score += 0.4;
            } else {
                score -= 0.5;
            }
        }

        // Kind prior.
        score += match (q.number.is_some(), e.kind) {
            (true, EntryKind::House) => 0.15,
            (true, EntryKind::Street) => 0.05,
            (false, EntryKind::Poi) => 0.15,
            (false, EntryKind::Street) => 0.05,
            _ => 0.0,
        };

        score.max(0.0)
    }

    /// Reverse geocode: coordinate → nearest known place.
    ///
    /// Expanding-ring search over the same grid layout the routing index uses.
    /// Returns `None` if the gazetteer is empty or nothing lies within
    /// `max_m` metres.
    pub fn reverse(&self, point: [f64; 2], max_m: f64) -> Option<Match> {
        if self.entries.is_empty() {
            return None;
        }
        let gx = ((point[0] - self.min_lon) / self.cell).floor() as i32;
        let gy = ((point[1] - self.min_lat) / self.cell).floor() as i32;

        let mut best: Option<(f64, u32)> = None;
        let mut ring = 0i32;
        loop {
            let mut saw_any = false;
            for dx in -ring..=ring {
                for dy in -ring..=ring {
                    // Only the new perimeter each round.
                    if ring > 0 && dx.abs() != ring && dy.abs() != ring {
                        continue;
                    }
                    let Some(ids) = self.grid.get(&(gx + dx, gy + dy)) else {
                        continue;
                    };
                    saw_any = true;
                    for &id in ids {
                        let d = haversine(point, self.entries[id as usize].coord);
                        if best.is_none_or(|(bd, _)| d < bd) {
                            best = Some((d, id));
                        }
                    }
                }
            }

            // A hit in ring N can still be beaten by one in ring N+1 (the grid
            // is square, the metric is not), so always scan one ring past the
            // first hit before committing.
            if let Some((d, _)) = best {
                let ring_reach = (ring as f64) * self.cell * 111_320.0;
                if ring_reach > d {
                    break;
                }
            }
            ring += 1;
            // Give up once the ring is past the caller's tolerance, or once it
            // has swept a grid-sized area with nothing in it.
            let reach = (ring as f64) * self.cell * 111_320.0;
            if reach > max_m && best.is_none() {
                return None;
            }
            if ring > 512 || (!saw_any && ring > 64 && best.is_none()) {
                break;
            }
        }

        let (d, id) = best?;
        (d <= max_m).then(|| Match::from_entry(&self.entries[id as usize], 1.0, Some(d)))
    }

    /// Serialize to a compact binary blob, prefixed with a magic header.
    pub fn to_bytes(&self) -> Result<Vec<u8>, bincode::Error> {
        let mut out = GAZ_MAGIC.to_vec();
        bincode::serialize_into(&mut out, self)?;
        Ok(out)
    }

    /// Deserialize a blob produced by [`Gazetteer::to_bytes`]. Rejects a
    /// missing/foreign magic header with a clear error rather than bincode's
    /// opaque decode failure.
    pub fn from_bytes(bytes: &[u8]) -> Result<Gazetteer, GazDecodeError> {
        let body = bytes.strip_prefix(GAZ_MAGIC).ok_or_else(|| {
            GazDecodeError::BadMagic(String::from_utf8_lossy(&bytes[..bytes.len().min(4)]).into())
        })?;
        Ok(bincode::deserialize(body)?)
    }
}

#[derive(Debug, thiserror::Error)]
pub enum GazDecodeError {
    #[error("not a georoute gazetteer file (expected magic 'GAZ1', found '{0}')")]
    BadMagic(String),
    #[error("corrupt gazetteer file: {0}")]
    Bincode(#[from] bincode::Error),
}

// --- Query parsing -----------------------------------------------------------

/// A free-text query split into the parts that score differently.
#[derive(Debug, Default)]
struct Query {
    tokens: Vec<String>,
    number: Option<u32>,
    city: Option<String>,
}

impl Query {
    fn parse(raw: &str) -> Query {
        // A comma separates the address from the comuna, the usual Chilean
        // written form ("Av. Providencia 1234, Providencia").
        let (head, city) = match raw.split_once(',') {
            Some((h, c)) => {
                let c = normalize(c);
                (h, (!c.is_empty()).then_some(c))
            }
            None => (raw, None),
        };

        let mut tokens = Vec::new();
        let mut number = None;
        for t in tokenize(head) {
            // A bare run of digits is the house number, not a search word.
            // Take the last one: "ruta 68 km 15" should not read 68 as the
            // house number of a street called "km".
            if let Ok(n) = t.parse::<u32>() {
                number = Some(n);
                continue;
            }
            tokens.push(t);
        }
        Query {
            tokens,
            number,
            city,
        }
    }
}

// --- Normalization -----------------------------------------------------------

/// Fold to lowercase ASCII: strip Spanish accents and diaeresis, map `ñ` to
/// `n`, and reduce anything that is not alphanumeric to a space.
pub fn normalize(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        let c = match ch.to_ascii_lowercase() {
            'á' | 'à' | 'ä' | 'â' => 'a',
            'é' | 'è' | 'ë' | 'ê' => 'e',
            'í' | 'ì' | 'ï' | 'î' => 'i',
            'ó' | 'ò' | 'ö' | 'ô' => 'o',
            'ú' | 'ù' | 'ü' | 'û' => 'u',
            'ñ' => 'n',
            'ç' => 'c',
            other => {
                // `to_ascii_lowercase` leaves non-ASCII alone; fold the rest.
                let lower = other.to_lowercase().next().unwrap_or(other);
                match lower {
                    'á' | 'à' | 'ä' | 'â' => 'a',
                    'é' | 'è' | 'ë' | 'ê' => 'e',
                    'í' | 'ì' | 'ï' | 'î' => 'i',
                    'ó' | 'ò' | 'ö' | 'ô' => 'o',
                    'ú' | 'ù' | 'ü' | 'û' => 'u',
                    'ñ' => 'n',
                    l => l,
                }
            }
        };
        if c.is_ascii_alphanumeric() {
            out.push(c);
        } else if !out.ends_with(' ') {
            out.push(' ');
        }
    }
    out.trim().to_string()
}

/// Words that appear in a large fraction of Chilean street names and carry no
/// discriminating power. Dropped symmetrically from index and query.
const STOPWORDS: &[&str] = &["de", "del", "la", "el", "los", "las", "y", "a"];

/// Split into normalized search tokens: fold, expand the abbreviations Chilean
/// addresses are written with, and drop stopwords.
pub fn tokenize(s: &str) -> Vec<String> {
    normalize(s)
        .split_whitespace()
        .map(expand_abbreviation)
        .filter(|t| !t.is_empty() && !STOPWORDS.contains(&t.as_str()))
        .collect()
}

/// Expand the abbreviations that show up in Chilean addressing, so `Av.` and
/// `Avenida` index to the same token.
fn expand_abbreviation(t: &str) -> String {
    match t {
        "av" | "avda" | "avd" | "ave" | "avenida" => "avenida",
        "pje" | "psje" | "pje1" | "pasaje" => "pasaje",
        "cl" | "cll" | "calle" => "calle",
        "gral" | "grl" | "general" => "general",
        "pdte" | "pdta" | "presid" | "presidente" => "presidente",
        "dr" | "doctor" => "doctor",
        "dra" | "doctora" => "doctora",
        "sta" | "santa" => "santa",
        "sto" | "santo" => "santo",
        "sn" | "san" => "san",
        "prof" | "profesor" => "profesor",
        "cnel" | "coronel" => "coronel",
        "arz" | "arzobispo" => "arzobispo",
        "hno" | "hnos" | "hermanos" => "hermanos",
        "ntra" | "nuestra" => "nuestra",
        "cam" | "camino" => "camino",
        "ruta" => "ruta",
        // A lone house-number marker carries nothing once the digits are split
        // off ("N° 1234" → "n" + "1234").
        "n" | "no" | "nro" | "num" => "",
        other => other,
    }
    .to_string()
}

// --- Building from a PBF -----------------------------------------------------

/// Tag keys that make a named element a place worth indexing.
const POI_KEYS: &[&str] = &[
    "amenity",
    "shop",
    "office",
    "healthcare",
    "leisure",
    "tourism",
    "craft",
    "emergency",
    "place",
    "building",
];

/// What one pass-1 hit needs from pass 2.
struct PendingWay {
    refs: Vec<i64>,
    raw: RawTags,
}

#[derive(Default, Clone)]
struct RawTags {
    name: Option<String>,
    street: Option<String>,
    housenumber: Option<String>,
    city: Option<String>,
    is_poi: bool,
    is_street: bool,
}

impl RawTags {
    fn read<'a>(tags: impl Iterator<Item = (&'a str, &'a str)>) -> RawTags {
        let mut t = RawTags::default();
        let mut suburb = None;
        let mut highway = None;
        for (k, v) in tags {
            match k {
                "name" => t.name = Some(v.to_string()),
                "addr:street" => t.street = Some(v.to_string()),
                "addr:housenumber" => t.housenumber = Some(v.to_string()),
                "addr:city" => t.city = Some(v.to_string()),
                "addr:suburb" => suburb = Some(v.to_string()),
                "highway" => highway = Some(v.to_string()),
                // `building=yes` is scaffolding on half the map; it only
                // marks a POI when the thing also carries a name.
                k if POI_KEYS.contains(&k) && (k != "building" || v != "yes") => {
                    t.is_poi = true;
                }
                _ => {}
            }
        }
        // In Chile the comuna lands in `addr:city` or `addr:suburb`.
        t.city = t.city.or(suburb);
        t.is_poi &= t.name.is_some();
        // A named road is a street entry — but not a footpath or driveway,
        // which are named far less meaningfully.
        t.is_street = t.name.is_some()
            && highway
                .as_deref()
                .is_some_and(|h| !matches!(h, "footway" | "path" | "steps" | "service" | "track"));
        t
    }

    /// Does this carry anything the gazetteer wants?
    fn is_interesting(&self) -> bool {
        self.housenumber.is_some() || self.is_poi || self.is_street
    }
}

/// Build a [`Gazetteer`] from an OSM `.pbf` extract.
///
/// Two passes, mirroring [`graph_from_pbf`](crate::osm::graph_from_pbf): the
/// first collects address-bearing nodes outright (they carry their own
/// coordinate) and records which ways matter; the second resolves those ways'
/// node coordinates so each can be reduced to a centroid.
pub fn gazetteer_from_pbf<P: AsRef<Path>>(path: P) -> Result<Gazetteer, OsmError> {
    let path = path.as_ref();

    let mut entries: Vec<Entry> = Vec::new();
    let mut pending: Vec<PendingWay> = Vec::new();
    let mut needed: HashSet<i64> = HashSet::new();

    // --- Pass 1: address nodes outright, interesting ways deferred ----------
    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| match element {
        Element::Node(n) => {
            let t = RawTags::read(n.tags());
            if t.is_interesting() {
                push_entry(&mut entries, &t, [n.lon(), n.lat()]);
            }
        }
        Element::DenseNode(n) => {
            let t = RawTags::read(n.tags());
            if t.is_interesting() {
                push_entry(&mut entries, &t, [n.lon(), n.lat()]);
            }
        }
        Element::Way(w) => {
            let t = RawTags::read(w.tags());
            if !t.is_interesting() {
                return;
            }
            let refs: Vec<i64> = w.refs().collect();
            if refs.is_empty() {
                return;
            }
            for &r in &refs {
                needed.insert(r);
            }
            pending.push(PendingWay { refs, raw: t });
        }
        _ => {}
    })?;

    // --- Pass 2: coordinates for the deferred ways --------------------------
    let mut coords: HashMap<i64, [f64; 2]> = HashMap::with_capacity(needed.len());
    let reader = ElementReader::from_path(path)?;
    reader.for_each(|element| match element {
        Element::Node(n) if needed.contains(&n.id()) => {
            coords.insert(n.id(), [n.lon(), n.lat()]);
        }
        Element::DenseNode(n) if needed.contains(&n.id()) => {
            coords.insert(n.id(), [n.lon(), n.lat()]);
        }
        _ => {}
    })?;

    // Streets are merged across every way carrying the same name — one
    // "Avenida Providencia", not the 60 ways it is split into — but only when
    // those ways are actually near each other (see `STREET_MERGE_M`).
    let mut street_acc: HashMap<String, Vec<StreetCluster>> = HashMap::new();

    for p in pending {
        let pts: Vec<[f64; 2]> = p
            .refs
            .iter()
            .filter_map(|r| coords.get(r).copied())
            .collect();
        if pts.is_empty() {
            continue;
        }
        let c = centroid(&pts);

        // A way can be both (a named avenue tagged with an address); the
        // address reading wins, since it is the more specific answer.
        if p.raw.housenumber.is_some() || p.raw.is_poi {
            push_entry(&mut entries, &p.raw, c);
        } else if p.raw.is_street {
            let key = normalize(p.raw.name.as_deref().unwrap_or_default());
            let clusters = street_acc.entry(key).or_default();
            // Join the nearest cluster within range, else start a new one.
            match clusters
                .iter_mut()
                .filter(|cl| haversine(cl.centroid(), c) <= STREET_MERGE_M)
                .min_by(|a, b| haversine(a.centroid(), c).total_cmp(&haversine(b.centroid(), c)))
            {
                Some(cl) => cl.push(c, &p.raw),
                None => clusters.push(StreetCluster::new(c, p.raw.clone())),
            }
        }
    }

    for cluster in street_acc.into_values().flatten() {
        let c = cluster.centroid();
        let mut t = cluster.raw;
        t.is_street = true;
        t.is_poi = false;
        t.housenumber = None;
        push_entry(&mut entries, &t, c);
    }

    Ok(build_index(entries))
}

/// One caller-supplied place, for [`gazetteer_from_records`].
#[derive(Debug, Clone, Default)]
pub struct Record {
    pub name: Option<String>,
    pub street: Option<String>,
    pub housenumber: Option<String>,
    pub city: Option<String>,
    pub coord: [f64; 2],
}

/// Build a gazetteer from records the caller already holds, rather than from a
/// `.pbf`. Use this to make your own address list searchable with the same
/// ranking — a clinic registry, a customer file, an official street index —
/// either on its own or as a supplement to the OSM-derived one.
pub fn gazetteer_from_records(records: impl IntoIterator<Item = Record>) -> Gazetteer {
    let mut entries = Vec::new();
    for r in records {
        let t = RawTags {
            name: r.name,
            street: r.street,
            housenumber: r.housenumber,
            city: r.city,
            // A caller-supplied record with a name but no number is a place;
            // this mirrors how `push_entry` chooses a kind for OSM data.
            is_poi: true,
            is_street: false,
        };
        push_entry(&mut entries, &t, r.coord);
    }
    build_index(entries)
}

/// A run of same-named ways close enough to be one street.
struct StreetCluster {
    sum_lon: f64,
    sum_lat: f64,
    n: usize,
    raw: RawTags,
}

impl StreetCluster {
    fn new(c: [f64; 2], raw: RawTags) -> StreetCluster {
        StreetCluster {
            sum_lon: c[0],
            sum_lat: c[1],
            n: 1,
            raw,
        }
    }

    fn centroid(&self) -> [f64; 2] {
        [self.sum_lon / self.n as f64, self.sum_lat / self.n as f64]
    }

    fn push(&mut self, c: [f64; 2], raw: &RawTags) {
        self.sum_lon += c[0];
        self.sum_lat += c[1];
        self.n += 1;
        // Ways are tagged unevenly; keep the first comuna any of them names.
        if self.raw.city.is_none() {
            self.raw.city = raw.city.clone();
        }
    }
}

/// Turn one tag reading into an entry, choosing its kind.
fn push_entry(entries: &mut Vec<Entry>, t: &RawTags, coord: [f64; 2]) {
    let kind = if t.housenumber.is_some() {
        EntryKind::House
    } else if t.is_poi {
        EntryKind::Poi
    } else {
        EntryKind::Street
    };

    // "What" bag: the name and the street. The comuna goes in its own bag so
    // scoring can tell `Av. Providencia` (a street) from `…, Providencia`
    // (a comuna) — see `Entry::city_tokens`.
    let mut tokens = Vec::new();
    for src in [t.name.as_deref(), t.street.as_deref()]
        .into_iter()
        .flatten()
    {
        for tok in tokenize(src) {
            if !tokens.contains(&tok) {
                tokens.push(tok);
            }
        }
    }
    let mut city_tokens = Vec::new();
    for tok in t.city.as_deref().map(tokenize).unwrap_or_default() {
        if !city_tokens.contains(&tok) {
            city_tokens.push(tok);
        }
    }
    if tokens.is_empty() && city_tokens.is_empty() {
        return;
    }

    let number = t
        .housenumber
        .as_deref()
        .map(|h| h.trim_matches(|c: char| !c.is_ascii_digit()))
        .and_then(|h| h.parse::<u32>().ok());

    entries.push(Entry {
        kind,
        name: t.name.clone(),
        street: t.street.clone(),
        housenumber: t.housenumber.clone(),
        city: t.city.clone(),
        coord,
        tokens,
        city_tokens,
        number,
    });
}

fn centroid(pts: &[[f64; 2]]) -> [f64; 2] {
    let n = pts.len() as f64;
    let (mut lon, mut lat) = (0.0, 0.0);
    for p in pts {
        lon += p[0];
        lat += p[1];
    }
    [lon / n, lat / n]
}

/// Build the inverted index and the reverse-geocoding grid over finished entries.
fn build_index(entries: Vec<Entry>) -> Gazetteer {
    // Retrieval indexes both bags so a comuna-only query ("clinicas en
    // Vitacura") still finds candidates; telling the two apart is scoring's
    // job, not retrieval's.
    let mut postings: HashMap<String, Vec<u32>> = HashMap::new();
    for (i, e) in entries.iter().enumerate() {
        for t in e.tokens.iter().chain(&e.city_tokens) {
            let p = postings.entry(t.clone()).or_default();
            if p.last() != Some(&(i as u32)) {
                p.push(i as u32);
            }
        }
    }

    // Grid sized like the routing index: a handful of entries per cell.
    let (mut min_lon, mut min_lat) = (f64::INFINITY, f64::INFINITY);
    let (mut max_lon, mut max_lat) = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for e in &entries {
        min_lon = min_lon.min(e.coord[0]);
        min_lat = min_lat.min(e.coord[1]);
        max_lon = max_lon.max(e.coord[0]);
        max_lat = max_lat.max(e.coord[1]);
    }
    if entries.is_empty() {
        min_lon = 0.0;
        min_lat = 0.0;
        max_lon = 0.0;
        max_lat = 0.0;
    }
    let span = (max_lon - min_lon).max(max_lat - min_lat).max(1e-6);
    let cells_per_axis = ((entries.len() as f64 / 4.0).sqrt()).clamp(1.0, 2000.0);
    let cell = span / cells_per_axis;

    let mut grid: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
    for (i, e) in entries.iter().enumerate() {
        let gx = ((e.coord[0] - min_lon) / cell).floor() as i32;
        let gy = ((e.coord[1] - min_lat) / cell).floor() as i32;
        grid.entry((gx, gy)).or_default().push(i as u32);
    }

    Gazetteer {
        entries,
        postings,
        grid,
        cell,
        min_lon,
        min_lat,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tags(pairs: &[(&str, &str)]) -> RawTags {
        RawTags::read(pairs.iter().map(|(k, v)| (*k, *v)))
    }

    /// `(tag pairs, coordinate)` for one fixture entry.
    type Fixture<'a> = (&'a [(&'a str, &'a str)], [f64; 2]);

    fn gaz(items: &[Fixture<'_>]) -> Gazetteer {
        let mut entries = Vec::new();
        for (pairs, coord) in items {
            push_entry(&mut entries, &tags(pairs), *coord);
        }
        build_index(entries)
    }

    #[test]
    fn normalize_folds_accents_and_punctuation() {
        assert_eq!(normalize("Av. Providencia"), "av providencia");
        assert_eq!(normalize("Ñuñoa"), "nunoa");
        assert_eq!(normalize("O'Higgins"), "o higgins");
        assert_eq!(normalize("Vitacura, RM"), "vitacura rm");
    }

    #[test]
    fn tokenize_expands_abbreviations_and_drops_stopwords() {
        assert_eq!(tokenize("Av. Providencia"), vec!["avenida", "providencia"]);
        assert_eq!(
            tokenize("Avenida Providencia"),
            vec!["avenida", "providencia"]
        );
        // Abbreviated and spelled-out forms must land on the same tokens.
        assert_eq!(tokenize("Gral. Bustamante"), tokenize("General Bustamante"));
        // Stopwords carry no signal in Chilean street names.
        assert_eq!(tokenize("Camino de la Costa"), vec!["camino", "costa"]);
    }

    #[test]
    fn query_splits_off_house_number_and_comuna() {
        let q = Query::parse("Av. Providencia 1234, Providencia");
        assert_eq!(q.number, Some(1234));
        assert_eq!(q.city.as_deref(), Some("providencia"));
        assert_eq!(q.tokens, vec!["avenida", "providencia"]);
    }

    #[test]
    fn house_number_marker_is_not_a_search_token() {
        // "N° 1234" must not leave a stray "n" token behind.
        let q = Query::parse("Apoquindo N° 1234");
        assert_eq!(q.number, Some(1234));
        assert_eq!(q.tokens, vec!["apoquindo"]);
    }

    #[test]
    fn search_ranks_the_exact_house_number_first() {
        let g = gaz(&[
            (
                &[
                    ("addr:street", "Avenida Providencia"),
                    ("addr:housenumber", "1234"),
                ],
                [-70.61, -33.42],
            ),
            (
                &[
                    ("addr:street", "Avenida Providencia"),
                    ("addr:housenumber", "2500"),
                ],
                [-70.62, -33.42],
            ),
            (
                &[("name", "Avenida Providencia"), ("highway", "primary")],
                [-70.60, -33.42],
            ),
        ]);
        let hits = g.search("Av. Providencia 1234", 5);
        assert!(!hits.is_empty());
        assert_eq!(hits[0].housenumber.as_deref(), Some("1234"));
        assert_eq!(hits[0].coord, [-70.61, -33.42]);
    }

    #[test]
    fn search_falls_back_to_the_nearest_mapped_number() {
        // 1240 is not mapped; 1234 is much closer than 2500 and must win.
        let g = gaz(&[
            (
                &[
                    ("addr:street", "Avenida Providencia"),
                    ("addr:housenumber", "1234"),
                ],
                [-70.61, -33.42],
            ),
            (
                &[
                    ("addr:street", "Avenida Providencia"),
                    ("addr:housenumber", "2500"),
                ],
                [-70.62, -33.42],
            ),
        ]);
        let hits = g.search("Providencia 1240", 5);
        assert_eq!(hits[0].housenumber.as_deref(), Some("1234"));
    }

    #[test]
    fn comuna_disambiguates_a_repeated_street_name() {
        let g = gaz(&[
            (
                &[
                    ("addr:street", "Los Leones"),
                    ("addr:housenumber", "100"),
                    ("addr:city", "Providencia"),
                ],
                [-70.60, -33.42],
            ),
            (
                &[
                    ("addr:street", "Los Leones"),
                    ("addr:housenumber", "100"),
                    ("addr:city", "Maipú"),
                ],
                [-70.75, -33.51],
            ),
        ]);
        let hits = g.search("Los Leones 100, Maipú", 5);
        assert_eq!(hits[0].city.as_deref(), Some("Maipú"));
        assert_eq!(hits[0].coord, [-70.75, -33.51]);
    }

    #[test]
    fn search_finds_a_named_poi_without_a_number() {
        let g = gaz(&[
            (
                &[
                    ("name", "Clínica Alemana"),
                    ("amenity", "clinic"),
                    ("addr:city", "Vitacura"),
                ],
                [-70.59, -33.39],
            ),
            (
                &[("name", "Avenida Vitacura"), ("highway", "primary")],
                [-70.58, -33.39],
            ),
        ]);
        let hits = g.search("clinica alemana", 5);
        assert_eq!(hits[0].kind, EntryKind::Poi);
        assert_eq!(hits[0].coord, [-70.59, -33.39]);
    }

    /// Regression, from real RM data: a clinic whose only tie to "Vitacura" is
    /// its *comuna* outranked the address on Avenida Vitacura itself, because a
    /// single token bag let the comuna count as a street match. The clinic has
    /// the exact house number, so only the weaker comuna credit separates them.
    #[test]
    fn a_poi_in_a_comuna_does_not_outrank_the_like_named_avenue() {
        let g = gaz(&[
            (
                &[
                    ("name", "Fundación Oftalmológica Clínica Los Andes"),
                    ("amenity", "clinic"),
                    ("addr:housenumber", "5951"),
                    ("addr:city", "Vitacura"),
                ],
                [-70.5728, -33.3955],
            ),
            (
                &[
                    ("addr:street", "Avenida Vitacura"),
                    ("addr:housenumber", "5898"),
                    ("addr:city", "Vitacura"),
                ],
                [-70.5740, -33.3912],
            ),
        ]);
        let hits = g.search("Av. Vitacura 5951", 5);
        assert_eq!(hits[0].street.as_deref(), Some("Avenida Vitacura"));
    }

    /// Regression, from real RM data: `Av. Providencia 1234` correctly returns
    /// the building named "Normandie" that stands at that address — but a label
    /// showing only the name reads as a *different* street, making a right
    /// answer look wrong. The street must survive into the label.
    #[test]
    fn a_named_building_keeps_its_street_in_the_label() {
        let g = gaz(&[(
            &[
                ("name", "Normandie"),
                ("building", "yes"),
                ("addr:street", "Avenida Providencia"),
                ("addr:housenumber", "1234"),
                ("addr:city", "Providencia"),
            ],
            [-70.6211, -33.4290],
        )]);
        let hits = g.search("Av. Providencia 1234, Providencia", 5);
        assert_eq!(
            hits[0].label,
            "Normandie, Avenida Providencia 1234, Providencia"
        );
    }

    #[test]
    fn label_without_a_name_is_just_the_address() {
        let g = gaz(&[(
            &[
                ("addr:street", "Avenida Providencia"),
                ("addr:housenumber", "1232"),
                ("addr:city", "Providencia"),
            ],
            [-70.6211, -33.4290],
        )]);
        assert_eq!(
            g.search("Providencia 1232", 1)[0].label,
            "Avenida Providencia 1232, Providencia"
        );
    }

    /// Regression: merging every way with a given name into one centroid put
    /// repeated street names (a "Los Leones" in Providencia and another in
    /// Maipú, ~15 km apart) at a point on neither street.
    #[test]
    fn same_named_streets_far_apart_stay_separate() {
        let mut entries = Vec::new();
        // Simulate what `gazetteer_from_pbf` produces after clustering: two
        // clusters, not one averaged entry.
        let providencia = [-70.605, -33.421];
        let maipu = [-70.755, -33.511];
        assert!(haversine(providencia, maipu) > STREET_MERGE_M);
        for c in [providencia, maipu] {
            push_entry(
                &mut entries,
                &tags(&[("name", "Los Leones"), ("highway", "primary")]),
                c,
            );
        }
        let g = build_index(entries);
        let hits = g.search("Los Leones", 5);
        assert_eq!(hits.len(), 2);
        // Neither answer may be the midpoint of the two.
        let mid = [
            (providencia[0] + maipu[0]) / 2.0,
            (providencia[1] + maipu[1]) / 2.0,
        ];
        for h in &hits {
            assert!(haversine(h.coord, mid) > 1_000.0);
        }
    }

    /// Regression: the retrieval cutoff scales with gazetteer size, so a small
    /// one (a single-comuna extract, or a fixture) computed a cutoff of ~0 and
    /// skipped every token after the first. An entry reachable only through the
    /// query's *second* word then never entered scoring at all.
    #[test]
    fn retrieval_still_reaches_entries_via_a_later_query_word() {
        let g = gaz(&[
            (
                &[("name", "Panadería"), ("shop", "bakery")],
                [-70.60, -33.42],
            ),
            (&[("name", "Alemana"), ("shop", "bakery")], [-70.61, -33.43]),
        ]);
        // "alemana" is the second word and its posting is the longer one.
        let hits = g.search("Panadería Alemana", 5);
        assert_eq!(
            hits.len(),
            2,
            "both entries must be scored, not just the first"
        );
    }

    /// Regression, from real RM data: the clinic's *parking lot* outranked the
    /// clinic, because the parking lot happened to carry `addr:city` and the
    /// clinic did not. An exact name match has to beat that.
    #[test]
    fn a_place_outranks_something_merely_named_after_it() {
        let g = gaz(&[
            (
                &[
                    ("name", "Estacionamiento de la Clínica Alemana"),
                    ("amenity", "parking"),
                    ("addr:city", "Vitacura"),
                ],
                [-70.5728, -33.3936],
            ),
            (
                &[("name", "Clínica Alemana"), ("amenity", "clinic")],
                [-70.5726, -33.3920],
            ),
        ]);
        let hits = g.search("Clinica Alemana, Vitacura", 5);
        assert_eq!(hits[0].label, "Clínica Alemana");
    }

    #[test]
    fn search_returns_nothing_for_an_unknown_place() {
        let g = gaz(&[(
            &[("name", "Clínica Alemana"), ("amenity", "clinic")],
            [-70.59, -33.39],
        )]);
        assert!(g.search("zzzznotarealplace", 5).is_empty());
    }

    #[test]
    fn reverse_returns_the_nearest_entry() {
        let g = gaz(&[
            (
                &[("name", "Cerca"), ("amenity", "clinic")],
                [-70.6000, -33.4200],
            ),
            (
                &[("name", "Lejos"), ("amenity", "clinic")],
                [-70.7000, -33.5200],
            ),
        ]);
        let m = g.reverse([-70.6005, -33.4201], 5_000.0).unwrap();
        assert_eq!(m.label, "Cerca");
        assert!(m.distance_m.unwrap() < 100.0);
    }

    #[test]
    fn reverse_respects_its_distance_tolerance() {
        let g = gaz(&[(
            &[("name", "Lejos"), ("amenity", "clinic")],
            [-70.70, -33.52],
        )]);
        // ~10 km away, tolerance 500 m.
        assert!(g.reverse([-70.60, -33.42], 500.0).is_none());
    }

    #[test]
    fn building_yes_alone_is_not_a_poi() {
        // Half the buildings in OSM carry `building=yes` and nothing else;
        // indexing them as places would drown real POIs.
        let t = tags(&[("building", "yes")]);
        assert!(!t.is_interesting());
        // With an address it is still worth keeping, as a house.
        let t = tags(&[
            ("building", "yes"),
            ("addr:housenumber", "12"),
            ("addr:street", "X"),
        ]);
        assert!(t.is_interesting());
    }

    #[test]
    fn service_roads_and_footpaths_are_not_street_entries() {
        assert!(!tags(&[("name", "Acceso"), ("highway", "service")]).is_street);
        assert!(!tags(&[("name", "Sendero"), ("highway", "footway")]).is_street);
        assert!(tags(&[("name", "Avenida Providencia"), ("highway", "primary")]).is_street);
    }

    #[test]
    fn round_trips_through_bytes() {
        let g = gaz(&[(
            &[
                ("addr:street", "Avenida Providencia"),
                ("addr:housenumber", "1234"),
            ],
            [-70.61, -33.42],
        )]);
        let bytes = g.to_bytes().unwrap();
        let g2 = Gazetteer::from_bytes(&bytes).unwrap();
        assert_eq!(g2.len(), g.len());
        assert_eq!(g2.search("Providencia 1234", 1)[0].coord, [-70.61, -33.42]);
    }

    #[test]
    fn rejects_a_file_that_is_not_a_gazetteer() {
        assert!(matches!(
            Gazetteer::from_bytes(b"GRT3xxxx"),
            Err(GazDecodeError::BadMagic(_))
        ));
    }
}
