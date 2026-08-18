//! `georoute-server` — an HTTP service that preloads the graph (and optional
//! contraction hierarchy) once and answers routing, isochrone, matrix and
//! accessibility queries over JSON. This is where CH preprocessing pays off:
//! the heavy data is loaded a single time and amortized over many fast queries.
//!
//! Endpoints:
//!   GET  /health
//!   GET  /route?from=lon,lat&to=lon,lat[&metric=time|distance][&ch=true]
//!   GET  /isochrone?from=lon,lat&minutes=10,20,30
//!   POST /matrix         {"origins":[[lon,lat],...],"destinations":[[lon,lat],...]}
//!   POST /access         {"demand":[[lon,lat,pop],...],"supply":[[lon,lat,cap],...],"minutes":30}
//!   GET  /geocode?q=Av. Providencia 1234, Providencia[&limit=5]   (needs --gazetteer)
//!   GET  /reverse?at=lon,lat[&max_m=1000]                         (needs --gazetteer)

use std::fs;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use axum::extract::{Query, State};
use axum::http::{StatusCode, header};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use clap::Parser;
use serde::{Deserialize, Serialize};
use serde_json::json;
use tower_http::cors::CorsLayer;

use georoute_core::accessibility::{Decay, od_matrix, snap_places_indexed, two_sfca_decay};
use georoute_core::algo::{Metric, route_snapped, seeds_for, targets_for};
use georoute_core::ch::{ChScratch, StoredCh};
use georoute_core::geocode::{Gazetteer, matches_to_geojson};
use georoute_core::index::SpatialIndex;
use georoute_core::isochrone::{isochrones, isochrones_to_geojson};
use georoute_core::{Graph, endpoint_node, path_from_nodes, path_to_geojson};

#[derive(Parser)]
#[command(
    name = "georoute-server",
    about = "HTTP routing & accessibility server"
)]
struct Args {
    /// Graph file from `georoute build`.
    graph: PathBuf,
    /// Optional contraction hierarchy (.chg) to accelerate /route.
    #[arg(long)]
    ch: Option<PathBuf>,
    /// Optional address gazetteer (.gaz) enabling /geocode and /reverse.
    #[arg(long)]
    gazetteer: Option<PathBuf>,
    /// Address to bind, e.g. 127.0.0.1:8080.
    #[arg(long, default_value = "127.0.0.1:8080")]
    bind: String,
}

/// Shared, read-only engine state plus a pool of reusable query scratch buffers.
struct AppState {
    g: Graph,
    idx: SpatialIndex,
    ch: Option<StoredCh>,
    ch_label: &'static str,
    gaz: Option<Gazetteer>,
    scratch_n: usize,
    pool: Mutex<Vec<ChScratch>>,
}

impl AppState {
    fn checkout(&self) -> ChScratch {
        self.pool
            .lock()
            .unwrap()
            .pop()
            .unwrap_or_else(|| ChScratch::new(self.scratch_n))
    }
    fn checkin(&self, s: ChScratch) {
        let mut p = self.pool.lock().unwrap();
        if p.len() < 64 {
            p.push(s);
        }
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let args = Args::parse();

    eprintln!("Loading graph {}...", args.graph.display());
    let g = Graph::from_bytes(&fs::read(&args.graph)?)?;
    let idx = SpatialIndex::build(&g);
    eprintln!(
        "  {} nodes, {} edges, {} segments",
        g.num_nodes(),
        g.num_edges(),
        idx.len()
    );

    let (ch, scratch_n, ch_label) = match &args.ch {
        Some(p) => {
            eprintln!("Loading CH {}...", p.display());
            let s = StoredCh::from_bytes(&fs::read(p)?)?;
            match &s {
                StoredCh::Node(_) => (Some(s), g.num_nodes(), "node"),
                StoredCh::Turn(_) => (Some(s), g.num_edges(), "turn"),
            }
        }
        None => (None, g.num_nodes(), "none"),
    };

    let gaz = match &args.gazetteer {
        Some(p) => {
            eprintln!("Loading gazetteer {}...", p.display());
            let gz = Gazetteer::from_bytes(&fs::read(p)?)?;
            let (h, poi, st) = gz.counts();
            eprintln!("  {h} addresses, {poi} places, {st} streets");
            Some(gz)
        }
        None => None,
    };

    let state = Arc::new(AppState {
        g,
        idx,
        ch,
        ch_label,
        gaz,
        scratch_n,
        pool: Mutex::new(Vec::new()),
    });

    let app = build_app(state);

    let listener = tokio::net::TcpListener::bind(&args.bind).await?;
    println!(
        "georoute-server listening on http://{} (CH: {ch_label})",
        args.bind
    );
    axum::serve(listener, app)
        .with_graceful_shutdown(shutdown_signal())
        .await?;
    Ok(())
}

/// Wire every route onto `state`. Split out from `main` so handler tests can
/// build the same router over an in-memory graph, with `tower::ServiceExt::
/// oneshot`, instead of only being exercisable by starting a real listener.
fn build_app(state: Arc<AppState>) -> Router {
    Router::new()
        .route("/health", get(health))
        .route("/route", get(route))
        .route("/isochrone", get(isochrone))
        .route("/matrix", post(matrix))
        .route("/access", post(access))
        .route("/geocode", get(geocode))
        .route("/reverse", get(reverse))
        .layer(CorsLayer::permissive()) // a browser map (Leaflet/MapLibre) is *the* use case
        .with_state(state)
}

/// Resolves on Ctrl-C or, on Unix, `SIGTERM` — letting in-flight requests
/// finish instead of the process (and any client connection) being cut off
/// mid-response when the container/systemd/orchestrator asks it to stop.
async fn shutdown_signal() {
    let ctrl_c = async {
        tokio::signal::ctrl_c()
            .await
            .expect("failed to install Ctrl+C handler");
    };

    #[cfg(unix)]
    let terminate = async {
        tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())
            .expect("failed to install SIGTERM handler")
            .recv()
            .await;
    };
    #[cfg(not(unix))]
    let terminate = std::future::pending::<()>();

    tokio::select! {
        () = ctrl_c => {},
        () = terminate => {},
    }
    eprintln!("shutdown signal received, draining in-flight requests...");
}

// --- handlers --------------------------------------------------------------

async fn health(State(st): State<Arc<AppState>>) -> Json<serde_json::Value> {
    Json(json!({
        "status": "ok",
        "profile": st.g.profile,
        "nodes": st.g.num_nodes(),
        "edges": st.g.num_edges(),
        "segments": st.idx.len(),
        "turn_restrictions": st.g.has_restrictions(),
        "ch": st.ch_label,
        // Lets a client tell "geocoding is off" from "the address was not
        // found" without having to probe /geocode first.
        "geocoding": st.gaz.is_some(),
        "gazetteer_entries": st.gaz.as_ref().map(|g| g.len()),
    }))
}

#[derive(Deserialize)]
struct RouteQ {
    from: String,
    to: String,
    metric: Option<String>,
    ch: Option<bool>,
}

async fn route(
    State(st): State<Arc<AppState>>,
    Query(q): Query<RouteQ>,
) -> Result<Response, ApiError> {
    let from = parse_coord(&q.from)?;
    let to = parse_coord(&q.to)?;
    let metric = parse_metric(q.metric.as_deref())?;
    let want_ch = q.ch.unwrap_or(false);

    // The search itself (Dijkstra/A*/CH query) is CPU-bound; run it off the
    // async worker thread so one slow query can't stall every other request.
    let st2 = st.clone();
    let path = tokio::task::spawn_blocking(move || -> Result<_, ApiError> {
        let o = st2
            .idx
            .snap(from)
            .ok_or_else(|| bad("origin is not near any road"))?;
        let d = st2
            .idx
            .snap(to)
            .ok_or_else(|| bad("destination is not near any road"))?;
        let ch = if want_ch { st2.ch.as_ref() } else { None };
        if let Some(stored) = ch
            && q.metric.is_some()
            && metric != stored.metric()
        {
            return Err(bad(format!(
                "metric={metric:?} was requested, but the loaded CH was built for {:?}; drop \
                 &metric or load a CH built with that metric",
                stored.metric()
            )));
        }
        let path = match ch {
            Some(StoredCh::Node(ch)) => {
                // Seed both segment endpoints with their partial cost in,
                // like `route_snapped`, instead of rounding to the single
                // nearest vertex at zero cost.
                let seeds = seeds_for(&st2.idx, &o);
                let targets = targets_for(&st2.idx, &d);
                let scalar = |&(n, t, l): &(u32, f64, f64)| {
                    (
                        n,
                        if ch.metric() == Metric::Distance {
                            l
                        } else {
                            t
                        },
                    )
                };
                let srcs: Vec<(u32, f64)> = seeds.iter().map(scalar).collect();
                let dsts: Vec<(u32, f64)> = targets.iter().map(scalar).collect();
                let mut s = st2.checkout();
                let r = ch.query_multi(&mut s, &srcs, &dsts);
                st2.checkin(s);
                let (_, nodes) = r.ok_or_else(not_found)?;
                path_from_nodes(&st2.g, &o, &d, &seeds, &targets, ch.metric(), &nodes)
            }
            Some(StoredCh::Turn(t)) => {
                let mut s = st2.checkout();
                let r = t.route(&st2.g, &st2.idx, &mut s, &o, &d);
                st2.checkin(s);
                r.ok_or_else(not_found)?
            }
            None => {
                let turns = st2.g.has_restrictions();
                route_snapped(&st2.g, &st2.idx, &o, &d, true, turns, metric)
                    .ok_or_else(not_found)?
            }
        };
        Ok(path)
    })
    .await
    .map_err(task_panicked)??;

    Ok(geojson(path_to_geojson(&st.g, &path)))
}

#[derive(Deserialize)]
struct IsoQ {
    from: String,
    minutes: String,
}

async fn isochrone(
    State(st): State<Arc<AppState>>,
    Query(q): Query<IsoQ>,
) -> Result<Response, ApiError> {
    let from = parse_coord(&q.from)?;
    let cutoffs: Vec<f64> = q
        .minutes
        .split(',')
        .map(|m| m.trim().parse::<f64>().map(|v| v * 60.0))
        .collect::<Result<_, _>>()
        .map_err(|_| bad("invalid minutes list"))?;
    if cutoffs.iter().any(|c| !c.is_finite() || *c < 0.0) {
        return Err(bad("minutes must be finite and non-negative"));
    }
    if cutoffs.len() > MAX_ISOCHRONE_CUTOFFS {
        return Err(bad(format!(
            "too many minute cutoffs ({}); max {MAX_ISOCHRONE_CUTOFFS} per request",
            cutoffs.len()
        )));
    }

    // The one-to-all search behind isochrones scans the whole reachable
    // subgraph; keep it off the async worker thread.
    let st2 = st.clone();
    let body = tokio::task::spawn_blocking(move || -> Result<_, ApiError> {
        let o = st2
            .idx
            .snap(from)
            .ok_or_else(|| bad("origin is not near any road"))?;
        let src = endpoint_node(&st2.idx, &o);
        let isos = isochrones(&st2.g, src, &cutoffs);
        Ok(isochrones_to_geojson(&isos))
    })
    .await
    .map_err(task_panicked)??;

    Ok(geojson(body))
}

#[derive(Deserialize)]
struct MatrixReq {
    origins: Vec<[f64; 2]>,
    destinations: Vec<[f64; 2]>,
}

#[derive(Serialize)]
struct MatrixResp {
    /// Travel times in minutes; `null` where unreachable.
    minutes: Vec<Vec<Option<f64>>>,
}

async fn matrix(
    State(st): State<Arc<AppState>>,
    Json(req): Json<MatrixReq>,
) -> Result<Json<MatrixResp>, ApiError> {
    // Cost is dominated by one full-graph one-to-all search per origin
    // (rayon-parallelized inside `od_matrix`, but still CPU-bound); cap the
    // fan-out before doing any work.
    if req.origins.len() > MAX_SEARCH_SOURCES {
        return Err(bad(format!(
            "too many origins ({}); max {MAX_SEARCH_SOURCES} per request",
            req.origins.len()
        )));
    }
    if req.origins.len().saturating_mul(req.destinations.len()) > MAX_MATRIX_CELLS {
        return Err(bad(format!(
            "origins × destinations ({} × {}) exceeds the {MAX_MATRIX_CELLS}-cell cap per request",
            req.origins.len(),
            req.destinations.len()
        )));
    }
    validate_coords(&req.origins)?;
    validate_coords(&req.destinations)?;

    let st2 = st.clone();
    let minutes = tokio::task::spawn_blocking(move || -> Result<_, ApiError> {
        let (origins, _) = snap_places_indexed(&st2.idx, labeled(&req.origins), f64::INFINITY);
        let (dests, _) = snap_places_indexed(&st2.idx, labeled(&req.destinations), f64::INFINITY);
        if origins.is_empty() || dests.is_empty() {
            return Err(bad("origins and destinations must be non-empty"));
        }
        let m = od_matrix(&st2.g, &origins, &dests);
        Ok(m.iter()
            .map(|row| {
                row.iter()
                    .map(|&s| s.is_finite().then_some(s / 60.0))
                    .collect()
            })
            .collect())
    })
    .await
    .map_err(task_panicked)??;

    Ok(Json(MatrixResp { minutes }))
}

#[derive(Deserialize)]
struct AccessReq {
    /// Demand points `[lon, lat, population]`.
    demand: Vec<[f64; 3]>,
    /// Supply points `[lon, lat, capacity]`.
    supply: Vec<[f64; 3]>,
    minutes: f64,
    #[serde(default = "default_snap")]
    max_snap: f64,
    /// Distance decay: `step` (default, binary catchment), `gaussian`
    /// (E2SFCA) or `linear`. Mirrors the CLI's `access --decay`.
    decay: Option<String>,
}
fn default_snap() -> f64 {
    2000.0
}

#[derive(Serialize)]
struct AccessScoreJson {
    lon: f64,
    lat: f64,
    access: f64,
}

async fn access(
    State(st): State<Arc<AppState>>,
    Json(req): Json<AccessReq>,
) -> Result<Json<Vec<AccessScoreJson>>, ApiError> {
    // 2SFCA runs one full-graph search per supply point; cap the fan-out
    // before doing any work (see `MAX_SEARCH_SOURCES`).
    if req.supply.len() > MAX_SEARCH_SOURCES {
        return Err(bad(format!(
            "too many supply points ({}); max {MAX_SEARCH_SOURCES} per request",
            req.supply.len()
        )));
    }
    if req.supply.len().saturating_mul(req.demand.len()) > MAX_ACCESS_CELLS {
        return Err(bad(format!(
            "supply × demand ({} × {}) exceeds the {MAX_ACCESS_CELLS}-cell cap per request",
            req.supply.len(),
            req.demand.len()
        )));
    }
    if !req.minutes.is_finite() || req.minutes <= 0.0 {
        return Err(bad(format!(
            "minutes must be finite and positive: {}",
            req.minutes
        )));
    }
    validate_valued_coords(&req.demand)?;
    validate_valued_coords(&req.supply)?;

    let decay = parse_decay(req.decay.as_deref())?;
    let st2 = st.clone();
    let scores = tokio::task::spawn_blocking(move || -> Result<_, ApiError> {
        let (demand, _) = snap_places_indexed(&st2.idx, valued(&req.demand), req.max_snap);
        let (supply, _) = snap_places_indexed(&st2.idx, valued(&req.supply), req.max_snap);
        if demand.is_empty() || supply.is_empty() {
            return Err(bad(
                "need at least one demand and one supply point after snapping",
            ));
        }
        Ok(two_sfca_decay(
            &st2.g,
            &demand,
            &supply,
            req.minutes * 60.0,
            decay,
        ))
    })
    .await
    .map_err(task_panicked)??;

    Ok(Json(
        scores
            .into_iter()
            .map(|s| AccessScoreJson {
                lon: s.coord[0],
                lat: s.coord[1],
                access: s.access,
            })
            .collect(),
    ))
}

/// Cap on `/geocode` results per request — the ranking is only meaningful for
/// the head of the list, and a huge `limit` just serializes noise.
const MAX_GEOCODE_LIMIT: usize = 50;

/// Widest radius `/reverse` will sweep. Beyond a few km the "nearest address"
/// stops being a useful answer and the grid walk gets expensive.
const MAX_REVERSE_M: f64 = 20_000.0;

#[derive(Deserialize)]
struct GeocodeQ {
    q: String,
    limit: Option<usize>,
}

/// Forward geocode: `?q=Av. Providencia 1234, Providencia` → GeoJSON points,
/// best match first. Needs the server to have been started with `--gazetteer`.
async fn geocode(
    State(st): State<Arc<AppState>>,
    Query(q): Query<GeocodeQ>,
) -> Result<Response, ApiError> {
    let gaz = st.gaz.as_ref().ok_or_else(no_gazetteer)?;
    if q.q.trim().is_empty() {
        return Err(bad("q must not be empty"));
    }
    let limit = q.limit.unwrap_or(5).clamp(1, MAX_GEOCODE_LIMIT);
    Ok(geojson(matches_to_geojson(&gaz.search(&q.q, limit))))
}

#[derive(Deserialize)]
struct ReverseQ {
    at: String,
    max_m: Option<f64>,
}

/// Reverse geocode: `?at=lon,lat` → the nearest known address or place, as a
/// GeoJSON `FeatureCollection` (empty when nothing is within `max_m`).
async fn reverse(
    State(st): State<Arc<AppState>>,
    Query(q): Query<ReverseQ>,
) -> Result<Response, ApiError> {
    let gaz = st.gaz.as_ref().ok_or_else(no_gazetteer)?;
    let at = parse_coord(&q.at)?;
    let max_m = q.max_m.unwrap_or(1_000.0);
    if !max_m.is_finite() || max_m <= 0.0 {
        return Err(bad(format!("max_m must be finite and positive: {max_m}")));
    }
    let hits: Vec<_> = gaz
        .reverse(at, max_m.min(MAX_REVERSE_M))
        .into_iter()
        .collect();
    Ok(geojson(matches_to_geojson(&hits)))
}

/// Both geocoding routes exist unconditionally so the API surface does not
/// change shape with configuration; without a gazetteer they say so plainly
/// instead of 404-ing as if the endpoint were unknown.
fn no_gazetteer() -> ApiError {
    (
        StatusCode::SERVICE_UNAVAILABLE,
        "geocoding is not enabled: start georoute-server with --gazetteer <file.gaz>".into(),
    )
}

// --- helpers ---------------------------------------------------------------

type ApiError = (StatusCode, String);

fn bad(msg: impl Into<String>) -> ApiError {
    (StatusCode::BAD_REQUEST, msg.into())
}
fn not_found() -> ApiError {
    (
        StatusCode::NOT_FOUND,
        "no route found between the given points".into(),
    )
}
fn internal(msg: impl Into<String>) -> ApiError {
    (StatusCode::INTERNAL_SERVER_ERROR, msg.into())
}

/// A blocking-task join failure only happens if the closure panicked; map it
/// to a 500 instead of losing the panic message.
fn task_panicked(_: tokio::task::JoinError) -> ApiError {
    internal("internal error: computation task panicked")
}

/// `/matrix` and `/access` run one full-graph search per origin/supply point
/// (parallelized with rayon, but still CPU-bound work run inside a
/// [`tokio::task::spawn_blocking`]). Cap that fan-out so one oversized
/// request can't tie up every worker thread for the whole process.
const MAX_SEARCH_SOURCES: usize = 2_000;

/// `/matrix`'s response scales with the *product* of the two point counts, not
/// just the side bounded by [`MAX_SEARCH_SOURCES`] — a request with few origins
/// but a huge destinations list (uncapped otherwise) can serialize gigabytes of
/// JSON from one small POST body. Here the cells *are* the response, so the cap
/// stays tight.
const MAX_MATRIX_CELLS: usize = 1_000_000;

/// `/access` also scales with `supply × demand`, but those cells are internal
/// scratch (`Vec<f64>` per supply point), *not* the response — which is only
/// `O(demand)` scores. One cell is 8 bytes, so this bound is ~160 MB of
/// transient scratch, and the search fan-out that dominates runtime is already
/// capped by [`MAX_SEARCH_SOURCES`].
///
/// It is deliberately far looser than [`MAX_MATRIX_CELLS`]: a real 2SFCA run
/// covers every census block in a metro area (~50k for Chile's Región
/// Metropolitana) against every service point, and the old shared 1M-cell cap
/// rejected anything past ~19 service points.
const MAX_ACCESS_CELLS: usize = 20_000_000;

/// `/isochrone` re-filters all of `g.num_nodes()` and runs a convex-hull
/// computation *per cutoff* — unlike `/matrix`/`/access`, nothing bounded how
/// many cutoffs a `minutes=` list could carry.
const MAX_ISOCHRONE_CUTOFFS: usize = 50;

fn geojson(body: String) -> Response {
    ([(header::CONTENT_TYPE, "application/json")], body).into_response()
}

fn parse_coord(s: &str) -> Result<[f64; 2], ApiError> {
    let p: Vec<&str> = s.split(',').collect();
    if p.len() != 2 {
        return Err(bad(format!("coordinate must be 'lon,lat', got '{s}'")));
    }
    let lon: f64 = p[0].trim().parse().map_err(|_| bad("bad longitude"))?;
    let lat: f64 = p[1].trim().parse().map_err(|_| bad("bad latitude"))?;
    validate_lon_lat(lon, lat)?;
    Ok([lon, lat])
}

/// Reject a non-finite or out-of-range `[lon, lat]` pair. `/route` and
/// `/isochrone` already go through this via [`parse_coord`]; `/matrix` and
/// `/access` take raw `[f64; N]` arrays straight from JSON and must call this
/// explicitly for every point before snapping — an out-of-range-but-finite
/// value (e.g. `1e20`) sails through `serde_json` and can overflow the
/// spatial index's grid arithmetic downstream.
fn validate_lon_lat(lon: f64, lat: f64) -> Result<(), ApiError> {
    if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
        return Err(bad(format!("longitude out of range: {lon}")));
    }
    if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
        return Err(bad(format!("latitude out of range: {lat}")));
    }
    Ok(())
}

fn validate_coords(points: &[[f64; 2]]) -> Result<(), ApiError> {
    for p in points {
        validate_lon_lat(p[0], p[1])?;
    }
    Ok(())
}

fn validate_valued_coords(points: &[[f64; 3]]) -> Result<(), ApiError> {
    for p in points {
        validate_lon_lat(p[0], p[1])?;
    }
    Ok(())
}

fn parse_metric(m: Option<&str>) -> Result<Metric, ApiError> {
    match m {
        None | Some("time") | Some("fastest") => Ok(Metric::Time),
        Some("distance") | Some("shortest") => Ok(Metric::Distance),
        Some(other) => Err(bad(format!("unknown metric '{other}'"))),
    }
}

fn parse_decay(d: Option<&str>) -> Result<Decay, ApiError> {
    match d {
        None | Some("step") | Some("binary") => Ok(Decay::Step),
        Some("gaussian") | Some("e2sfca") => Ok(Decay::Gaussian),
        Some("linear") => Ok(Decay::Linear),
        Some(other) => Err(bad(format!(
            "unknown decay '{other}' (use step, gaussian or linear)"
        ))),
    }
}

fn labeled(pts: &[[f64; 2]]) -> Vec<(String, [f64; 2], f64)> {
    pts.iter()
        .enumerate()
        .map(|(i, &c)| (i.to_string(), c, 1.0))
        .collect()
}
fn valued(pts: &[[f64; 3]]) -> Vec<(String, [f64; 2], f64)> {
    pts.iter()
        .enumerate()
        .map(|(i, &c)| (i.to_string(), [c[0], c[1]], c[2]))
        .collect()
}

#[cfg(test)]
mod tests {
    use axum::body::Body;
    use axum::http::Request;
    use georoute_core::graph::{Graph, RawEdge};
    use http_body_util::BodyExt;
    use tower::ServiceExt;

    use super::*;

    /// A tiny bidirectional square graph (mirrors `graph::tests::square_graph`)
    /// wrapped in a real `AppState`, so handlers run over an actual `Graph`/
    /// `SpatialIndex` instead of needing a `.grt` file on disk.
    fn test_state() -> Arc<AppState> {
        let coords = vec![[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
        let osm_ids = vec![10, 11, 12, 13];
        let mk = |from, to, t| RawEdge::new(from, to, t, t * 10.0, 0);
        let edges = vec![
            mk(0, 1, 1.0),
            mk(1, 0, 1.0),
            mk(1, 2, 1.0),
            mk(2, 1, 1.0),
            mk(2, 3, 1.0),
            mk(3, 2, 1.0),
            mk(3, 0, 2.0),
            mk(0, 3, 2.0),
        ];
        let g = Graph::from_edges(coords, osm_ids, edges, "test".into());
        let idx = SpatialIndex::build(&g);
        Arc::new(AppState {
            g,
            idx,
            ch: None,
            ch_label: "none",
            gaz: None,
            scratch_n: 0,
            pool: Mutex::new(Vec::new()),
        })
    }

    /// Same graph as [`test_state`], but with a node-based CH built under
    /// the default (Time) metric — for exercising the `ch=true&metric=...`
    /// mismatch check.
    fn test_state_with_ch() -> Arc<AppState> {
        use georoute_core::ch::Ch;
        let coords = vec![[0.0, 1.0], [1.0, 1.0], [1.0, 0.0], [0.0, 0.0]];
        let osm_ids = vec![10, 11, 12, 13];
        let mk = |from, to, t| RawEdge::new(from, to, t, t * 10.0, 0);
        let edges = vec![
            mk(0, 1, 1.0),
            mk(1, 0, 1.0),
            mk(1, 2, 1.0),
            mk(2, 1, 1.0),
            mk(2, 3, 1.0),
            mk(3, 2, 1.0),
            mk(3, 0, 2.0),
            mk(0, 3, 2.0),
        ];
        let g = Graph::from_edges(coords, osm_ids, edges, "test".into());
        let idx = SpatialIndex::build(&g);
        let ch = Ch::build(&g, Metric::Time);
        let scratch_n = g.num_nodes();
        Arc::new(AppState {
            g,
            idx,
            gaz: None,
            ch: Some(StoredCh::Node(ch)),
            ch_label: "node",
            scratch_n,
            pool: Mutex::new(Vec::new()),
        })
    }

    async fn json_body(resp: Response) -> serde_json::Value {
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        serde_json::from_slice(&bytes).unwrap()
    }

    fn get(uri: &str) -> Request<Body> {
        Request::builder().uri(uri).body(Body::empty()).unwrap()
    }
    fn post_json(uri: &str, body: serde_json::Value) -> Request<Body> {
        Request::builder()
            .method("POST")
            .uri(uri)
            .header("content-type", "application/json")
            .body(Body::from(body.to_string()))
            .unwrap()
    }

    #[tokio::test]
    async fn health_reports_graph_size() {
        let app = build_app(test_state());
        let resp = app.oneshot(get("/health")).await.unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let json = json_body(resp).await;
        assert_eq!(json["nodes"], 4);
        assert_eq!(json["edges"], 8);
        assert_eq!(json["ch"], "none");
    }

    #[tokio::test]
    async fn cors_layer_allows_any_origin() {
        // The stated use case is a browser map on another origin — without
        // the CORS layer this header would be absent and the browser would
        // refuse the response.
        let app = build_app(test_state());
        let req = Request::builder()
            .uri("/health")
            .header("origin", "http://example.com")
            .body(Body::empty())
            .unwrap();
        let resp = app.oneshot(req).await.unwrap();
        assert_eq!(
            resp.headers().get("access-control-allow-origin").unwrap(),
            "*"
        );
    }

    #[tokio::test]
    async fn route_returns_a_geojson_feature() {
        let app = build_app(test_state());
        let resp = app
            .oneshot(get("/route?from=0.0,1.0&to=1.0,0.0"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        let text = std::str::from_utf8(&bytes).unwrap();
        assert!(text.contains(r#""type":"Feature""#), "{text}");
        assert!(text.contains(r#""type":"LineString""#), "{text}");
    }

    #[tokio::test]
    async fn route_rejects_an_out_of_range_coordinate() {
        let app = build_app(test_state());
        let resp = app
            .oneshot(get("/route?from=999,999&to=1,0"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn route_rejects_a_metric_mismatch_with_the_loaded_ch() {
        // The CH was built under Time; explicitly asking for Distance while
        // using it must error instead of silently returning a time-shortest
        // route for a distance-shortest request.
        let app = build_app(test_state_with_ch());
        let resp = app
            .oneshot(get(
                "/route?from=0.0,1.0&to=1.0,0.0&ch=true&metric=distance",
            ))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn route_accepts_a_matching_metric_with_ch() {
        let app = build_app(test_state_with_ch());
        let resp = app
            .oneshot(get("/route?from=0.0,1.0&to=1.0,0.0&ch=true&metric=time"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
    }

    #[tokio::test]
    async fn isochrone_returns_a_feature_collection() {
        let app = build_app(test_state());
        let resp = app
            .oneshot(get("/isochrone?from=0.0,1.0&minutes=1,2"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        let text = std::str::from_utf8(&bytes).unwrap();
        assert!(text.contains(r#""type":"FeatureCollection""#), "{text}");
    }

    #[tokio::test]
    async fn isochrone_caps_the_number_of_cutoffs() {
        let app = build_app(test_state());
        let minutes = (1..=MAX_ISOCHRONE_CUTOFFS + 1)
            .map(|m| m.to_string())
            .collect::<Vec<_>>()
            .join(",");
        let resp = app
            .oneshot(get(&format!("/isochrone?from=0.0,1.0&minutes={minutes}")))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn matrix_reports_minutes_between_all_pairs() {
        let app = build_app(test_state());
        let body = json!({"origins": [[0.0, 1.0]], "destinations": [[1.0, 0.0], [0.0, 0.0]]});
        let resp = app.oneshot(post_json("/matrix", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let json = json_body(resp).await;
        assert_eq!(json["minutes"][0].as_array().unwrap().len(), 2);
    }

    #[tokio::test]
    async fn matrix_caps_oversized_requests() {
        let app = build_app(test_state());
        let origins: Vec<[f64; 2]> = (0..MAX_SEARCH_SOURCES + 1).map(|_| [0.0, 1.0]).collect();
        let body = json!({"origins": origins, "destinations": [[1.0, 0.0]]});
        let resp = app.oneshot(post_json("/matrix", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn matrix_caps_oversized_cell_product() {
        // Origins alone stay within MAX_SEARCH_SOURCES, but origins ×
        // destinations exceeds MAX_MATRIX_CELLS — previously only the
        // origins count was checked, letting an uncapped destinations list
        // blow up the response allocation from a small POST body.
        let app = build_app(test_state());
        let origins: Vec<[f64; 2]> = (0..MAX_SEARCH_SOURCES).map(|_| [0.0, 1.0]).collect();
        let destinations: Vec<[f64; 2]> = (0..(MAX_MATRIX_CELLS / MAX_SEARCH_SOURCES + 1))
            .map(|_| [1.0, 0.0])
            .collect();
        let body = json!({"origins": origins, "destinations": destinations});
        let resp = app.oneshot(post_json("/matrix", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn matrix_rejects_an_out_of_range_coordinate() {
        // A huge-but-finite value sails through serde_json and previously
        // reached the spatial index's grid arithmetic unchecked.
        let app = build_app(test_state());
        let body = json!({"origins": [[1e20, 1e20]], "destinations": [[1.0, 0.0]]});
        let resp = app.oneshot(post_json("/matrix", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn access_accepts_a_decay_parameter() {
        let app = build_app(test_state());
        let body = json!({
            "demand": [[0.0, 1.0, 500.0]],
            "supply": [[1.0, 0.0, 100.0]],
            "minutes": 30.0,
            "decay": "gaussian",
        });
        let resp = app.oneshot(post_json("/access", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let json = json_body(resp).await;
        assert_eq!(json.as_array().unwrap().len(), 1);
    }

    #[tokio::test]
    async fn access_rejects_non_positive_minutes() {
        let app = build_app(test_state());
        for minutes in [0.0, -5.0] {
            let body = json!({
                "demand": [[0.0, 1.0, 500.0]],
                "supply": [[1.0, 0.0, 100.0]],
                "minutes": minutes,
            });
            let resp = app
                .clone()
                .oneshot(post_json("/access", body))
                .await
                .unwrap();
            assert_eq!(resp.status(), StatusCode::BAD_REQUEST, "minutes={minutes}");
        }
    }

    #[tokio::test]
    async fn access_rejects_an_unknown_decay() {
        let app = build_app(test_state());
        let body = json!({
            "demand": [[0.0, 1.0, 500.0]],
            "supply": [[1.0, 0.0, 100.0]],
            "minutes": 30.0,
            "decay": "bogus",
        });
        let resp = app.oneshot(post_json("/access", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn access_caps_oversized_cell_product() {
        let app = build_app(test_state());
        let supply: Vec<[f64; 3]> = (0..MAX_SEARCH_SOURCES).map(|_| [1.0, 0.0, 100.0]).collect();
        let demand: Vec<[f64; 3]> = (0..(MAX_ACCESS_CELLS / MAX_SEARCH_SOURCES + 1))
            .map(|_| [0.0, 1.0, 500.0])
            .collect();
        let body = json!({"demand": demand, "supply": supply, "minutes": 30.0});
        let resp = app.oneshot(post_json("/access", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    /// A metro-scale 2SFCA — every census block in a region against a realistic
    /// number of service points — must survive the cell cap. This is the shape
    /// the old shared `MAX_MATRIX_CELLS` bound rejected past ~19 supply points.
    #[tokio::test]
    async fn access_admits_a_metro_scale_2sfca() {
        let app = build_app(test_state());
        let supply: Vec<[f64; 3]> = (0..200).map(|_| [1.0, 0.0, 100.0]).collect();
        let demand: Vec<[f64; 3]> = (0..50_397).map(|_| [0.0, 1.0, 500.0]).collect();
        assert!(supply.len() * demand.len() > MAX_MATRIX_CELLS);
        let body = json!({"demand": demand, "supply": supply, "minutes": 30.0});
        let resp = app.oneshot(post_json("/access", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
    }

    #[tokio::test]
    async fn access_rejects_an_out_of_range_coordinate() {
        let app = build_app(test_state());
        let body = json!({
            "demand": [[0.0, 1.0, 500.0]],
            "supply": [[1e20, 1e20, 100.0]],
            "minutes": 30.0,
        });
        let resp = app.oneshot(post_json("/access", body)).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    /// Same graph as `test_state`, plus a small gazetteer covering it.
    fn test_state_with_gazetteer() -> Arc<AppState> {
        use georoute_core::geocode::{Record, gazetteer_from_records};
        let gaz = gazetteer_from_records([
            Record {
                name: Some("Clínica Uno".into()),
                street: Some("Avenida Providencia".into()),
                housenumber: Some("1234".into()),
                city: Some("Providencia".into()),
                coord: [0.0, 1.0],
            },
            Record {
                name: None,
                street: Some("Avenida Providencia".into()),
                housenumber: Some("2500".into()),
                city: Some("Providencia".into()),
                coord: [1.0, 1.0],
            },
        ]);
        let st = test_state();
        Arc::new(AppState {
            g: Graph::from_bytes(&st.g.to_bytes().unwrap()).unwrap(),
            idx: SpatialIndex::build(&st.g),
            ch: None,
            ch_label: "none",
            gaz: Some(gaz),
            scratch_n: 0,
            pool: Mutex::new(Vec::new()),
        })
    }

    #[tokio::test]
    async fn geocode_returns_the_best_match_first() {
        let app = build_app(test_state_with_gazetteer());
        let resp = app
            .oneshot(get("/geocode?q=Avenida+Providencia+1234&limit=2"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let v = json_body(resp).await;
        let f = &v["features"][0];
        assert_eq!(f["geometry"]["coordinates"], json!([0.0, 1.0]));
        assert_eq!(f["properties"]["housenumber"], "1234");
    }

    #[tokio::test]
    async fn geocode_without_a_gazetteer_says_so() {
        // Not a 404: the route exists, the data behind it was not configured.
        let app = build_app(test_state());
        let resp = app.oneshot(get("/geocode?q=whatever")).await.unwrap();
        assert_eq!(resp.status(), StatusCode::SERVICE_UNAVAILABLE);
    }

    #[tokio::test]
    async fn geocode_rejects_an_empty_query() {
        let app = build_app(test_state_with_gazetteer());
        let resp = app.oneshot(get("/geocode?q=++")).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn geocode_caps_an_oversized_limit() {
        let app = build_app(test_state_with_gazetteer());
        let resp = app
            .oneshot(get("/geocode?q=Providencia&limit=100000"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let v = json_body(resp).await;
        assert!(v["features"].as_array().unwrap().len() <= MAX_GEOCODE_LIMIT);
    }

    #[tokio::test]
    async fn reverse_finds_the_nearest_entry() {
        let app = build_app(test_state_with_gazetteer());
        let resp = app
            .oneshot(get("/reverse?at=0.0001,1.0001&max_m=5000"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let v = json_body(resp).await;
        assert_eq!(v["features"][0]["properties"]["housenumber"], "1234");
    }

    #[tokio::test]
    async fn reverse_returns_an_empty_collection_when_nothing_is_near() {
        let app = build_app(test_state_with_gazetteer());
        // ~55 km from the nearest entry, with a 1 m tolerance.
        let resp = app
            .oneshot(get("/reverse?at=0.5,0.5&max_m=1"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::OK);
        let v = json_body(resp).await;
        assert!(v["features"].as_array().unwrap().is_empty());
    }

    #[tokio::test]
    async fn reverse_rejects_a_bad_coordinate_and_a_bad_radius() {
        let app = build_app(test_state_with_gazetteer());
        let resp = app
            .clone()
            .oneshot(get("/reverse?at=999,999"))
            .await
            .unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
        let resp = app.oneshot(get("/reverse?at=0,1&max_m=-5")).await.unwrap();
        assert_eq!(resp.status(), StatusCode::BAD_REQUEST);
    }

    #[tokio::test]
    async fn health_reports_whether_geocoding_is_enabled() {
        let v = json_body(
            build_app(test_state())
                .oneshot(get("/health"))
                .await
                .unwrap(),
        )
        .await;
        assert_eq!(v["geocoding"], json!(false));
        let v = json_body(
            build_app(test_state_with_gazetteer())
                .oneshot(get("/health"))
                .await
                .unwrap(),
        )
        .await;
        assert_eq!(v["geocoding"], json!(true));
        assert_eq!(v["gazetteer_entries"], json!(2));
    }

    #[test]
    fn parse_coord_parses_and_validates_range() {
        assert_eq!(parse_coord("1.5,-2.5").unwrap(), [1.5, -2.5]);
        assert!(parse_coord("200,10").is_err(), "longitude out of range");
        assert!(parse_coord("10,200").is_err(), "latitude out of range");
        assert!(parse_coord("not,a,coord").is_err());
        assert!(parse_coord("NaN,10").is_err());
    }

    #[test]
    fn parse_metric_defaults_to_time_and_rejects_unknown() {
        assert_eq!(parse_metric(None).unwrap(), Metric::Time);
        assert_eq!(parse_metric(Some("time")).unwrap(), Metric::Time);
        assert_eq!(parse_metric(Some("distance")).unwrap(), Metric::Distance);
        assert!(parse_metric(Some("bogus")).is_err());
    }

    #[test]
    fn parse_decay_defaults_to_step_and_rejects_unknown() {
        assert_eq!(parse_decay(None).unwrap(), Decay::Step);
        assert_eq!(parse_decay(Some("step")).unwrap(), Decay::Step);
        assert_eq!(parse_decay(Some("gaussian")).unwrap(), Decay::Gaussian);
        assert_eq!(parse_decay(Some("linear")).unwrap(), Decay::Linear);
        assert!(parse_decay(Some("bogus")).is_err());
    }
}
