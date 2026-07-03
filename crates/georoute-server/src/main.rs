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

    let state = Arc::new(AppState {
        g,
        idx,
        ch,
        ch_label,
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
                path_from_nodes(&st2.g, &o, &d, &seeds, &targets, &nodes)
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
    if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
        return Err(bad(format!("longitude out of range: {lon}")));
    }
    if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
        return Err(bad(format!("latitude out of range: {lat}")));
    }
    Ok([lon, lat])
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
            scratch_n: 0,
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
