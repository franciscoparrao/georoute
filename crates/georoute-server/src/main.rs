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

use georoute_core::accessibility::{od_matrix, snap_places_indexed, two_sfca};
use georoute_core::algo::{Metric, route_snapped};
use georoute_core::ch::{ChScratch, StoredCh};
use georoute_core::index::SpatialIndex;
use georoute_core::isochrone::{isochrones, isochrones_to_geojson};
use georoute_core::{Graph, endpoint_node, path_from_nodes, path_to_geojson};

#[derive(Parser)]
#[command(name = "georoute-server", about = "HTTP routing & accessibility server")]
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
        self.pool.lock().unwrap().pop().unwrap_or_else(|| ChScratch::new(self.scratch_n))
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
    eprintln!("  {} nodes, {} edges, {} segments", g.num_nodes(), g.num_edges(), idx.len());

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

    let state = Arc::new(AppState { g, idx, ch, ch_label, scratch_n, pool: Mutex::new(Vec::new()) });

    let app = Router::new()
        .route("/health", get(health))
        .route("/route", get(route))
        .route("/isochrone", get(isochrone))
        .route("/matrix", post(matrix))
        .route("/access", post(access))
        .with_state(state);

    let listener = tokio::net::TcpListener::bind(&args.bind).await?;
    println!("georoute-server listening on http://{} (CH: {ch_label})", args.bind);
    axum::serve(listener, app).await?;
    Ok(())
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
    let o = st.idx.snap(from).ok_or_else(|| bad("origin is not near any road"))?;
    let d = st.idx.snap(to).ok_or_else(|| bad("destination is not near any road"))?;
    let metric = parse_metric(q.metric.as_deref())?;
    let want_ch = q.ch.unwrap_or(false);

    let ch = if want_ch { st.ch.as_ref() } else { None };
    let path = match ch {
        Some(StoredCh::Node(ch)) => {
            let mut s = st.checkout();
            let r = ch.query(&mut s, endpoint_node(&st.idx, &o), endpoint_node(&st.idx, &d));
            st.checkin(s);
            let (_, nodes) = r.ok_or_else(not_found)?;
            path_from_nodes(&st.g, &o, &d, &nodes)
        }
        Some(StoredCh::Turn(t)) => {
            let mut s = st.checkout();
            let r = t.route(&st.g, &st.idx, &mut s, &o, &d);
            st.checkin(s);
            r.ok_or_else(not_found)?
        }
        None => {
            let turns = st.g.has_restrictions();
            route_snapped(&st.g, &st.idx, &o, &d, true, turns, metric).ok_or_else(not_found)?
        }
    };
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
    let o = st.idx.snap(from).ok_or_else(|| bad("origin is not near any road"))?;
    let src = endpoint_node(&st.idx, &o);
    let cutoffs: Vec<f64> = q
        .minutes
        .split(',')
        .map(|m| m.trim().parse::<f64>().map(|v| v * 60.0))
        .collect::<Result<_, _>>()
        .map_err(|_| bad("invalid minutes list"))?;
    let isos = isochrones(&st.g, src, &cutoffs);
    Ok(geojson(isochrones_to_geojson(&isos)))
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
    let (origins, _) = snap_places_indexed(&st.idx, labeled(&req.origins), f64::INFINITY);
    let (dests, _) = snap_places_indexed(&st.idx, labeled(&req.destinations), f64::INFINITY);
    if origins.is_empty() || dests.is_empty() {
        return Err(bad("origins and destinations must be non-empty"));
    }
    let m = od_matrix(&st.g, &origins, &dests);
    let minutes = m
        .iter()
        .map(|row| row.iter().map(|&s| s.is_finite().then_some(s / 60.0)).collect())
        .collect();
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
    let (demand, _) = snap_places_indexed(&st.idx, valued(&req.demand), req.max_snap);
    let (supply, _) = snap_places_indexed(&st.idx, valued(&req.supply), req.max_snap);
    if demand.is_empty() || supply.is_empty() {
        return Err(bad("need at least one demand and one supply point after snapping"));
    }
    let scores = two_sfca(&st.g, &demand, &supply, req.minutes * 60.0);
    Ok(Json(
        scores
            .into_iter()
            .map(|s| AccessScoreJson { lon: s.coord[0], lat: s.coord[1], access: s.access })
            .collect(),
    ))
}

// --- helpers ---------------------------------------------------------------

type ApiError = (StatusCode, String);

fn bad(msg: impl Into<String>) -> ApiError {
    (StatusCode::BAD_REQUEST, msg.into())
}
fn not_found() -> ApiError {
    (StatusCode::NOT_FOUND, "no route found between the given points".into())
}

fn geojson(body: String) -> Response {
    ([(header::CONTENT_TYPE, "application/json")], body).into_response()
}

fn parse_coord(s: &str) -> Result<[f64; 2], ApiError> {
    let p: Vec<&str> = s.split(',').collect();
    if p.len() != 2 {
        return Err(bad(format!("coordinate must be 'lon,lat', got '{s}'")));
    }
    let lon = p[0].trim().parse().map_err(|_| bad("bad longitude"))?;
    let lat = p[1].trim().parse().map_err(|_| bad("bad latitude"))?;
    Ok([lon, lat])
}

fn parse_metric(m: Option<&str>) -> Result<Metric, ApiError> {
    match m {
        None | Some("time") | Some("fastest") => Ok(Metric::Time),
        Some("distance") | Some("shortest") => Ok(Metric::Distance),
        Some(other) => Err(bad(format!("unknown metric '{other}'"))),
    }
}

fn labeled(pts: &[[f64; 2]]) -> Vec<(String, [f64; 2], f64)> {
    pts.iter().enumerate().map(|(i, &c)| (i.to_string(), c, 1.0)).collect()
}
fn valued(pts: &[[f64; 3]]) -> Vec<(String, [f64; 2], f64)> {
    pts.iter().enumerate().map(|(i, &c)| (i.to_string(), [c[0], c[1]], c[2])).collect()
}
