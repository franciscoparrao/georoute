//! `georoute` — command-line interface.
//!
//! Workflow: `build` a graph once from a PBF, then run `route`, `isochrone`,
//! `matrix`, or `access` against the cached graph.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, anyhow, bail};
use clap::{Parser, Subcommand};

use georoute_core::accessibility::{od_matrix, snap_places_indexed, two_sfca};
use georoute_core::algo::{Metric, route_snapped};
use georoute_core::index::SpatialIndex;
use georoute_core::isochrone::{isochrones, isochrones_to_geojson};
use georoute_core::{Graph, Profile, path_to_geojson};

#[derive(Parser)]
#[command(name = "georoute", version, about = "Routing & accessibility over OSM networks")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Subcommand)]
enum Command {
    /// Build a routable graph from an OSM .pbf extract.
    Build {
        /// Input .osm.pbf file.
        input: PathBuf,
        /// Routing profile: car or foot.
        #[arg(short, long, default_value = "car")]
        profile: String,
        /// Output graph file (.grt).
        #[arg(short, long)]
        output: PathBuf,
    },
    /// Fastest route between two coordinates.
    Route {
        /// Graph file from `build`.
        #[arg(short, long)]
        graph: PathBuf,
        /// Origin as "lon,lat".
        #[arg(long)]
        from: String,
        /// Destination as "lon,lat".
        #[arg(long)]
        to: String,
        /// Search algorithm: astar or dijkstra.
        #[arg(long, default_value = "astar")]
        algo: String,
        /// Ignore turn restrictions even if the graph carries them.
        #[arg(long)]
        ignore_turns: bool,
        /// Optimize for "time" (fastest) or "distance" (shortest).
        #[arg(long, default_value = "time")]
        metric: String,
    },
    /// Isochrone polygons reachable within the given minute cutoffs.
    Isochrone {
        #[arg(short, long)]
        graph: PathBuf,
        /// Source as "lon,lat".
        #[arg(long)]
        from: String,
        /// Comma-separated minute cutoffs, e.g. "10,20,30".
        #[arg(long)]
        minutes: String,
    },
    /// Origin–destination travel-time matrix (minutes), as CSV to stdout.
    Matrix {
        #[arg(short, long)]
        graph: PathBuf,
        /// Origins CSV: id,lon,lat[,value] (header optional).
        #[arg(long)]
        origins: PathBuf,
        /// Destinations CSV: id,lon,lat[,value] (header optional).
        #[arg(long)]
        destinations: PathBuf,
    },
    /// Two-step floating catchment area accessibility, as CSV to stdout.
    Access {
        #[arg(short, long)]
        graph: PathBuf,
        /// Demand points CSV: id,lon,lat,population.
        #[arg(long)]
        demand: PathBuf,
        /// Supply points CSV: id,lon,lat,capacity.
        #[arg(long)]
        supply: PathBuf,
        /// Catchment threshold in minutes.
        #[arg(long, default_value_t = 30.0)]
        minutes: f64,
        /// Max snap distance to the network in meters.
        #[arg(long, default_value_t = 2000.0)]
        max_snap: f64,
    },
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Build { input, profile, output } => cmd_build(input, &profile, output),
        Command::Route { graph, from, to, algo, ignore_turns, metric } => {
            cmd_route(graph, &from, &to, &algo, ignore_turns, &metric)
        }
        Command::Isochrone { graph, from, minutes } => cmd_isochrone(graph, &from, &minutes),
        Command::Matrix { graph, origins, destinations } => {
            cmd_matrix(graph, origins, destinations)
        }
        Command::Access { graph, demand, supply, minutes, max_snap } => {
            cmd_access(graph, demand, supply, minutes, max_snap)
        }
    }
}

fn cmd_build(input: PathBuf, profile: &str, output: PathBuf) -> Result<()> {
    let profile = Profile::by_name(profile)
        .ok_or_else(|| anyhow!("unknown profile '{profile}' (use car or foot)"))?;
    eprintln!("Building graph from {} (profile: {})...", input.display(), profile.name);
    let g = georoute_core::osm::graph_from_pbf(&input, &profile)
        .with_context(|| format!("building graph from {}", input.display()))?;
    eprintln!("  {} nodes, {} edges", g.num_nodes(), g.num_edges());
    let bytes = g.to_bytes().map_err(|e| anyhow!("serialize graph: {e}"))?;
    fs::write(&output, &bytes).with_context(|| format!("writing {}", output.display()))?;
    eprintln!("Wrote {} ({:.1} MB)", output.display(), bytes.len() as f64 / 1e6);
    Ok(())
}

fn cmd_route(
    graph: PathBuf,
    from: &str,
    to: &str,
    algo: &str,
    ignore_turns: bool,
    metric: &str,
) -> Result<()> {
    let g = load_graph(&graph)?;
    let idx = SpatialIndex::build(&g);
    let origin = idx
        .snap(parse_coord(from)?)
        .ok_or_else(|| anyhow!("origin is not near any road"))?;
    let dest = idx
        .snap(parse_coord(to)?)
        .ok_or_else(|| anyhow!("destination is not near any road"))?;
    let use_heuristic = match algo {
        "astar" => true,
        "dijkstra" => false,
        other => bail!("unknown algo '{other}' (use astar or dijkstra)"),
    };
    let metric = match metric {
        "time" | "fastest" => Metric::Time,
        "distance" | "shortest" => Metric::Distance,
        other => bail!("unknown metric '{other}' (use time or distance)"),
    };
    // Honor turn restrictions when the graph carries them, unless disabled.
    let turns = g.has_restrictions() && !ignore_turns;
    let path = route_snapped(&g, &idx, &origin, &dest, use_heuristic, turns, metric)
        .ok_or_else(|| anyhow!("no route found between the given points"))?;
    eprintln!(
        "{:.1} min, {:.0} m{} (snapped {:.0}+{:.0} m to road)",
        path.time_s / 60.0,
        path.length_m,
        if turns { ", turn-aware" } else { "" },
        origin.dist_m,
        dest.dist_m
    );
    println!("{}", path_to_geojson(&g, &path));
    Ok(())
}

fn cmd_isochrone(graph: PathBuf, from: &str, minutes: &str) -> Result<()> {
    let g = load_graph(&graph)?;
    let src = snap(&g, parse_coord(from)?)?;
    let cutoffs: Vec<f64> = minutes
        .split(',')
        .map(|m| m.trim().parse::<f64>().map(|v| v * 60.0))
        .collect::<Result<_, _>>()
        .map_err(|_| anyhow!("invalid --minutes list: {minutes}"))?;
    let isos = isochrones(&g, src, &cutoffs);
    for iso in &isos {
        eprintln!("  {:.0} min: {} nodes reached", iso.cutoff_s / 60.0, iso.reached_nodes);
    }
    println!("{}", isochrones_to_geojson(&isos));
    Ok(())
}

fn cmd_matrix(graph: PathBuf, origins: PathBuf, destinations: PathBuf) -> Result<()> {
    let g = load_graph(&graph)?;
    let idx = SpatialIndex::build(&g);
    let (origins, dropped_o) = snap_places_indexed(&idx, read_places(&origins)?, f64::INFINITY);
    let (dests, dropped_d) = snap_places_indexed(&idx, read_places(&destinations)?, f64::INFINITY);
    warn_dropped("origin", &dropped_o);
    warn_dropped("destination", &dropped_d);

    let m = od_matrix(&g, &origins, &dests);
    // CSV: origin_id, then one minutes column per destination.
    let header: Vec<String> =
        std::iter::once("origin".to_string()).chain(dests.iter().map(|d| d.id.clone())).collect();
    println!("{}", header.join(","));
    for (o, row) in origins.iter().zip(&m) {
        let cells: Vec<String> = std::iter::once(o.id.clone())
            .chain(row.iter().map(|&t| {
                if t.is_finite() {
                    format!("{:.2}", t / 60.0)
                } else {
                    "inf".to_string()
                }
            }))
            .collect();
        println!("{}", cells.join(","));
    }
    Ok(())
}

fn cmd_access(
    graph: PathBuf,
    demand: PathBuf,
    supply: PathBuf,
    minutes: f64,
    max_snap: f64,
) -> Result<()> {
    let g = load_graph(&graph)?;
    let idx = SpatialIndex::build(&g);
    let (demand, dropped_d) = snap_places_indexed(&idx, read_places(&demand)?, max_snap);
    let (supply, dropped_s) = snap_places_indexed(&idx, read_places(&supply)?, max_snap);
    warn_dropped("demand", &dropped_d);
    warn_dropped("supply", &dropped_s);
    if demand.is_empty() || supply.is_empty() {
        bail!("need at least one demand and one supply point after snapping");
    }
    eprintln!(
        "2SFCA: {} demand, {} supply, {:.0} min catchment",
        demand.len(),
        supply.len(),
        minutes
    );
    let scores = two_sfca(&g, &demand, &supply, minutes * 60.0);
    println!("id,lon,lat,access");
    for s in &scores {
        println!("{},{:.6},{:.6},{:.6e}", s.id, s.coord[0], s.coord[1], s.access);
    }
    Ok(())
}

// --- helpers ---------------------------------------------------------------

fn load_graph(path: &PathBuf) -> Result<Graph> {
    let bytes = fs::read(path).with_context(|| format!("reading graph {}", path.display()))?;
    Graph::from_bytes(&bytes).map_err(|e| anyhow!("deserialize graph: {e}"))
}

fn snap(g: &Graph, coord: [f64; 2]) -> Result<u32> {
    g.nearest_node(coord)
        .map(|(n, _)| n)
        .ok_or_else(|| anyhow!("graph has no nodes to snap to"))
}

fn parse_coord(s: &str) -> Result<[f64; 2]> {
    let parts: Vec<&str> = s.split(',').collect();
    if parts.len() != 2 {
        bail!("coordinate must be 'lon,lat', got '{s}'");
    }
    let lon: f64 = parts[0].trim().parse().context("parsing longitude")?;
    let lat: f64 = parts[1].trim().parse().context("parsing latitude")?;
    Ok([lon, lat])
}

/// Read a places CSV: `id,lon,lat[,value]`. A header line is auto-detected
/// (first field not parseable as part of a coordinate triple is skipped).
fn read_places(path: &PathBuf) -> Result<Vec<(String, [f64; 2], f64)>> {
    let text = fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    let mut out = Vec::new();
    for (i, line) in text.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = line.split(',').collect();
        if f.len() < 3 {
            bail!("{}:{}: expected at least id,lon,lat", path.display(), i + 1);
        }
        let (lon, lat) = match (f[1].trim().parse::<f64>(), f[2].trim().parse::<f64>()) {
            (Ok(lon), Ok(lat)) => (lon, lat),
            _ if i == 0 => continue, // header row
            _ => bail!("{}:{}: lon/lat not numeric", path.display(), i + 1),
        };
        let value = f.get(3).and_then(|v| v.trim().parse::<f64>().ok()).unwrap_or(1.0);
        out.push((f[0].trim().to_string(), [lon, lat], value));
    }
    if out.is_empty() {
        bail!("no valid rows in {}", path.display());
    }
    Ok(out)
}

fn warn_dropped(kind: &str, dropped: &[(String, f64)]) {
    for (id, d) in dropped {
        eprintln!("  warning: dropped {kind} '{id}' (nearest node {d:.0} m away)");
    }
}
