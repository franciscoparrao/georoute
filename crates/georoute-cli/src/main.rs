//! `georoute` — command-line interface.
//!
//! Workflow: `build` a graph once from a PBF, then run `route`, `isochrone`,
//! `matrix`, or `access` against the cached graph.

use std::fs;
use std::path::PathBuf;

use anyhow::{Context, Result, anyhow, bail};
use clap::{Parser, Subcommand};

use georoute_core::accessibility::{od_matrix, snap_places_indexed, two_sfca_decay};
use georoute_core::algo::{Metric, route_snapped, seeds_for, targets_for};
use georoute_core::ch::{Ch, ChScratch, StoredCh, TurnCh};
use georoute_core::geocode::{Gazetteer, gazetteer_from_pbf, matches_to_geojson};
use georoute_core::index::SpatialIndex;
use georoute_core::isochrone::{isochrones, isochrones_to_geojson};
use georoute_core::{Graph, Profile, path_from_nodes, path_to_geojson};

#[derive(Parser)]
#[command(
    name = "georoute",
    version,
    about = "Routing & accessibility over OSM networks"
)]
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
        /// Optimize for "time" (fastest) or "distance" (shortest). Defaults to
        /// "time"; with --ch, must match the metric the CH was built under.
        #[arg(long)]
        metric: Option<String>,
        /// Use a prebuilt contraction hierarchy (.chg) for fast queries.
        /// Note: CH is turn-agnostic and uses the metric it was built with.
        #[arg(long)]
        ch: Option<PathBuf>,
    },
    /// Public-transport reachability from a point at a departure time (RAPTOR
    /// over a GTFS feed). Outputs reached stops as GeoJSON points.
    Transit {
        /// GTFS directory (unzipped: stops.txt, trips.txt, stop_times.txt, ...).
        #[arg(long)]
        gtfs: PathBuf,
        /// Service date as YYYYMMDD.
        #[arg(long)]
        date: i32,
        /// Origin as "lon,lat".
        #[arg(long)]
        from: String,
        /// Departure time "HH:MM" or "HH:MM:SS".
        #[arg(long)]
        departure: String,
        /// Travel-time budget in minutes.
        #[arg(long, default_value_t = 60.0)]
        max_minutes: f64,
        /// Maximum number of transit legs (rounds).
        #[arg(long, default_value_t = 4)]
        max_transfers: usize,
        /// Walking radius (m) to access stops from the origin.
        #[arg(long, default_value_t = 800.0)]
        walk_radius: f64,
        /// GTFS-Realtime feed file (.pb) to apply (needs --features gtfs-rt).
        #[arg(long)]
        rt: Option<PathBuf>,
    },
    /// Door-to-door multimodal reachability: walk → transit (RAPTOR) → walk.
    /// Without --to, emits a GeoJSON isochrone polygon; with --to, the travel time.
    Multimodal {
        /// Foot-profile graph file from `build --profile foot`.
        #[arg(short, long)]
        graph: PathBuf,
        /// GTFS directory.
        #[arg(long)]
        gtfs: PathBuf,
        /// Service date YYYYMMDD.
        #[arg(long)]
        date: i32,
        /// Origin "lon,lat".
        #[arg(long)]
        from: String,
        /// Departure "HH:MM[:SS]".
        #[arg(long)]
        departure: String,
        /// Optional destination "lon,lat" for a point-to-point time.
        #[arg(long)]
        to: Option<String>,
        /// Travel-time budget in minutes.
        #[arg(long, default_value_t = 45.0)]
        max_minutes: f64,
        /// Maximum number of transit legs.
        #[arg(long, default_value_t = 4)]
        max_transfers: usize,
        /// GTFS-Realtime feed file (.pb) to apply (needs --features gtfs-rt).
        #[arg(long)]
        rt: Option<PathBuf>,
    },
    /// Preprocess a contraction hierarchy for fast routing.
    Ch {
        /// Graph file from `build`.
        #[arg(short, long)]
        graph: PathBuf,
        /// Metric to optimize: time or distance.
        #[arg(long, default_value = "time")]
        metric: String,
        /// Build a turn-aware (edge-based) hierarchy that honors turn
        /// restrictions. Larger and slower to build than the node-based default.
        #[arg(long)]
        turns: bool,
        /// Output CH file (.chg).
        #[arg(short, long)]
        output: PathBuf,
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
        /// Concave-hull cell size in meters (tighter than the convex default).
        #[arg(long)]
        concave: Option<f64>,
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
        /// Multimodal mode: GTFS directory (requires a foot graph + --date).
        #[arg(long)]
        gtfs: Option<PathBuf>,
        /// Service date YYYYMMDD (multimodal mode).
        #[arg(long)]
        date: Option<i32>,
        /// Departure time "HH:MM[:SS]" for transit catchments (multimodal mode).
        #[arg(long, default_value = "08:00")]
        departure: String,
        /// Distance decay: step (binary), gaussian (E2SFCA), or linear.
        #[arg(long, default_value = "step")]
        decay: String,
    },
    /// Build an address gazetteer from a .pbf, or query one.
    Geocode {
        #[command(subcommand)]
        command: GeocodeCommand,
    },
}

#[derive(Subcommand)]
enum GeocodeCommand {
    /// Extract addresses, places and street names into a searchable gazetteer.
    Build {
        /// Input .osm.pbf file.
        input: PathBuf,
        /// Output gazetteer file (.gaz).
        #[arg(short, long)]
        output: PathBuf,
    },
    /// Forward geocode: free text to coordinates.
    Query {
        /// Gazetteer file from `geocode build`.
        #[arg(short, long)]
        gazetteer: PathBuf,
        /// Address or place name, e.g. "Av. Providencia 1234, Providencia".
        query: String,
        /// Maximum number of matches.
        #[arg(short, long, default_value_t = 5)]
        limit: usize,
        /// Emit GeoJSON instead of a text table.
        #[arg(long)]
        geojson: bool,
    },
    /// Reverse geocode: coordinate to the nearest known address or place.
    Reverse {
        #[arg(short, long)]
        gazetteer: PathBuf,
        /// Point as "lon,lat".
        #[arg(long)]
        at: String,
        /// Maximum search radius in meters.
        #[arg(long, default_value_t = 1000.0)]
        max_m: f64,
    },
}

fn main() -> Result<()> {
    match Cli::parse().command {
        Command::Build {
            input,
            profile,
            output,
        } => cmd_build(input, &profile, output),
        Command::Route {
            graph,
            from,
            to,
            algo,
            ignore_turns,
            metric,
            ch,
        } => cmd_route(
            graph,
            &from,
            &to,
            &algo,
            ignore_turns,
            metric.as_deref(),
            ch,
        ),
        Command::Transit {
            gtfs,
            date,
            from,
            departure,
            max_minutes,
            max_transfers,
            walk_radius,
            rt,
        } => cmd_transit(
            gtfs,
            date,
            &from,
            &departure,
            max_minutes,
            max_transfers,
            walk_radius,
            rt,
        ),
        Command::Multimodal {
            graph,
            gtfs,
            date,
            from,
            departure,
            to,
            max_minutes,
            max_transfers,
            rt,
        } => cmd_multimodal(
            graph,
            gtfs,
            date,
            &from,
            &departure,
            to,
            max_minutes,
            max_transfers,
            rt,
        ),
        Command::Ch {
            graph,
            metric,
            turns,
            output,
        } => cmd_ch(graph, &metric, turns, output),
        Command::Isochrone {
            graph,
            from,
            minutes,
            concave,
        } => cmd_isochrone(graph, &from, &minutes, concave),
        Command::Matrix {
            graph,
            origins,
            destinations,
        } => cmd_matrix(graph, origins, destinations),
        Command::Access {
            graph,
            demand,
            supply,
            minutes,
            max_snap,
            gtfs,
            date,
            departure,
            decay,
        } => cmd_access(
            graph, demand, supply, minutes, max_snap, gtfs, date, &departure, &decay,
        ),
        Command::Geocode { command } => match command {
            GeocodeCommand::Build { input, output } => cmd_geocode_build(input, output),
            GeocodeCommand::Query {
                gazetteer,
                query,
                limit,
                geojson,
            } => cmd_geocode_query(gazetteer, &query, limit, geojson),
            GeocodeCommand::Reverse {
                gazetteer,
                at,
                max_m,
            } => cmd_geocode_reverse(gazetteer, &at, max_m),
        },
    }
}

fn load_gazetteer(path: &PathBuf) -> Result<Gazetteer> {
    let bytes = fs::read(path).with_context(|| format!("reading {}", path.display()))?;
    Gazetteer::from_bytes(&bytes).with_context(|| format!("decoding {}", path.display()))
}

fn cmd_geocode_build(input: PathBuf, output: PathBuf) -> Result<()> {
    eprintln!("Extracting addresses from {}...", input.display());
    let gaz = gazetteer_from_pbf(&input)
        .with_context(|| format!("building gazetteer from {}", input.display()))?;
    let (houses, pois, streets) = gaz.counts();
    eprintln!(
        "  {houses} addresses, {pois} places, {streets} streets ({} total)",
        gaz.len()
    );
    let bytes = gaz.to_bytes()?;
    fs::write(&output, &bytes).with_context(|| format!("writing {}", output.display()))?;
    eprintln!(
        "Wrote {} ({:.1} MB)",
        output.display(),
        bytes.len() as f64 / 1e6
    );
    Ok(())
}

fn cmd_geocode_query(gazetteer: PathBuf, query: &str, limit: usize, geojson: bool) -> Result<()> {
    let gaz = load_gazetteer(&gazetteer)?;
    let hits = gaz.search(query, limit);
    if geojson {
        println!("{}", matches_to_geojson(&hits));
        return Ok(());
    }
    if hits.is_empty() {
        eprintln!("no match for '{query}'");
        return Ok(());
    }
    println!("score,lon,lat,kind,label");
    for m in &hits {
        println!(
            "{:.3},{:.6},{:.6},{:?},{}",
            m.score, m.coord[0], m.coord[1], m.kind, m.label
        );
    }
    Ok(())
}

fn cmd_geocode_reverse(gazetteer: PathBuf, at: &str, max_m: f64) -> Result<()> {
    let gaz = load_gazetteer(&gazetteer)?;
    let point = parse_coord(at)?;
    match gaz.reverse(point, max_m) {
        Some(m) => {
            println!("distance_m,lon,lat,kind,label");
            println!(
                "{:.1},{:.6},{:.6},{:?},{}",
                m.distance_m.unwrap_or(0.0),
                m.coord[0],
                m.coord[1],
                m.kind,
                m.label
            );
        }
        None => eprintln!("nothing within {max_m:.0} m of {at}"),
    }
    Ok(())
}

fn cmd_build(input: PathBuf, profile: &str, output: PathBuf) -> Result<()> {
    let profile = Profile::by_name(profile)
        .ok_or_else(|| anyhow!("unknown profile '{profile}' (use car or foot)"))?;
    eprintln!(
        "Building graph from {} (profile: {})...",
        input.display(),
        profile.name
    );
    let (g, stats) = georoute_core::osm::graph_from_pbf(&input, &profile)
        .with_context(|| format!("building graph from {}", input.display()))?;
    if stats.disconnected_nodes_discarded > 0 {
        let components = if stats.components_kept > 1 {
            format!(", {} components kept", stats.components_kept)
        } else {
            String::new()
        };
        eprintln!(
            "  {} node(s) outside the kept connected component(s) discarded ({} kept{components})",
            stats.disconnected_nodes_discarded,
            g.num_nodes()
        );
    }
    if stats.restrictions_total > 0 {
        eprintln!(
            "  {} turn restrictions ({} of {} relations resolved)",
            g.restrictions().len(),
            stats.restrictions_resolved,
            stats.restrictions_total
        );
    }
    eprintln!("  {} nodes, {} edges", g.num_nodes(), g.num_edges());
    let bytes = g.to_bytes().map_err(|e| anyhow!("serialize graph: {e}"))?;
    fs::write(&output, &bytes).with_context(|| format!("writing {}", output.display()))?;
    eprintln!(
        "Wrote {} ({:.1} MB)",
        output.display(),
        bytes.len() as f64 / 1e6
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn cmd_route(
    graph: PathBuf,
    from: &str,
    to: &str,
    algo: &str,
    ignore_turns: bool,
    metric: Option<&str>,
    ch: Option<PathBuf>,
) -> Result<()> {
    let g = load_graph(&graph)?;
    let idx = SpatialIndex::build(&g);
    let origin = idx
        .snap(parse_coord(from)?)
        .ok_or_else(|| anyhow!("origin is not near any road"))?;
    let dest = idx
        .snap(parse_coord(to)?)
        .ok_or_else(|| anyhow!("destination is not near any road"))?;
    let requested_metric = metric.map(parse_metric).transpose()?;

    // CH path: very fast. The node-based hierarchy is turn-agnostic; the
    // turn-aware one honors restrictions. Snap to road segments and query.
    if let Some(ch_path) = ch {
        let bytes = fs::read(&ch_path).with_context(|| format!("reading {}", ch_path.display()))?;
        let stored = StoredCh::from_bytes(&bytes).map_err(|e| anyhow!("deserialize CH: {e}"))?;
        if let Some(req) = requested_metric
            && req != stored.metric()
        {
            bail!(
                "--metric {req:?} was requested, but {} was built for {:?}; rebuild the CH with `georoute ch --metric {req:?}` or drop --metric",
                ch_path.display(),
                stored.metric()
            );
        }
        let (path, label) = match stored {
            StoredCh::Node(ch) => {
                // Seed both segment endpoints with their partial cost in,
                // like `route_snapped`, instead of rounding to the single
                // nearest vertex at zero cost.
                let seeds = seeds_for(&idx, &origin);
                let targets = targets_for(&idx, &dest);
                let metric = ch.metric();
                let scalar = |&(n, t, l): &(u32, f64, f64)| {
                    (n, if metric == Metric::Distance { l } else { t })
                };
                let srcs: Vec<(u32, f64)> = seeds.iter().map(scalar).collect();
                let dsts: Vec<(u32, f64)> = targets.iter().map(scalar).collect();
                let mut scratch = ChScratch::new(g.num_nodes());
                let (_w, nodes) = ch
                    .query_multi(&mut scratch, &srcs, &dsts)
                    .ok_or_else(|| anyhow!("no route found between the given points"))?;
                (
                    path_from_nodes(&g, &origin, &dest, &seeds, &targets, metric, &nodes),
                    "CH, turn-agnostic",
                )
            }
            StoredCh::Turn(tch) => {
                let mut scratch = ChScratch::new(g.num_edges());
                let path = tch
                    .route(&g, &idx, &mut scratch, &origin, &dest)
                    .ok_or_else(|| anyhow!("no route found between the given points"))?;
                (path, "CH, turn-aware")
            }
        };
        eprintln!(
            "{:.1} min, {:.0} m ({}, snapped {:.0}+{:.0} m)",
            path.time_s / 60.0,
            path.length_m,
            label,
            origin.dist_m,
            dest.dist_m
        );
        println!("{}", path_to_geojson(&g, &path));
        return Ok(());
    }

    let use_heuristic = match algo {
        "astar" => true,
        "dijkstra" => false,
        other => bail!("unknown algo '{other}' (use astar or dijkstra)"),
    };
    // Honor turn restrictions when the graph carries them, unless disabled.
    let turns = g.has_restrictions() && !ignore_turns;
    let metric = requested_metric.unwrap_or_default();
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

#[allow(clippy::too_many_arguments)]
fn cmd_transit(
    gtfs: PathBuf,
    date: i32,
    from: &str,
    departure: &str,
    max_minutes: f64,
    max_transfers: usize,
    walk_radius: f64,
    rt: Option<PathBuf>,
) -> Result<()> {
    use georoute_core::transit::{INF, Timetable};

    let origin = parse_coord(from)?;
    let dep_s = parse_clock(departure)?;
    eprintln!("Loading GTFS {} for {date}...", gtfs.display());
    let mut tt =
        Timetable::from_gtfs(&gtfs, date, 300.0).map_err(|e| anyhow!("loading GTFS: {e}"))?;
    apply_rt(&mut tt, rt)?;
    eprintln!(
        "  {} stops, {} routes, {} trips active",
        tt.num_stops(),
        tt.num_routes(),
        tt.num_trips()
    );

    // Access: walk from the origin to nearby stops.
    let access = tt.stops_near(origin, walk_radius);
    if access.is_empty() {
        bail!("no transit stops within {walk_radius:.0} m of the origin");
    }
    let sources: Vec<(u32, i32)> = access.iter().map(|&(s, w)| (s, dep_s + w)).collect();
    let budget = dep_s + (max_minutes * 60.0) as i32;
    let arr = tt.raptor(&sources, max_transfers, budget);

    // Emit reached stops as GeoJSON points with travel minutes from departure.
    let mut feats = Vec::new();
    let mut reached = 0;
    for (i, a) in arr.iter().enumerate() {
        if *a == INF || *a > budget {
            continue;
        }
        reached += 1;
        let s = &tt.stops[i];
        feats.push(format!(
            r#"{{"type":"Feature","properties":{{"stop":{},"name":{},"minutes":{:.1}}},"geometry":{{"type":"Point","coordinates":[{:.6},{:.6}]}}}}"#,
            json_string(&s.id),
            json_string(&s.name),
            (*a - dep_s) as f64 / 60.0,
            s.lon,
            s.lat
        ));
    }
    eprintln!("  {reached} stops reachable within {max_minutes:.0} min");
    println!(
        r#"{{"type":"FeatureCollection","features":[{}]}}"#,
        feats.join(",")
    );
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn cmd_multimodal(
    graph: PathBuf,
    gtfs: PathBuf,
    date: i32,
    from: &str,
    departure: &str,
    to: Option<String>,
    max_minutes: f64,
    max_transfers: usize,
    rt: Option<PathBuf>,
) -> Result<()> {
    use georoute_core::multimodal::Multimodal;
    use georoute_core::transit::Timetable;

    let g = load_graph(&graph)?;
    if g.profile != "foot" {
        eprintln!(
            "  warning: graph profile is '{}', expected 'foot' for walking legs",
            g.profile
        );
    }
    let idx = SpatialIndex::build(&g);
    let origin = parse_coord(from)?;
    let dep = parse_clock(departure)? as f64;
    eprintln!("Loading GTFS {} for {date}...", gtfs.display());
    let mut tt =
        Timetable::from_gtfs(&gtfs, date, 300.0).map_err(|e| anyhow!("loading GTFS: {e}"))?;
    apply_rt(&mut tt, rt)?;
    eprintln!(
        "  {} stops, {} trips active",
        tt.num_stops(),
        tt.num_trips()
    );
    let mm = Multimodal::new(&g, &idx, &tt);
    let max_s = max_minutes * 60.0;

    if let Some(to) = to {
        use georoute_core::multimodal::Leg;
        let dest = parse_coord(&to)?;
        let it = mm
            .itinerary(origin, dest, dep, max_s, max_transfers)
            .ok_or_else(|| anyhow!("destination not reachable within {max_minutes:.0} min"))?;
        eprintln!(
            "door-to-door: {:.1} min, {} legs",
            it.total_s() / 60.0,
            it.legs.len()
        );
        let hhmm = |s: f64| format!("{:02}:{:02}", (s as i32 / 3600) % 24, (s as i32 / 60) % 60);
        let legs: Vec<String> = it
            .legs
            .iter()
            .map(|l| match l {
                Leg::Walk { from, to, seconds } => {
                    eprintln!("  walk {:.1} min", seconds / 60.0);
                    format!(
                        r#"{{"mode":"walk","minutes":{:.1},"from":[{:.6},{:.6}],"to":[{:.6},{:.6}]}}"#,
                        seconds / 60.0, from[0], from[1], to[0], to[1]
                    )
                }
                Leg::Ride { from_stop, to_stop, depart_s, arrive_s } => {
                    eprintln!(
                        "  ride {} → {}  {}–{}",
                        tt.stops[*from_stop as usize].name,
                        tt.stops[*to_stop as usize].name,
                        hhmm(*depart_s as f64),
                        hhmm(*arrive_s as f64)
                    );
                    format!(
                        r#"{{"mode":"transit","from_stop":{},"to_stop":{},"depart":"{}","arrive":"{}"}}"#,
                        json_string(&tt.stops[*from_stop as usize].name),
                        json_string(&tt.stops[*to_stop as usize].name),
                        hhmm(*depart_s as f64),
                        hhmm(*arrive_s as f64)
                    )
                }
            })
            .collect();
        println!(
            r#"{{"total_minutes":{:.2},"depart":"{}","arrive":"{}","legs":[{}]}}"#,
            it.total_s() / 60.0,
            hhmm(it.depart_s),
            hhmm(it.arrive_s),
            legs.join(",")
        );
    } else {
        let ring = mm.isochrone_ring(origin, dep, max_s, max_transfers);
        let coords: Vec<String> = ring
            .iter()
            .map(|p| format!("[{:.6},{:.6}]", p[0], p[1]))
            .collect();
        eprintln!("isochrone: {} hull vertices", ring.len());
        println!(
            r#"{{"type":"FeatureCollection","features":[{{"type":"Feature","properties":{{"minutes":{max_minutes}}},"geometry":{{"type":"Polygon","coordinates":[[{}]]}}}}]}}"#,
            coords.join(",")
        );
    }
    Ok(())
}

/// Apply an optional GTFS-Realtime feed to a timetable. Compiled in only with
/// the `gtfs-rt` feature; otherwise `--rt` is rejected with a clear message.
fn apply_rt(tt: &mut georoute_core::transit::Timetable, rt: Option<PathBuf>) -> Result<()> {
    let Some(path) = rt else { return Ok(()) };
    #[cfg(feature = "gtfs-rt")]
    {
        let bytes = fs::read(&path).with_context(|| format!("reading {}", path.display()))?;
        let n = tt.apply_realtime(&bytes);
        eprintln!(
            "  applied {n} real-time trip updates from {}",
            path.display()
        );
        Ok(())
    }
    #[cfg(not(feature = "gtfs-rt"))]
    {
        let _ = (tt, &path);
        bail!("--rt requires building with `--features gtfs-rt`");
    }
}

fn parse_clock(s: &str) -> Result<i32> {
    let p: Vec<&str> = s.split(':').collect();
    if p.len() < 2 {
        bail!("time must be HH:MM[:SS], got '{s}'");
    }
    let h: i32 = p[0].trim().parse().context("parsing hour")?;
    let m: i32 = p[1].trim().parse().context("parsing minute")?;
    let sec: i32 = p.get(2).map(|v| v.trim().parse().unwrap_or(0)).unwrap_or(0);
    Ok(h * 3600 + m * 60 + sec)
}

fn cmd_ch(graph: PathBuf, metric: &str, turns: bool, output: PathBuf) -> Result<()> {
    let g = load_graph(&graph)?;
    let metric = parse_metric(metric)?;
    let kind = if turns { "turn-aware" } else { "node-based" };
    eprintln!("Building {kind} contraction hierarchy ({metric:?})... this can take minutes.");
    if turns && !g.has_restrictions() {
        eprintln!("  note: graph has no turn restrictions; a node-based CH would be smaller.");
    }
    let t = std::time::Instant::now();
    let stored = if turns {
        let tch = TurnCh::build(&g, metric);
        eprintln!("  {} shortcuts in {:.1?}", tch.num_shortcuts(), t.elapsed());
        StoredCh::Turn(tch)
    } else {
        let ch = Ch::build(&g, metric);
        eprintln!("  {} shortcuts in {:.1?}", ch.num_shortcuts(), t.elapsed());
        StoredCh::Node(ch)
    };
    let bytes = stored
        .to_bytes()
        .map_err(|e| anyhow!("serialize CH: {e}"))?;
    fs::write(&output, &bytes).with_context(|| format!("writing {}", output.display()))?;
    eprintln!(
        "Wrote {} ({:.1} MB)",
        output.display(),
        bytes.len() as f64 / 1e6
    );
    Ok(())
}

/// `isochrones`/`--concave` re-filter/re-hull the whole reachable subgraph
/// *per cutoff*; bound how many a `--minutes` list can carry.
const MAX_ISOCHRONE_CUTOFFS: usize = 50;

fn cmd_isochrone(graph: PathBuf, from: &str, minutes: &str, concave: Option<f64>) -> Result<()> {
    let g = load_graph(&graph)?;
    let src = snap(&g, parse_coord(from)?)?;
    let cutoffs: Vec<f64> = minutes
        .split(',')
        .map(|m| m.trim().parse::<f64>().map(|v| v * 60.0))
        .collect::<Result<_, _>>()
        .map_err(|_| anyhow!("invalid --minutes list: {minutes}"))?;
    if cutoffs.iter().any(|c| !c.is_finite() || *c < 0.0) {
        bail!("--minutes must be finite and non-negative: {minutes}");
    }
    if cutoffs.len() > MAX_ISOCHRONE_CUTOFFS {
        bail!(
            "too many --minutes cutoffs ({}); max {MAX_ISOCHRONE_CUTOFFS}",
            cutoffs.len()
        );
    }

    if let Some(cell_m) = concave {
        emit_concave_isochrones(&g, src, &cutoffs, cell_m);
        return Ok(());
    }
    let isos = isochrones(&g, src, &cutoffs);
    for iso in &isos {
        eprintln!(
            "  {:.0} min: {} nodes reached",
            iso.cutoff_s / 60.0,
            iso.reached_nodes
        );
    }
    println!("{}", isochrones_to_geojson(&isos));
    Ok(())
}

/// Concave-hull isochrones: one one-to-all, then a grid hull per cutoff,
/// emitted as a GeoJSON FeatureCollection of MultiPolygons (largest band first).
fn emit_concave_isochrones(g: &Graph, src: u32, cutoffs: &[f64], cell_m: f64) {
    use georoute_core::algo::one_to_all;
    use georoute_core::geo::{concave_hull_grid, rings_to_polygons};
    let cell_deg = cell_m / 111_320.0;
    let max_cut = cutoffs.iter().cloned().fold(0.0_f64, f64::max);
    let dist = one_to_all(g, src, Some(max_cut));

    let mut sorted: Vec<f64> = cutoffs.to_vec();
    sorted.sort_by(|a, b| b.total_cmp(a));
    let mut features = Vec::new();
    for cut in sorted {
        let pts: Vec<[f64; 2]> = (0..g.num_nodes())
            .filter(|&i| dist[i] <= cut)
            .map(|i| g.coord(i as u32))
            .collect();
        let rings = concave_hull_grid(&pts, cell_deg);
        let polygons = rings_to_polygons(&rings);
        eprintln!(
            "  {:.0} min: {} nodes, {} ring(s), {} polygon(s)",
            cut / 60.0,
            pts.len(),
            rings.len(),
            polygons.len()
        );
        let polys: Vec<String> = polygons
            .iter()
            .map(|poly| {
                let rings_str: Vec<String> = poly
                    .iter()
                    .map(|r| {
                        let cs: Vec<String> = r
                            .iter()
                            .map(|p| format!("[{:.6},{:.6}]", p[0], p[1]))
                            .collect();
                        format!("[{}]", cs.join(","))
                    })
                    .collect();
                format!("[{}]", rings_str.join(","))
            })
            .collect();
        features.push(format!(
            r#"{{"type":"Feature","properties":{{"minutes":{:.2}}},"geometry":{{"type":"MultiPolygon","coordinates":[{}]}}}}"#,
            cut / 60.0,
            polys.join(",")
        ));
    }
    println!(
        r#"{{"type":"FeatureCollection","features":[{}]}}"#,
        features.join(",")
    );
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
    let header: Vec<String> = std::iter::once("origin".to_string())
        .chain(dests.iter().map(|d| d.id.clone()))
        .collect();
    println!("{}", header.join(","));
    for (o, row) in origins.iter().zip(&m) {
        let cells: Vec<String> = std::iter::once(o.id.clone())
            // Six decimals of a minute (~60 µs). Two decimals looks like plenty
            // for a travel time, but downstream analyses threshold these values
            // (a 15-minute catchment, an isochrone band), and rounding to 0.6 s
            // flips whichever cells sit on the cutoff. Reconciling this CSV
            // against the in-process `two_sfca` on the same graph differed by
            // 579 residents for exactly that reason.
            .chain(row.iter().map(|&t| {
                if t.is_finite() {
                    format!("{:.6}", t / 60.0)
                } else {
                    "inf".to_string()
                }
            }))
            .collect();
        println!("{}", cells.join(","));
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn cmd_access(
    graph: PathBuf,
    demand: PathBuf,
    supply: PathBuf,
    minutes: f64,
    max_snap: f64,
    gtfs: Option<PathBuf>,
    date: Option<i32>,
    departure: &str,
    decay: &str,
) -> Result<()> {
    use georoute_core::accessibility::Decay;
    let decay = match decay {
        "step" | "binary" => Decay::Step,
        "gaussian" | "e2sfca" => Decay::Gaussian,
        "linear" => Decay::Linear,
        other => bail!("unknown decay '{other}' (use step, gaussian or linear)"),
    };
    if !minutes.is_finite() || minutes <= 0.0 {
        bail!("--minutes must be finite and positive: {minutes}");
    }
    let g = load_graph(&graph)?;
    let idx = SpatialIndex::build(&g);
    let demand_raw = read_places(&demand)?;
    let supply_raw = read_places(&supply)?;

    // Multimodal mode: catchments by public-transport door-to-door time.
    if let Some(gtfs) = gtfs {
        use georoute_core::multimodal::Multimodal;
        use georoute_core::transit::Timetable;
        let date = date.context("multimodal --gtfs requires --date YYYYMMDD")?;
        if g.profile != "foot" {
            eprintln!(
                "  warning: graph profile is '{}', expected 'foot'",
                g.profile
            );
        }
        let dep = parse_clock(departure)? as f64;
        eprintln!("Loading GTFS {} for {date}...", gtfs.display());
        let tt = Timetable::from_gtfs(&gtfs, date, 300.0).map_err(|e| anyhow!("GTFS: {e}"))?;
        eprintln!(
            "  {} stops, {} trips active",
            tt.num_stops(),
            tt.num_trips()
        );
        let mm = Multimodal::new(&g, &idx, &tt);
        let d: Vec<([f64; 2], f64)> = demand_raw.iter().map(|(_, c, v)| (*c, *v)).collect();
        let s: Vec<([f64; 2], f64)> = supply_raw.iter().map(|(_, c, v)| (*c, *v)).collect();
        eprintln!(
            "2SFCA multimodal: {} demand, {} supply, {:.0} min catchment @ {departure}",
            d.len(),
            s.len(),
            minutes
        );
        let scores = mm.two_sfca(&d, &s, dep, minutes * 60.0, 4, decay);
        println!("id,lon,lat,access");
        for ((id, c, _), access) in demand_raw.iter().zip(&scores) {
            println!("{},{:.6},{:.6},{:.6e}", id, c[0], c[1], access);
        }
        return Ok(());
    }

    // Street-network mode (car/foot distance catchments).
    let (demand, dropped_d) = snap_places_indexed(&idx, demand_raw, max_snap);
    let (supply, dropped_s) = snap_places_indexed(&idx, supply_raw, max_snap);
    warn_dropped("demand", &dropped_d);
    warn_dropped("supply", &dropped_s);
    if demand.is_empty() || supply.is_empty() {
        bail!("need at least one demand and one supply point after snapping");
    }
    eprintln!(
        "2SFCA ({decay:?}): {} demand, {} supply, {:.0} min catchment",
        demand.len(),
        supply.len(),
        minutes
    );
    let scores = two_sfca_decay(&g, &demand, &supply, minutes * 60.0, decay);
    println!("id,lon,lat,access");
    for s in &scores {
        println!(
            "{},{:.6},{:.6},{:.6e}",
            s.id, s.coord[0], s.coord[1], s.access
        );
    }
    Ok(())
}

// --- helpers ---------------------------------------------------------------

/// Encode `s` as a quoted JSON string literal, escaping `"`, `\` and control
/// characters per RFC 8259. Used for GTFS names/ids embedded in the hand-built
/// JSON emitted by `transit`/`multimodal` — a plain `"{}"` placeholder would
/// produce invalid JSON for names containing backslashes or control bytes (a
/// bare `.replace('"', "'")` only handles quotes).
fn json_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn load_graph(path: &PathBuf) -> Result<Graph> {
    let bytes = fs::read(path).with_context(|| format!("reading graph {}", path.display()))?;
    Graph::from_bytes(&bytes).map_err(|e| anyhow!("deserialize graph: {e}"))
}

fn parse_metric(metric: &str) -> Result<Metric> {
    match metric {
        "time" | "fastest" => Ok(Metric::Time),
        "distance" | "shortest" => Ok(Metric::Distance),
        other => bail!("unknown metric '{other}' (use time or distance)"),
    }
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
    validate_lon_lat(lon, lat)?;
    Ok([lon, lat])
}

/// Reject a non-finite or out-of-range `[lon, lat]` pair — shared by
/// `parse_coord` (route/isochrone) and `read_places` (matrix/access), which
/// previously skipped this check and could feed a huge-but-finite value
/// straight into the spatial index's grid arithmetic.
fn validate_lon_lat(lon: f64, lat: f64) -> Result<()> {
    if !lon.is_finite() || !(-180.0..=180.0).contains(&lon) {
        bail!("longitude out of range: {lon}");
    }
    if !lat.is_finite() || !(-90.0..=90.0).contains(&lat) {
        bail!("latitude out of range: {lat}");
    }
    Ok(())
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
        validate_lon_lat(lon, lat).with_context(|| format!("{}:{}", path.display(), i + 1))?;
        let value = f
            .get(3)
            .and_then(|v| v.trim().parse::<f64>().ok())
            .unwrap_or(1.0);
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
