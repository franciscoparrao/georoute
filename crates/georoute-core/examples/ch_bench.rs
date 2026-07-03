//! Benchmark + correctness check for Contraction Hierarchies on a real extract.
//!
//!     cargo run --release -p georoute-core --example ch_bench -- area.osm.pbf [n_queries]
//!
//! Builds a CH, verifies every query result against plain Dijkstra, and reports
//! the query speedup.

use std::time::Instant;

use georoute_core::algo::{Metric, dijkstra_path};
use georoute_core::ch::{Ch, ChScratch};
use georoute_core::{Profile, osm};

fn main() {
    let path = std::env::args().nth(1).expect("usage: ch_bench <pbf> [n]");
    let nq: usize = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(2000);

    let (g, _stats) = osm::graph_from_pbf(&path, &Profile::car()).unwrap();
    let n = g.num_nodes();
    println!("Graph: {} nodes, {} edges", n, g.num_edges());

    let t = Instant::now();
    let ch = Ch::build(&g, Metric::Time);
    println!(
        "CH build: {:.1?}  ({} shortcuts, +{:.0}% edges)",
        t.elapsed(),
        ch.num_shortcuts(),
        100.0 * ch.num_shortcuts() as f64 / g.num_edges() as f64
    );

    // Deterministic query pairs.
    let pair = |i: usize| {
        let a = (i.wrapping_mul(2654435761)) % n;
        let b = (i.wrapping_mul(40503) + 7) % n;
        (a as u32, b as u32)
    };

    // Correctness: CH distance must equal Dijkstra distance.
    let mut sc = ChScratch::new(n);
    let mut mismatches = 0;
    let check = nq.min(500);
    for i in 0..check {
        let (s, d) = pair(i);
        let dij = dijkstra_path(&g, s, d).map(|p| p.time_s);
        let chr = ch.query(&mut sc, s, d).map(|(w, _)| w);
        let ok = match (dij, chr) {
            (None, None) => true,
            (Some(a), Some(b)) => (a - b).abs() < 1e-6,
            _ => false,
        };
        if !ok {
            mismatches += 1;
            if mismatches <= 3 {
                println!("  MISMATCH {s}->{d}: dijkstra {dij:?} vs ch {chr:?}");
            }
        }
    }
    println!(
        "Correctness: {}/{} match Dijkstra",
        check - mismatches,
        check
    );

    // Timing: CH queries.
    let t = Instant::now();
    let mut acc = 0.0;
    for i in 0..nq {
        let (s, d) = pair(i);
        if let Some((w, _)) = ch.query(&mut sc, s, d) {
            acc += w;
        }
    }
    let ch_time = t.elapsed();

    // Timing: plain Dijkstra over the same pairs.
    let t = Instant::now();
    let mut acc2 = 0.0;
    let dij_n = nq.min(300); // Dijkstra is slow; sample fewer
    for i in 0..dij_n {
        let (s, d) = pair(i);
        if let Some(p) = dijkstra_path(&g, s, d) {
            acc2 += p.time_s;
        }
    }
    let dij_time = t.elapsed();

    let ch_us = ch_time.as_micros() as f64 / nq as f64;
    let dij_us = dij_time.as_micros() as f64 / dij_n as f64;
    println!("CH query:       {nq} queries, {:.1} us/query", ch_us);
    println!("Dijkstra query: {dij_n} queries, {:.0} us/query", dij_us);
    println!(
        "Speedup: {:.0}x  (checksum {:.0}/{:.0})",
        dij_us / ch_us,
        acc,
        acc2
    );
}
