//! Micro-benchmark: spatial index vs brute-force nearest-node snapping.
use georoute_core::{Profile, index::SpatialIndex, osm};
use std::time::Instant;
fn main() {
    let path = std::env::args().nth(1).expect("usage: snap_bench <pbf>");
    let (g, _stats) = osm::graph_from_pbf(&path, &Profile::car()).unwrap();
    println!("Graph: {} nodes", g.num_nodes());
    // deterministic pseudo-random points in the graph bbox
    let (mut lo, mut la, mut hi, mut ha) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
    for c in &g.coords {
        lo = lo.min(c[0]);
        la = la.min(c[1]);
        hi = hi.max(c[0]);
        ha = ha.max(c[1]);
    }
    let n = 300;
    let pts: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let fx = ((i * 2654435761u64 as usize) % 1000) as f64 / 1000.0;
            let fy = ((i * 40503usize) % 1000) as f64 / 1000.0;
            [lo + fx * (hi - lo), la + fy * (ha - la)]
        })
        .collect();

    let t = Instant::now();
    let mut acc = 0.0;
    for p in &pts {
        if let Some((_, d)) = g.nearest_node(*p) {
            acc += d;
        }
    }
    let brute = t.elapsed();
    println!(
        "brute-force nearest_node: {} pts in {:?} ({:.1} us/query)",
        n,
        brute,
        brute.as_micros() as f64 / n as f64
    );

    let t = Instant::now();
    let idx = SpatialIndex::build(&g);
    let build = t.elapsed();
    println!("index build ({} segs): {:?}", idx.len(), build);
    let t = Instant::now();
    let mut acc2 = 0.0;
    for p in &pts {
        if let Some(s) = idx.snap(*p) {
            acc2 += s.dist_m;
        }
    }
    let ix = t.elapsed();
    println!(
        "index snap:               {} pts in {:?} ({:.2} us/query)",
        n,
        ix,
        ix.as_micros() as f64 / n as f64
    );
    println!(
        "speedup: {:.0}x  (sanity: avg dist brute {:.0}m vs index {:.0}m)",
        brute.as_secs_f64() / ix.as_secs_f64(),
        acc / n as f64,
        acc2 / n as f64
    );
}
