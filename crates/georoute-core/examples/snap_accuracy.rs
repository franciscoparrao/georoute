//! Validates that snapping measures distance to the *road*, not to the chord
//! between an edge's endpoints.
//!
//! Degree-2 compaction (`osm::graph_from_pbf`) collapses a curve into a single
//! graph edge and keeps its shape as interior geometry. `SpatialIndex` must
//! project onto that shape; projecting onto the endpoint-to-endpoint chord
//! instead used to misreport distances by up to hundreds of metres on the
//! network's longest compacted edges.
//!
//! Reports the discrepancy between the index's own `dist_m` and a distance
//! recomputed independently from `Graph::edge_interior`. Every quantile should
//! read 0.0; anything else is a regression.
//!
//!   cargo run --release --example snap_accuracy -- data/santiago-car.grt 20000
use georoute_core::{Graph, geo::haversine, index::SpatialIndex};

fn seg_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let cos = p[1].to_radians().cos();
    let (px, py) = ((p[0] - a[0]) * cos, p[1] - a[1]);
    let (bx, by) = ((b[0] - a[0]) * cos, b[1] - a[1]);
    let d2 = bx * bx + by * by;
    let t = if d2 > 0.0 {
        ((px * bx + py * by) / d2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    haversine(p, [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t])
}

fn main() {
    let g = Graph::from_bytes(&std::fs::read(std::env::args().nth(1).unwrap()).unwrap()).unwrap();
    let idx = SpatialIndex::build(&g);
    let n: usize = std::env::args().nth(2).map_or(5000, |s| s.parse().unwrap());
    let (lo, la, hi, ha) = (-70.78, -33.62, -70.52, -33.38);

    let (mut seed, mut rows) = (42u64, Vec::new());
    let mut rnd = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut interior_hits = 0usize;
    for _ in 0..n {
        let p = [lo + rnd() * (hi - lo), la + rnd() * (ha - la)];
        let Some(s) = idx.snap(p) else { continue };
        let seg = idx.segment(s.seg);
        // Reconstruir la polilinea u->v de forma independiente al indice:
        // edge_interior esta en direccion de viaje, asi que la arista rev
        // (v->u) hay que invertirla.
        let mut geom = vec![seg.cu];
        match (seg.fwd, seg.rev) {
            (Some(e), _) => geom.extend_from_slice(g.edge_interior(e as usize)),
            (None, Some(e)) => geom.extend(g.edge_interior(e as usize).iter().rev().copied()),
            (None, None) => continue,
        }
        if geom.len() == 1 {
            continue;
        } // arista simple: cuerda == geometria
        interior_hits += 1;
        geom.push(seg.cv);
        let real = geom
            .windows(2)
            .map(|w| seg_dist(p, w[0], w[1]))
            .fold(f64::INFINITY, f64::min);
        rows.push((s.dist_m, real, haversine(seg.cu, seg.cv)));
    }

    let mut err: Vec<f64> = rows.iter().map(|(c, r, _)| c - r).collect();
    err.sort_by(f64::total_cmp);
    let q = |f: f64| err[((err.len() - 1) as f64 * f) as usize];
    let under = err.iter().filter(|e| **e < -1.0).count();
    let over = err.iter().filter(|e| **e > 1.0).count();
    println!("snaps landing on a compacted edge: {interior_hits}/{n}");
    println!("discrepancy (index dist_m - independently recomputed), metres:");
    println!(
        "  median {:.1}   p90 {:.1}   p99 {:.1}   max {:.1}   min {:.1}",
        q(0.5),
        q(0.9),
        q(0.99),
        err[err.len() - 1],
        err[0]
    );
    println!(
        "  understates by >1 m: {under} ({:.1}%)   overstates by >1 m: {over} ({:.1}%)",
        100.0 * under as f64 / err.len() as f64,
        100.0 * over as f64 / err.len() as f64
    );
    let mut absl: Vec<f64> = rows.iter().map(|(c, r, _)| (c - r).abs()).collect();
    absl.sort_by(f64::total_cmp);
    println!(
        "  |discrepancy|: median {:.1} m  p90 {:.1} m  p99 {:.1} m",
        absl[absl.len() / 2],
        absl[(absl.len() * 9) / 10],
        absl[(absl.len() * 99) / 100]
    );
    let mut chord: Vec<f64> = rows.iter().map(|(_, _, c)| *c).collect();
    chord.sort_by(f64::total_cmp);
    println!(
        "chord length of those edges: median {:.0} m  p90 {:.0} m  max {:.0} m",
        chord[chord.len() / 2],
        chord[(chord.len() * 9) / 10],
        chord[chord.len() - 1]
    );
}
