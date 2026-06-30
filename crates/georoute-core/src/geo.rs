//! Lightweight geographic primitives: great-circle distance and convex hull.
//!
//! Kept dependency-free on purpose — georoute only needs a handful of geometric
//! operations and pulling a full geometry stack would dwarf the rest of the
//! crate. Concave hulls (alpha shapes) for tighter isochrones are a v0.2 item.

/// Mean Earth radius in meters (WGS84 authalic sphere).
pub const EARTH_RADIUS_M: f64 = 6_371_008.8;

/// Great-circle (haversine) distance in meters between two `[lon, lat]` points
/// given in decimal degrees.
#[inline]
pub fn haversine(a: [f64; 2], b: [f64; 2]) -> f64 {
    let (lon1, lat1) = (a[0].to_radians(), a[1].to_radians());
    let (lon2, lat2) = (b[0].to_radians(), b[1].to_radians());
    let dlat = lat2 - lat1;
    let dlon = lon2 - lon1;
    let h = (dlat * 0.5).sin().powi(2)
        + lat1.cos() * lat2.cos() * (dlon * 0.5).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().asin()
}

/// Cross product of vectors (o->a) and (o->b). Positive ⇒ counter-clockwise turn.
#[inline]
fn cross(o: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Convex hull of a set of `[lon, lat]` points via Andrew's monotone chain.
///
/// Returns the hull vertices in counter-clockwise order, closed (first point
/// repeated at the end) so the result is directly usable as a GeoJSON polygon
/// ring. Degenerate inputs (< 3 unique points) return the input deduplicated.
pub fn convex_hull(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut pts: Vec<[f64; 2]> = points.to_vec();
    pts.sort_by(|p, q| {
        p[0].partial_cmp(&q[0])
            .unwrap()
            .then(p[1].partial_cmp(&q[1]).unwrap())
    });
    pts.dedup();
    let n = pts.len();
    if n < 3 {
        return pts;
    }

    let mut hull: Vec<[f64; 2]> = Vec::with_capacity(2 * n);
    // Lower hull.
    for &p in &pts {
        while hull.len() >= 2 && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0 {
            hull.pop();
        }
        hull.push(p);
    }
    // Upper hull.
    let lower_len = hull.len() + 1;
    for &p in pts.iter().rev() {
        while hull.len() >= lower_len
            && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
        {
            hull.pop();
        }
        hull.push(p);
    }
    hull.pop(); // last point equals the first of the lower hull
    hull.push(hull[0]); // close the ring
    hull
}

/// Concave hull of a point set via a uniform grid, returning the boundary
/// ring(s) of the region covered by occupied cells.
///
/// Each `[lon, lat]` point marks the cell of side `cell_deg` it falls in; the
/// outline is the set of cell edges adjacent to an empty cell, stitched into
/// closed rings. Unlike [`convex_hull`], this hugs concavities (coastlines,
/// dead-end valleys) and can return several disjoint rings — at the cost of an
/// axis-aligned, resolution-dependent boundary. Returns an empty `Vec` if no
/// points are given.
pub fn concave_hull_grid(points: &[[f64; 2]], cell_deg: f64) -> Vec<Vec<[f64; 2]>> {
    use std::collections::{HashMap, HashSet};
    if points.is_empty() {
        return Vec::new();
    }
    let cell = cell_deg.max(1e-9);
    let occ: HashSet<(i64, i64)> = points
        .iter()
        .map(|p| ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64))
        .collect();

    // Boundary edges as integer corner-pairs; a cell side is on the boundary if
    // the neighboring cell across it is empty. Corners are shared exactly.
    let mut adj: HashMap<(i64, i64), Vec<(i64, i64)>> = HashMap::new();
    let mut add_edge = |a: (i64, i64), b: (i64, i64)| {
        adj.entry(a).or_default().push(b);
        adj.entry(b).or_default().push(a);
    };
    for &(gx, gy) in &occ {
        if !occ.contains(&(gx - 1, gy)) {
            add_edge((gx, gy), (gx, gy + 1)); // left
        }
        if !occ.contains(&(gx + 1, gy)) {
            add_edge((gx + 1, gy), (gx + 1, gy + 1)); // right
        }
        if !occ.contains(&(gx, gy - 1)) {
            add_edge((gx, gy), (gx + 1, gy)); // bottom
        }
        if !occ.contains(&(gx, gy + 1)) {
            add_edge((gx, gy + 1), (gx + 1, gy + 1)); // top
        }
    }

    // Stitch edges into closed rings by walking the adjacency, consuming edges.
    let mut used: HashSet<((i64, i64), (i64, i64))> = HashSet::new();
    let key = |a: (i64, i64), b: (i64, i64)| if a <= b { (a, b) } else { (b, a) };
    let mut rings = Vec::new();
    let corners: Vec<(i64, i64)> = adj.keys().copied().collect();
    for &start in &corners {
        loop {
            // Find an unused edge leaving `start`.
            let Some(&next) =
                adj[&start].iter().find(|&&n| !used.contains(&key(start, n)))
            else {
                break;
            };
            // Walk the ring.
            let mut ring = vec![start];
            used.insert(key(start, next));
            let mut cur = next;
            let mut prev = start;
            while cur != start {
                ring.push(cur);
                let nxt = adj[&cur]
                    .iter()
                    .copied()
                    .find(|&n| n != prev && !used.contains(&key(cur, n)))
                    .or_else(|| adj[&cur].iter().copied().find(|&n| !used.contains(&key(cur, n))));
                match nxt {
                    Some(n) => {
                        used.insert(key(cur, n));
                        prev = cur;
                        cur = n;
                    }
                    None => break,
                }
            }
            if ring.len() >= 3 {
                ring.push(start); // close
                rings.push(ring.iter().map(|&(cx, cy)| [cx as f64 * cell, cy as f64 * cell]).collect());
            }
        }
    }
    rings
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Shoelace area of a closed ring (absolute, in coordinate units²).
    fn area(ring: &[[f64; 2]]) -> f64 {
        let mut a = 0.0;
        for w in ring.windows(2) {
            a += w[0][0] * w[1][1] - w[1][0] * w[0][1];
        }
        a.abs() / 2.0
    }

    #[test]
    fn concave_hull_hugs_an_l_shape() {
        // A dense L-shaped cloud: the convex hull fills the missing quadrant,
        // the concave hull does not, so its area is clearly smaller (the cell
        // margin is negligible at this resolution).
        let mut pts = Vec::new();
        for i in 0..=100 {
            for j in 0..=100 {
                let (x, y) = (i as f64, j as f64);
                if x <= 40.0 || y <= 40.0 {
                    pts.push([x, y]);
                }
            }
        }
        let convex = area(&convex_hull(&pts));
        let rings = concave_hull_grid(&pts, 1.0);
        assert!(!rings.is_empty());
        let concave: f64 = rings.iter().map(|r| area(r)).sum();
        assert!(concave < convex, "concave {concave} should be < convex {convex}");
    }

    #[test]
    fn concave_hull_empty_input() {
        assert!(concave_hull_grid(&[], 1.0).is_empty());
    }

    #[test]
    fn haversine_known_distance() {
        // Santiago (Plaza de Armas) to Valparaíso (~100 km apart).
        let stgo = [-70.6506, -33.4372];
        let valpo = [-71.6127, -33.0472];
        let d = haversine(stgo, valpo);
        assert!((d - 96_000.0).abs() < 5_000.0, "got {d} m");
    }

    #[test]
    fn haversine_zero() {
        let p = [-70.6, -33.4];
        assert!(haversine(p, p) < 1e-6);
    }

    #[test]
    fn hull_of_square_with_interior_point() {
        let pts = [
            [0.0, 0.0],
            [1.0, 0.0],
            [1.0, 1.0],
            [0.0, 1.0],
            [0.5, 0.5], // interior, must be dropped
        ];
        let hull = convex_hull(&pts);
        // 4 corners + closing point
        assert_eq!(hull.len(), 5);
        assert_eq!(hull[0], hull[hull.len() - 1]);
        assert!(!hull[..hull.len() - 1].contains(&[0.5, 0.5]));
    }
}
