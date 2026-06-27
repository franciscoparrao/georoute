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

#[cfg(test)]
mod tests {
    use super::*;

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
