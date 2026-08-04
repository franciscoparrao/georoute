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
    let h = (dlat * 0.5).sin().powi(2) + lat1.cos() * lat2.cos() * (dlon * 0.5).sin().powi(2);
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
    pts.sort_by(|p, q| p[0].total_cmp(&q[0]).then(p[1].total_cmp(&q[1])));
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
        while hull.len() >= lower_len && cross(hull[hull.len() - 2], hull[hull.len() - 1], p) <= 0.0
        {
            hull.pop();
        }
        hull.push(p);
    }
    hull.pop(); // last point equals the first of the lower hull
    hull.push(hull[0]); // close the ring
    hull
}

/// Corner → `[(neighbor corner, occupied cell owning that boundary edge)]`.
type CornerAdj = std::collections::HashMap<(i64, i64), Vec<((i64, i64), (i64, i64))>>;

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
    use std::collections::HashSet;
    if points.is_empty() {
        return Vec::new();
    }
    let cell = cell_deg.max(1e-9);
    let occ: HashSet<(i64, i64)> = points
        .iter()
        .map(|p| ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64))
        .collect();
    // Deterministic iteration order: `occ`'s `HashSet` order is reseeded per
    // process, and at a diagonal pinch point (two occupied cells touching
    // only at one shared corner) that order used to decide, arbitrarily and
    // irreproducibly, which of the 4 edges meeting there the walk below took
    // next — sometimes producing a self-crossing "bowtie" instead of the two
    // separate rings the pinch actually represents.
    let mut occ_sorted: Vec<(i64, i64)> = occ.iter().copied().collect();
    occ_sorted.sort_unstable();

    // Boundary edges as integer corner-pairs, each tagged with the occupied
    // cell it bounds; a cell side is on the boundary if the neighboring cell
    // across it is empty. Corners are shared exactly.
    let mut adj: CornerAdj = CornerAdj::new();
    let mut add_edge = |a: (i64, i64), b: (i64, i64), cell: (i64, i64)| {
        adj.entry(a).or_default().push((b, cell));
        adj.entry(b).or_default().push((a, cell));
    };
    for &(gx, gy) in &occ_sorted {
        let owner = (gx, gy);
        if !occ.contains(&(gx - 1, gy)) {
            add_edge((gx, gy), (gx, gy + 1), owner); // left
        }
        if !occ.contains(&(gx + 1, gy)) {
            add_edge((gx + 1, gy), (gx + 1, gy + 1), owner); // right
        }
        if !occ.contains(&(gx, gy - 1)) {
            add_edge((gx, gy), (gx + 1, gy), owner); // bottom
        }
        if !occ.contains(&(gx, gy + 1)) {
            add_edge((gx, gy + 1), (gx + 1, gy + 1), owner); // top
        }
    }

    // Stitch edges into closed rings by walking the adjacency, consuming edges.
    let mut used: HashSet<((i64, i64), (i64, i64))> = HashSet::new();
    let key = |a: (i64, i64), b: (i64, i64)| if a <= b { (a, b) } else { (b, a) };
    let mut rings = Vec::new();
    let mut corners: Vec<(i64, i64)> = adj.keys().copied().collect();
    corners.sort_unstable();
    for &start in &corners {
        // Each iteration finds an unused edge leaving `start` and walks a ring.
        while let Some(&(next, first_cell)) = adj[&start]
            .iter()
            .find(|&(n, _)| !used.contains(&key(start, *n)))
        {
            // Walk the ring.
            let mut ring = vec![start];
            used.insert(key(start, next));
            let mut cur = next;
            let mut prev = start;
            let mut via_cell = first_cell;
            while cur != start {
                ring.push(cur);
                // At a plain boundary turn, only one unused edge remains and
                // this preference is moot. At a diagonal pinch (up to 4 edges
                // meeting at one corner, 2 per touching cell), prefer the
                // edge belonging to the *same* cell as the one just
                // traversed — staying inside that cell's own loop instead of
                // crossing to the diagonally-touching cell's — so the pinch
                // resolves into two rings that touch at a point rather than
                // one ring that crosses itself there.
                let nxt = adj[&cur]
                    .iter()
                    .find(|&&(n, c)| n != prev && c == via_cell && !used.contains(&key(cur, n)))
                    .or_else(|| {
                        adj[&cur]
                            .iter()
                            .find(|&(n, _)| *n != prev && !used.contains(&key(cur, *n)))
                    })
                    .or_else(|| {
                        adj[&cur]
                            .iter()
                            .find(|&(n, _)| !used.contains(&key(cur, *n)))
                    });
                match nxt {
                    Some(&(n, c)) => {
                        used.insert(key(cur, n));
                        prev = cur;
                        cur = n;
                        via_cell = c;
                    }
                    None => break,
                }
            }
            if ring.len() >= 3 {
                ring.push(start); // close
                rings.push(
                    ring.iter()
                        .map(|&(cx, cy)| [cx as f64 * cell, cy as f64 * cell])
                        .collect(),
                );
            }
        }
    }
    rings
}

/// Signed shoelace area of a closed ring (first point repeated at the end).
/// Positive ⇒ counter-clockwise, negative ⇒ clockwise.
fn signed_area(ring: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for w in ring.windows(2) {
        a += w[0][0] * w[1][1] - w[1][0] * w[0][1];
    }
    a / 2.0
}

/// Ray-casting point-in-polygon test (even-odd rule). `ring` must be closed.
fn point_in_ring(p: [f64; 2], ring: &[[f64; 2]]) -> bool {
    let mut inside = false;
    for w in ring.windows(2) {
        let (a, b) = (w[0], w[1]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x_at_p = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if p[0] < x_at_p {
                inside = !inside;
            }
        }
    }
    inside
}

/// Classify boundary rings (as returned by [`concave_hull_grid`]) into
/// GeoJSON-ready polygons — `[exterior, hole, hole, ...]` per polygon,
/// exterior wound counter-clockwise and holes clockwise (RFC 7946 §3.1.6).
///
/// Rings never cross here (they're cell-grid boundaries), so containment is a
/// strict tree: a ring nested inside an odd number of other rings is a hole
/// of the smallest ring that contains it (its immediate parent); nested
/// inside an even number (including zero) it's a new polygon's exterior.
/// Without this, every ring — hole or not — would render as its own filled
/// polygon, painting over the area it should instead cut out of.
pub fn rings_to_polygons(rings: &[Vec<[f64; 2]>]) -> Vec<Vec<Vec<[f64; 2]>>> {
    let n = rings.len();
    // `containers[i]` = indices of every ring that contains ring `i`.
    let containers: Vec<Vec<usize>> = (0..n)
        .map(|i| {
            let probe = rings[i][0];
            (0..n)
                .filter(|&j| j != i && point_in_ring(probe, &rings[j]))
                .collect()
        })
        .collect();
    let area = |i: usize| signed_area(&rings[i]).abs();

    let mut polygons: Vec<Vec<Vec<[f64; 2]>>> = Vec::new();
    let mut exterior_index: std::collections::HashMap<usize, usize> =
        std::collections::HashMap::new();
    for i in 0..n {
        if containers[i].len().is_multiple_of(2) {
            let mut ring = rings[i].clone();
            if signed_area(&ring) < 0.0 {
                ring.reverse(); // exterior must be CCW
            }
            exterior_index.insert(i, polygons.len());
            polygons.push(vec![ring]);
        }
    }
    for i in 0..n {
        if !containers[i].len().is_multiple_of(2) {
            // The immediate parent is the smallest ring that still contains
            // it — always an exterior, since containment depth alternates
            // parity one step at a time in a strict nesting tree.
            let parent = containers[i]
                .iter()
                .copied()
                .min_by(|&a, &b| area(a).total_cmp(&area(b)))
                .expect("a hole always has at least one container");
            let &poly_i = exterior_index
                .get(&parent)
                .expect("a hole's immediate parent must be an exterior ring");
            let mut ring = rings[i].clone();
            if signed_area(&ring) > 0.0 {
                ring.reverse(); // holes must be CW
            }
            polygons[poly_i].push(ring);
        }
    }
    polygons
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Shoelace area of a closed ring (absolute, in coordinate units²).
    fn area(ring: &[[f64; 2]]) -> f64 {
        signed_area(ring).abs()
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
        assert!(
            concave < convex,
            "concave {concave} should be < convex {convex}"
        );
    }

    #[test]
    fn concave_hull_empty_input() {
        assert!(concave_hull_grid(&[], 1.0).is_empty());
    }

    #[test]
    fn concave_hull_grid_resolves_a_diagonal_pinch_without_crossing_or_nondeterminism() {
        // Two cells touching only at one shared corner: (0,0) and (1,1)
        // occupied, (1,0) and (0,1) empty. Must resolve into two separate
        // unit-square rings touching at that corner, not one self-crossing
        // "bowtie" — and the same way on every call (previously depended on
        // `HashSet` iteration order, reseeded per process).
        let points = [[0.5, 0.5], [1.5, 1.5]];
        let first = concave_hull_grid(&points, 1.0);
        for _ in 0..20 {
            assert_eq!(
                concave_hull_grid(&points, 1.0),
                first,
                "must be deterministic across calls"
            );
        }
        assert_eq!(
            first.len(),
            2,
            "two separate rings, not one crossing bowtie"
        );
        for ring in &first {
            assert_eq!(ring.len(), 5, "each a plain closed unit square");
            assert!((area(ring) - 1.0).abs() < 1e-9, "unit area, got {ring:?}");
        }
    }

    #[test]
    fn concave_hull_grid_resolves_a_chain_of_diagonal_pinches() {
        // A diagonal chain of 3 cells, each touching the next at exactly one
        // corner: (0,0)-(1,1)-(2,2). Two pinch points; each cell must still
        // resolve to its own separate unit square.
        let points = [[0.5, 0.5], [1.5, 1.5], [2.5, 2.5]];
        let first = concave_hull_grid(&points, 1.0);
        for _ in 0..20 {
            assert_eq!(concave_hull_grid(&points, 1.0), first);
        }
        assert_eq!(first.len(), 3, "three separate rings");
        for ring in &first {
            assert_eq!(ring.len(), 5);
            assert!((area(ring) - 1.0).abs() < 1e-9, "unit area, got {ring:?}");
        }
    }

    /// A square ring, closed, in the given orientation.
    fn square(x0: f64, y0: f64, x1: f64, y1: f64, ccw: bool) -> Vec<[f64; 2]> {
        let ring = if ccw {
            vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1], [x0, y0]]
        } else {
            vec![[x0, y0], [x0, y1], [x1, y1], [x1, y0], [x0, y0]]
        };
        // Sanity-check the helper itself agrees with `signed_area`'s sign.
        assert_eq!(signed_area(&ring) > 0.0, ccw);
        ring
    }

    #[test]
    fn rings_to_polygons_single_exterior_has_no_holes() {
        let polys = rings_to_polygons(&[square(0.0, 0.0, 10.0, 10.0, false)]);
        assert_eq!(polys.len(), 1);
        assert_eq!(polys[0].len(), 1, "no containers ⇒ no holes");
        assert!(
            signed_area(&polys[0][0]) > 0.0,
            "exterior must be wound CCW"
        );
    }

    #[test]
    fn rings_to_polygons_nests_a_hole_under_its_exterior() {
        // A hole ring nested inside an exterior must become that polygon's
        // second ring (RFC 7946 `[exterior, hole]`), not its own separate
        // filled polygon painted on top.
        let outer = square(0.0, 0.0, 10.0, 10.0, true);
        let hole = square(3.0, 3.0, 7.0, 7.0, true); // input orientation shouldn't matter
        let polys = rings_to_polygons(&[outer, hole]);
        assert_eq!(polys.len(), 1, "one exterior, one hole ⇒ one polygon");
        assert_eq!(polys[0].len(), 2);
        assert!(signed_area(&polys[0][0]) > 0.0, "exterior must be CCW");
        assert!(signed_area(&polys[0][1]) < 0.0, "hole must be CW");
    }

    #[test]
    fn rings_to_polygons_separates_an_island_inside_a_hole() {
        // outer (region) > hole (unreachable lake) > island (reachable
        // patch inside the lake). Depth 0/1/2 ⇒ exterior/hole/exterior: two
        // GeoJSON polygons — [outer, hole] and a standalone [island].
        let outer = square(0.0, 0.0, 10.0, 10.0, true);
        let hole = square(3.0, 3.0, 7.0, 7.0, false);
        let island = square(4.0, 4.0, 6.0, 6.0, false);
        let polys = rings_to_polygons(&[outer, hole, island]);
        assert_eq!(polys.len(), 2);
        let with_hole = polys
            .iter()
            .find(|p| p.len() == 2)
            .expect("outer+hole polygon");
        let standalone = polys.iter().find(|p| p.len() == 1).expect("island polygon");
        assert!(signed_area(&with_hole[0]) > 0.0);
        assert!(signed_area(&with_hole[1]) < 0.0);
        assert!(
            signed_area(&standalone[0]) > 0.0,
            "the island is itself an exterior, wound CCW"
        );
    }

    #[test]
    fn rings_to_polygons_keeps_disjoint_exteriors_separate() {
        // Two side-by-side squares, neither containing the other.
        let a = square(0.0, 0.0, 5.0, 5.0, true);
        let b = square(10.0, 0.0, 15.0, 5.0, false);
        let polys = rings_to_polygons(&[a, b]);
        assert_eq!(polys.len(), 2);
        assert!(polys.iter().all(|p| p.len() == 1));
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
