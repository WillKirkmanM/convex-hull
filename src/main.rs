use std::cmp::Ordering;

/// Represents a 2D point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub x: f64,
    pub y: f64,
}

/// Calculates the squared Euclidean distance between two points.
/// We use squared distance to avoid floating-point errors from sqrt()
/// and for efficiency, as we only need it for comparison.
fn dist_sq(p1: Point, p2: Point) -> f64 {
    (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y)
}

/// Finds the orientation of the ordered triplet (p, q, r).
///
/// # Returns
/// * 0: Collinear
/// * 1: Clockwise
/// * 2: Counter-Clockwise
fn orientation(p: Point, q: Point, r: Point) -> i32 {
    let val = (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y);

    if val.abs() < 1e-9 {
        0 // Collinear
    } else if val > 0.0 {
        1 // Clockwise
    } else {
        2 // Counter-Clockwise
    }
}

/// Implements the Graham Scan algorithm to find the convex hull of a set of points.
///
/// # Arguments
/// * `points`: A mutable slice of `Point` structs. The slice will be sorted in place.
///
/// # Returns
/// A `Vec<Point>` containing the vertices of the convex hull in counter-clockwise order.
pub fn graham_scan(points: &mut [Point]) -> Vec<Point> {
    let n = points.len();
    if n < 3 {
        // Convex hull is not defined for fewer than 3 points,
        // so we return the original points.
        return points.to_vec();
    }

    // --- Step 1: Find the pivot (bottom-most, then left-most) ---
    let mut min_y_idx = 0;
    for i in 1..n {
        let p = points[i];
        let min_p = points[min_y_idx];

        if p.y < min_p.y || (p.y == min_p.y && p.x < min_p.x) {
            min_y_idx = i;
        }
    }

    // Swap the pivot to the first position
    points.swap(0, min_y_idx);
    let p0 = points[0];

    // --- Step 2: Sort all other points by polar angle relative to p0 ---
    let other_points = &mut points[1..];
    other_points.sort_by(|a, b| {
        let o = orientation(p0, *a, *b);
        if o == 0 {
            // If collinear, sort by distance (closer first)
            let dist_a = dist_sq(p0, *a);
            let dist_b = dist_sq(p0, *b);
            dist_a.partial_cmp(&dist_b).unwrap_or(Ordering::Equal)
        } else if o == 2 {
            // If counter-clockwise, 'a' comes before 'b'
            Ordering::Less
        } else {
            // If clockwise, 'b' comes before 'a'
            Ordering::Greater
        }
    });

    // --- Step 3: Filter collinear points ---
    // Keep only the farthest point for each unique angle.
    // Since we sorted by distance (closer first), we can just
    // iterate and replace the last-added point if the new one is
    // collinear.
    let mut filtered_points = Vec::new();
    filtered_points.push(points[0]); // Add p0
    filtered_points.push(points[1]); // Add first sorted point

    for i in 2..n {
        let last_added = *filtered_points.last().unwrap();
        if orientation(p0, last_added, points[i]) == 0 {
            // Collinear: replace the last point with this one (which is farther)
            *filtered_points.last_mut().unwrap() = points[i];
        } else {
            // Not collinear: add this point
            filtered_points.push(points[i]);
        }
    }

    let m = filtered_points.len();
    if m < 3 {
        // All points were collinear
        return filtered_points;
    }

    // --- Step 4: The Scan ---
    // Build the hull using a stack.
    let mut hull: Vec<Point> = Vec::new();
    hull.push(filtered_points[0]);
    hull.push(filtered_points[1]);

    for i in 2..m {
        let next_point = filtered_points[i];

        // Keep popping from the hull while the turn (next_to_top, top, next_point)
        // is not counter-clockwise (i.e., it's clockwise or collinear).
        while hull.len() >= 2 {
            let top = *hull.last().unwrap();
            let next_to_top = hull[hull.len() - 2];

            if orientation(next_to_top, top, next_point) == 2 {
                // This is a "left" (counter-clockwise) turn, which is good.
                break;
            }
            // This is a "right" (clockwise) or collinear turn. Pop the top.
            hull.pop();
        }
        
        hull.push(next_point);
    }

    hull
}

fn main() {
    let mut points = vec![
        Point { x: 0.0, y: 3.0 },
        Point { x: 1.0, y: 1.0 },
        Point { x: 2.0, y: 2.0 },
        Point { x: 4.0, y: 4.0 },
        Point { x: 0.0, y: 0.0 },
        Point { x: 1.0, y: 2.0 },
        Point { x: 3.0, y: 1.0 },
        Point { x: 3.0, y: 3.0 },
    ];

    println!("Original points: {:?}", points);

    let hull = graham_scan(&mut points);

    println!("---");
    println!("Convex Hull (in counter-clockwise order):");
    for point in hull {
        println!("  (x: {}, y: {})", point.x, point.y);
    }
}