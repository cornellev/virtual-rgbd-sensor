use crate::segmentation::{GROUND_ID, NUM_COLS, NUM_RINGS, RangeGraph};
use std::collections::VecDeque;

// Implementation of the ground labelling in "Efficient Online Segmentation for
// Sparse 3D Laser Scans" by Bogoslavskyi and Stachniss (2016), Alg. 1.

// assumptions:
// 1) the sensor's roll/pitch relative to the ground is known (config.yaml
//    lidar_roll_deg / lidar_pitch_deg); the decoder levels points with it
// 2) assume the curvature of the ground is low
// 3) assume the robot observes the ground plane at least in some pixels
//    of the lowest row of the range image

/// Max inclination of the lowest segment in a column (between rings 0 and 1)
/// for it to seed a BFS. Not in Alg. 1 itself, but in the authors' code
/// (depth_clustering): without it a column whose lowest beam hits an obstacle
/// would grow a "ground" region up that obstacle.
const SEED_MAX_ANGLE_DEG: f32 = 5.0;
/// Max difference in inclination between neighboring cells of M for both to
/// be ground (the paper's 5 deg).
const NEIGHBOR_MAX_ANGLE_DIFF_DEG: f32 = 5.0;

/// Rows of M: one less than the range graph, since each angle is between two
/// neighboring rings.
const M_ROWS: usize = NUM_RINGS - 1;

/// Range-graph columns merged into one column of M. The range graph's
/// columns (0.1 deg) are finer than the lidar's firing step (0.2 deg at
/// 600 rpm, 0.4 deg at 1200 rpm), and each channel has its own azimuth
/// offset, so neighboring rings land in *different* columns -- ring r and
/// r + 1 are almost never both valid in the same column. Merging columns
/// gives every ring a point in (nearly) every column of M again.
const COLS_PER_CELL: usize = 4;
const M_COLS: usize = NUM_COLS / COLS_PER_CELL;

/// The point standing in for ring `ring` in M column `mc`: the closest valid
/// one among its COLS_PER_CELL range-graph columns (same "closer wins" rule as
/// `RangeGraph::insert`).
fn cell_node(range_graph: &RangeGraph, ring: usize, mc: usize) -> Option<usize> {
    (mc * COLS_PER_CELL..(mc + 1) * COLS_PER_CELL)
        .map(|c| ring * NUM_COLS + c)
        .filter(|&i| range_graph.nodes[i].valid)
        .min_by(|&a, &b| range_graph.nodes[a].range.total_cmp(&range_graph.nodes[b].range))
}

/// M(r, c) for r in 0..M_ROWS: turning each column c of the range image R
/// into a stack of angles alpha_{r,c}, where each angle is the inclination of
/// the line connecting points A and B derived from range readings R_{r,c} and
/// R_{r+1,c} in neighboring rows r, r+1 of the range image. NaN when either
/// cell is empty, so any comparison against it is false and the BFS stops
/// there.
fn matrix_of_angles(range_graph: &RangeGraph) -> Vec<f32> {
    let mut matrix = vec![f32::NAN; M_ROWS * M_COLS];
    for r in 0..M_ROWS {
        for c in 0..M_COLS {
            let (Some(a), Some(b)) = (cell_node(range_graph, r, c), cell_node(range_graph, r + 1, c)) else {
                continue;
            };
            let (a, b) = (&range_graph.nodes[a], &range_graph.nodes[b]);
            // From the levelled points (z = true up, see DriverConfig::level)
            // rather than range * sin/cos(beam elevation), so a tilted mount
            // doesn't make flat ground look inclined (+pitch ahead, -pitch
            // behind). Same as the paper's formula for a level mount.
            // dz = |z_{r+1,c} - z_{r,c}|, dx = horizontal range difference
            let dz = (b.z - a.z).abs();
            // Signed, unlike the paper: the higher beam landing horizontally
            // *closer* than the lower one means it hit the face of something,
            // and atan2 then gives > 90 deg, which never passes as ground.
            let dx = b.x.hypot(b.y) - a.x.hypot(a.y);
            matrix[r * M_COLS + c] = dz.atan2(dx);
        }
    }
    matrix
}

/// Alg. 1 LabelGround: for c = 1..R_cols, if M(0, c) is not labelled then
/// LabelGroundBFS(0, c). Then every range-graph node whose segments of M are
/// all ground (see `node_is_ground`) gets `beta = GROUND_ID`, which
/// first/second segmentation then skip. Returns the number of nodes labelled
/// ground.
pub fn label_ground(range_graph: &mut RangeGraph) -> usize {
    let matrix = matrix_of_angles(range_graph);
    let mut labelled = vec![false; matrix.len()];
    let seed_max = SEED_MAX_ANGLE_DEG.to_radians();

    for c in 0..M_COLS {
        let idx = c; // M(0, c): row 0
        // `!(x < max)` rather than `x >= max` so NaN (empty cell) is skipped too
        if labelled[idx] || !(matrix[idx] < seed_max) {
            continue;
        }
        // so here, row 0 is the lidar ring closest to the vehicle, and we are assuming
        // that some points within this ring contain the ground
        // this assumes that the vehicle is properly segmented and filtered out prior
        // to ground seg (which shouldn't be bad tbh)
        label_ground_bfs(&matrix, &mut labelled, 0, c);
    }

    let mut count = 0;
    for ring in 0..NUM_RINGS {
        for c in 0..M_COLS {
            if !node_is_ground(&matrix, &labelled, ring, c) {
                continue;
            }
            for col in c * COLS_PER_CELL..(c + 1) * COLS_PER_CELL {
                let node = &mut range_graph.nodes[ring * NUM_COLS + col];
                if node.valid && node.beta != GROUND_ID {
                    node.beta = GROUND_ID;
                    count += 1;
                }
            }
        }
    }
    count
}

// a point is defined as ground only if the segment below and above is labelled ground
fn node_is_ground(matrix: &[f32], labelled: &[bool], ring: usize, c: usize) -> bool {
    // Some(labelled) for an existing segment, None for a NaN or off-the-end one
    let segment = |r: usize| {
        let i = r * M_COLS + c;
        (!matrix[i].is_nan()).then(|| labelled[i])
    };
    let below = if ring > 0 { segment(ring - 1) } else { None };
    let above = if ring < M_ROWS { segment(ring) } else { None };
    match (below, above) {
        (Some(b), Some(a)) => b && a,
        (Some(only), None) | (None, Some(only)) => only,
        (None, None) => false,
    }
}

/// Alg. 1 LabelGroundBFS: flood-fills from M(r0, c0) to 4-neighbors whose
/// inclination differs by less than NEIGHBOR_MAX_ANGLE_DIFF_DEG. Rings don't
/// wrap (there's nothing below the lowest beam), columns do (360 deg scan).
fn label_ground_bfs(matrix: &[f32], labelled: &mut [bool], r0: usize, c0: usize) {
    const OFFSETS: [(i32, i32); 4] = [(-1, 0), (1, 0), (0, -1), (0, 1)];
    let max_diff = NEIGHBOR_MAX_ANGLE_DIFF_DEG.to_radians();

    let mut queue = VecDeque::new();
    // label on push, not pop, so a cell is never queued twice
    labelled[r0 * M_COLS + c0] = true;
    queue.push_back((r0, c0));

    while let Some((r, c)) = queue.pop_front() {
        let angle = matrix[r * M_COLS + c];
        for (dr, dc) in OFFSETS {
            let nr = r as i32 + dr;
            if nr < 0 || nr >= M_ROWS as i32 {
                continue;
            }
            let nr = nr as usize;
            let nc = (c as i32 + dc).rem_euclid(M_COLS as i32) as usize;
            let n = nr * M_COLS + nc;
            if labelled[n] {
                continue;
            }
            if (angle - matrix[n]).abs() < max_diff {
                labelled[n] = true;
                queue.push_back((nr, nc));
            }
        }
    }
}
