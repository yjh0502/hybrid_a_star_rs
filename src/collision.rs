use crate::map::OccupancyGrid;
use crate::math::{GridIndex2, Vec2, Vec3};

#[derive(Clone, Debug)]
pub struct VehicleShape {
    pub length: f64,
    pub width: f64,
    pub rear_axle_dist: f64,
    pub corners: [Vec2; 4],
    pub edge_samples: Vec<Vec2>,
}

impl VehicleShape {
    pub fn new(length: f64, width: f64, rear_axle_dist: f64, step_size: f64) -> Self {
        let corners = [
            Vec2::new(-rear_axle_dist, width / 2.0),
            Vec2::new(length - rear_axle_dist, width / 2.0),
            Vec2::new(length - rear_axle_dist, -width / 2.0),
            Vec2::new(-rear_axle_dist, -width / 2.0),
        ];

        let edge_samples = discretize_edges(&corners, step_size);

        Self {
            length,
            width,
            rear_axle_dist,
            corners,
            edge_samples,
        }
    }

    pub fn transformed_corners(&self, pose: Vec3) -> [Vec2; 4] {
        let cos_t = pose.z.cos();
        let sin_t = pose.z.sin();
        let mut transformed = [Vec2::zero(); 4];
        for (idx, corner) in self.corners.iter().enumerate() {
            let x = cos_t * corner.x - sin_t * corner.y + pose.x;
            let y = sin_t * corner.x + cos_t * corner.y + pose.y;
            transformed[idx] = Vec2::new(x, y);
        }
        transformed
    }
}

pub fn check_collision(grid: &OccupancyGrid, shape: &VehicleShape, pose: Vec3) -> bool {
    let corners = shape.transformed_corners(pose);
    let idx0 = coordinate_to_grid(grid, corners[0]);
    let idx1 = coordinate_to_grid(grid, corners[1]);
    let idx2 = coordinate_to_grid(grid, corners[2]);
    let idx3 = coordinate_to_grid(grid, corners[3]);

    if !line_check(grid, idx1, idx0) {
        return false;
    }
    if !line_check(grid, idx2, idx1) {
        return false;
    }
    if !line_check(grid, idx3, idx2) {
        return false;
    }
    if !line_check(grid, idx0, idx3) {
        return false;
    }

    true
}

pub fn coordinate_to_grid(grid: &OccupancyGrid, pt: Vec2) -> GridIndex2 {
    let x = ((pt.x - grid.origin.x) / grid.resolution).floor() as i32;
    let y = ((pt.y - grid.origin.y) / grid.resolution).floor() as i32;
    GridIndex2::new(x, y)
}

fn line_check(grid: &OccupancyGrid, start: GridIndex2, end: GridIndex2) -> bool {
    let mut x0 = start.x;
    let mut y0 = start.y;
    let mut x1 = end.x;
    let mut y1 = end.y;

    let steep = (y1 - y0).abs() > (x1 - x0).abs();
    if steep {
        std::mem::swap(&mut x0, &mut y0);
        std::mem::swap(&mut x1, &mut y1);
    }
    if x0 > x1 {
        std::mem::swap(&mut x0, &mut x1);
        std::mem::swap(&mut y0, &mut y1);
    }

    let dx = x1 - x0;
    let dy = (y1 - y0).abs();
    if dx == 0 {
        let (min_y, max_y) = if y0 <= y1 { (y0, y1) } else { (y1, y0) };
        for y in min_y..=max_y {
            if !check_cell(grid, if steep { GridIndex2::new(y, x0) } else { GridIndex2::new(x0, y) }) {
                return false;
            }
        }
        return true;
    }

    let delta_error = dy as f64 / dx as f64;
    let mut error = 0.0;
    let mut y = y0;
    let y_step = if y0 < y1 { 1 } else { -1 };

    for i in 0..=dx {
        let x = x0 + i;
        let idx = if steep {
            GridIndex2::new(y, x)
        } else {
            GridIndex2::new(x, y)
        };
        if !check_cell(grid, idx) {
            return false;
        }

        error += delta_error;
        if error >= 0.5 {
            y += y_step;
            error -= 1.0;
        }
    }

    true
}

fn check_cell(grid: &OccupancyGrid, idx: GridIndex2) -> bool {
    if idx.x < 0 || idx.y < 0 {
        return false;
    }
    let x = idx.x as usize;
    let y = idx.y as usize;
    if x >= grid.width || y >= grid.height {
        return false;
    }
    !grid.is_occupied(x, y)
}

fn discretize_edges(corners: &[Vec2; 4], step_size: f64) -> Vec<Vec2> {
    let mut points = Vec::new();
    for i in 0..4 {
        let start = corners[i];
        let end = corners[(i + 1) % 4];
        let edge = Vec2::new(end.x - start.x, end.y - start.y);
        let length = edge.norm();
        let steps = if step_size > 0.0 { (length / step_size).ceil() as usize } else { 0 };
        if steps == 0 {
            points.push(start);
            continue;
        }
        for j in 0..=steps {
            let t = j as f64 / steps as f64;
            points.push(Vec2::new(start.x + edge.x * t, start.y + edge.y * t));
        }
    }
    points
}

#[cfg(test)]
mod tests {
    use super::{check_collision, coordinate_to_grid, line_check, VehicleShape};
    use crate::map::OccupancyGrid;
    use crate::math::{GridIndex2, Vec2, Vec3};

    fn empty_grid(width: usize, height: usize) -> OccupancyGrid {
        OccupancyGrid {
            width,
            height,
            resolution: 1.0,
            origin: Vec2::new(0.0, 0.0),
            data: vec![0u8; width * height],
        }
    }

    #[test]
    fn line_check_detects_obstacle() {
        let mut grid = empty_grid(10, 10);
        let idx = grid.index(5, 5);
        grid.data[idx] = 1;
        let ok = line_check(&grid, GridIndex2::new(0, 0), GridIndex2::new(9, 9));
        assert!(!ok);
    }

    #[test]
    fn line_check_clear_path() {
        let grid = empty_grid(10, 10);
        let ok = line_check(&grid, GridIndex2::new(0, 0), GridIndex2::new(9, 9));
        assert!(ok);
    }

    #[test]
    fn coordinate_to_grid_respects_origin() {
        let grid = OccupancyGrid {
            width: 10,
            height: 10,
            resolution: 1.0,
            origin: Vec2::new(2.0, 3.0),
            data: vec![0u8; 100],
        };
        let idx = coordinate_to_grid(&grid, Vec2::new(2.5, 3.5));
        assert_eq!(idx, GridIndex2::new(0, 0));
    }

    #[test]
    fn check_collision_flags_edge_hit() {
        let mut grid = empty_grid(10, 10);
        let shape = VehicleShape::new(2.0, 2.0, 1.0, 0.5);
        let pose = Vec3::new(5.0, 5.0, 0.0);
        let idx = grid.index(5, 6);
        grid.data[idx] = 1;
        assert!(!check_collision(&grid, &shape, pose));
    }

    #[test]
    fn check_collision_clear_on_empty_map() {
        let grid = empty_grid(10, 10);
        let shape = VehicleShape::new(2.0, 2.0, 1.0, 0.5);
        let pose = Vec3::new(5.0, 5.0, 0.0);
        assert!(check_collision(&grid, &shape, pose));
    }
}
