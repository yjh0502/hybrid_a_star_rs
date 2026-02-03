use crate::collision::check_collision;
use crate::collision::VehicleShape;
use crate::map::OccupancyGrid;
use crate::math::Vec3;
use crate::utils::mod2pi;

#[derive(Debug, Clone)]
pub struct DrivabilityReport {
    pub is_drivable: bool,
    pub total_segments: usize,
    pub violations: Vec<Violation>,
    pub max_curvature: f64,
    pub max_lateral_error: f64,
    pub max_step: f64,
}

#[derive(Debug, Clone)]
pub struct Violation {
    pub index: usize,
    pub kind: ViolationKind,
    pub value: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViolationKind {
    ExcessiveCurvature,
    ExcessiveLateralError,
    ExcessiveStep,
    Collision,
}

#[derive(Debug, Clone)]
pub struct DrivabilityOptions {
    pub max_step_factor: f64,
    pub curvature_tolerance: f64,
    pub lateral_tolerance_base: f64,
    pub lateral_tolerance_factor: f64,
    pub check_collision: bool,
}

impl Default for DrivabilityOptions {
    fn default() -> Self {
        Self {
            max_step_factor: 2.5,
            curvature_tolerance: 0.05,
            lateral_tolerance_base: 0.05,
            lateral_tolerance_factor: 0.1,
            check_collision: true,
        }
    }
}

pub fn check_drivability(
    path: &[Vec3],
    steering_angle_deg: f64,
    wheel_base: f64,
    step_size: f64,
    map: &OccupancyGrid,
    shape: &VehicleShape,
    options: &DrivabilityOptions,
) -> DrivabilityReport {
    let mut violations = Vec::new();
    if path.len() < 2 {
        return DrivabilityReport {
            is_drivable: false,
            total_segments: 0,
            violations: vec![Violation {
                index: 0,
                kind: ViolationKind::ExcessiveStep,
                value: 0.0,
            }],
            max_curvature: 0.0,
            max_lateral_error: 0.0,
            max_step: 0.0,
        };
    }

    let max_curvature = (steering_angle_deg.to_radians().tan()) / wheel_base;
    let max_step = step_size * options.max_step_factor;
    let mut max_curvature_seen = 0.0;
    let mut max_lateral_seen = 0.0;
    let mut max_step_seen = 0.0;

    for i in 0..path.len() - 1 {
        let p0 = path[i];
        let p1 = path[i + 1];
        let dx = p1.x - p0.x;
        let dy = p1.y - p0.y;
        let ds = (dx * dx + dy * dy).sqrt();
        if ds < 1e-6 {
            continue;
        }

        if ds > max_step {
            violations.push(Violation {
                index: i,
                kind: ViolationKind::ExcessiveStep,
                value: ds,
            });
        }
        if ds > max_step_seen {
            max_step_seen = ds;
        }

        let heading_x = p0.z.cos();
        let heading_y = p0.z.sin();
        let lateral = -heading_y * dx + heading_x * dy;
        let lateral_tol = options.lateral_tolerance_base + options.lateral_tolerance_factor * ds;
        if lateral.abs() > lateral_tol {
            violations.push(Violation {
                index: i,
                kind: ViolationKind::ExcessiveLateralError,
                value: lateral.abs(),
            });
        }
        if lateral.abs() > max_lateral_seen {
            max_lateral_seen = lateral.abs();
        }

        let dtheta = mod2pi(p1.z - p0.z);
        let curvature = dtheta / ds;
        if curvature.abs() > max_curvature * (1.0 + options.curvature_tolerance) {
            violations.push(Violation {
                index: i,
                kind: ViolationKind::ExcessiveCurvature,
                value: curvature.abs(),
            });
        }
        if curvature.abs() > max_curvature_seen {
            max_curvature_seen = curvature.abs();
        }
    }

    if options.check_collision {
        for (idx, pose) in path.iter().enumerate() {
            if !check_collision(map, shape, *pose) {
                violations.push(Violation {
                    index: idx,
                    kind: ViolationKind::Collision,
                    value: 1.0,
                });
                break;
            }
        }
    }

    DrivabilityReport {
        is_drivable: violations.is_empty(),
        total_segments: path.len() - 1,
        violations,
        max_curvature: max_curvature_seen,
        max_lateral_error: max_lateral_seen,
        max_step: max_step_seen,
    }
}

#[cfg(test)]
mod tests {
    use super::{check_drivability, DrivabilityOptions, ViolationKind};
    use crate::collision::VehicleShape;
    use crate::map::OccupancyGrid;
    use crate::math::{Vec2, Vec3};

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
    fn drivability_accepts_straight_path() {
        let grid = empty_grid(10, 10);
        let shape = VehicleShape::new(2.0, 1.0, 1.0, 0.2);
        let path = vec![Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.2, 1.0, 0.0)];
        let report = check_drivability(
            &path,
            20.0,
            1.0,
            0.2,
            &grid,
            &shape,
            &DrivabilityOptions::default(),
        );
        assert!(report.is_drivable);
    }

    #[test]
    fn drivability_flags_lateral_jump() {
        let grid = empty_grid(10, 10);
        let shape = VehicleShape::new(2.0, 1.0, 1.0, 0.2);
        let path = vec![Vec3::new(1.0, 1.0, 0.0), Vec3::new(1.0, 2.0, 0.0)];
        let report = check_drivability(
            &path,
            20.0,
            1.0,
            0.2,
            &grid,
            &shape,
            &DrivabilityOptions::default(),
        );
        assert!(!report.is_drivable);
        assert!(report
            .violations
            .iter()
            .any(|v| v.kind == ViolationKind::ExcessiveLateralError));
    }
}
