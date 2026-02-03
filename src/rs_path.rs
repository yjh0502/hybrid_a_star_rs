use crate::math::Vec3;
use crate::utils::mod2pi;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SegmentType {
    N,
    L,
    S,
    R,
}

pub const RS_PATH_SEGMENT_TYPE: [[SegmentType; 5]; 18] = [
    [SegmentType::L, SegmentType::R, SegmentType::L, SegmentType::N, SegmentType::N],
    [SegmentType::R, SegmentType::L, SegmentType::R, SegmentType::N, SegmentType::N],
    [SegmentType::L, SegmentType::R, SegmentType::L, SegmentType::R, SegmentType::N],
    [SegmentType::R, SegmentType::L, SegmentType::R, SegmentType::L, SegmentType::N],
    [SegmentType::L, SegmentType::R, SegmentType::S, SegmentType::L, SegmentType::N],
    [SegmentType::R, SegmentType::L, SegmentType::S, SegmentType::R, SegmentType::N],
    [SegmentType::L, SegmentType::S, SegmentType::R, SegmentType::L, SegmentType::N],
    [SegmentType::R, SegmentType::S, SegmentType::L, SegmentType::R, SegmentType::N],
    [SegmentType::L, SegmentType::R, SegmentType::S, SegmentType::R, SegmentType::N],
    [SegmentType::R, SegmentType::L, SegmentType::S, SegmentType::L, SegmentType::N],
    [SegmentType::R, SegmentType::S, SegmentType::R, SegmentType::L, SegmentType::N],
    [SegmentType::L, SegmentType::S, SegmentType::L, SegmentType::R, SegmentType::N],
    [SegmentType::L, SegmentType::S, SegmentType::R, SegmentType::N, SegmentType::N],
    [SegmentType::R, SegmentType::S, SegmentType::L, SegmentType::N, SegmentType::N],
    [SegmentType::L, SegmentType::S, SegmentType::L, SegmentType::N, SegmentType::N],
    [SegmentType::R, SegmentType::S, SegmentType::R, SegmentType::N, SegmentType::N],
    [SegmentType::L, SegmentType::R, SegmentType::S, SegmentType::L, SegmentType::R],
    [SegmentType::R, SegmentType::L, SegmentType::S, SegmentType::R, SegmentType::L],
];

#[derive(Clone, Debug)]
pub struct RSPathData {
    pub lengths: [f64; 5],
    pub types: [SegmentType; 5],
    total_length: f64,
}

impl RSPathData {
    pub fn new(types: [SegmentType; 5], t: f64, u: f64, v: f64, w: f64, x: f64) -> Self {
        let lengths = [t, u, v, w, x];
        let total_length = lengths.iter().map(|value| value.abs()).sum();
        Self {
            lengths,
            types,
            total_length,
        }
    }

    pub fn infinite() -> Self {
        Self::new([SegmentType::N; 5], f64::INFINITY, 0.0, 0.0, 0.0, 0.0)
    }

    pub fn length(&self) -> f64 {
        self.total_length
    }
}

#[derive(Clone, Debug)]
pub struct RSPath {
    turning_radius: f64,
}

impl RSPath {
    pub fn new(turning_radius: f64) -> Self {
        Self { turning_radius }
    }

    pub fn distance(
        &self,
        x0: f64,
        y0: f64,
        yaw0: f64,
        x1: f64,
        y1: f64,
        yaw1: f64,
    ) -> f64 {
        self.turning_radius * self.get_rs_path_data(x0, y0, yaw0, x1, y1, yaw1).length()
    }

    pub fn get_rs_path(
        &self,
        start_state: Vec3,
        goal_state: Vec3,
        step_size: f64,
        length: &mut f64,
    ) -> Vec<Vec3> {
        let rs_path = self.get_rs_path_data(
            start_state.x,
            start_state.y,
            start_state.z,
            goal_state.x,
            goal_state.y,
            goal_state.z,
        );

        let path_length = rs_path.length() * self.turning_radius;
        *length = path_length;

        if path_length.abs() < 1e-9 {
            return vec![start_state];
        }

        let interpolation_number = (path_length / step_size).floor() as usize;
        let steps = if interpolation_number == 0 { 1 } else { interpolation_number };

        let mut path_poses = Vec::with_capacity(steps + 1);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            let mut seg = t * rs_path.length();

            let mut temp_pose = Vec3::new(0.0, 0.0, start_state.z);
            for j in 0..5 {
                if seg <= 0.0 {
                    break;
                }

                let v = if rs_path.lengths[j] < 0.0 {
                    let v = (-seg).max(rs_path.lengths[j]);
                    seg += v;
                    v
                } else {
                    let v = seg.min(rs_path.lengths[j]);
                    seg -= v;
                    v
                };

                let phi = temp_pose.z;
                match rs_path.types[j] {
                    SegmentType::L => {
                        temp_pose.x = (phi + v).sin() - phi.sin() + temp_pose.x;
                        temp_pose.y = -(phi + v).cos() + phi.cos() + temp_pose.y;
                        temp_pose.z = phi + v;
                    }
                    SegmentType::R => {
                        temp_pose.x = -((phi - v).sin()) + phi.sin() + temp_pose.x;
                        temp_pose.y = (phi - v).cos() - phi.cos() + temp_pose.y;
                        temp_pose.z = phi - v;
                    }
                    SegmentType::S => {
                        temp_pose.x = v * phi.cos() + temp_pose.x;
                        temp_pose.y = v * phi.sin() + temp_pose.y;
                        temp_pose.z = phi;
                    }
                    SegmentType::N => {}
                }
            }

            let pose = Vec3::new(
                temp_pose.x * self.turning_radius + start_state.x,
                temp_pose.y * self.turning_radius + start_state.y,
                temp_pose.z,
            );
            path_poses.push(pose);
        }

        path_poses
    }

    pub fn get_rs_path_data(
        &self,
        x0: f64,
        y0: f64,
        yaw0: f64,
        x1: f64,
        y1: f64,
        yaw1: f64,
    ) -> RSPathData {
        let dx = x1 - x0;
        let dy = y1 - y0;

        let c = yaw0.cos();
        let s = yaw0.sin();
        let x = c * dx + s * dy;
        let y = -s * dx + c * dy;
        let phi = yaw1 - yaw0;

        self.get_rs_path_data_xyphi(x / self.turning_radius, y / self.turning_radius, phi)
    }

    pub fn get_rs_path_data_xyphi(&self, x: f64, y: f64, phi: f64) -> RSPathData {
        let mut path = RSPathData::infinite();
        Self::csc(x, y, phi, &mut path);
        self.ccc(x, y, phi, &mut path);
        Self::cccc(x, y, phi, &mut path);
        Self::ccsc(x, y, phi, &mut path);
        Self::ccscc(x, y, phi, &mut path);
        path
    }

    fn polar(x: f64, y: f64) -> (f64, f64) {
        (x.hypot(y), y.atan2(x))
    }

    fn tau_omega(u: f64, v: f64, xi: f64, eta: f64, phi: f64) -> (f64, f64) {
        let delta = mod2pi(u - v);
        let a = u.sin() - delta.sin();
        let b = u.cos() - delta.cos() - 1.0;
        let t1 = (eta * a - xi * b).atan2(xi * a + eta * b);
        let t2 = 2.0 * (delta.cos() - v.cos() - u.cos()) + 3.0;
        let tau = if t2 < 0.0 { mod2pi(t1 + std::f64::consts::PI) } else { mod2pi(t1) };
        let omega = mod2pi(tau - u + v - phi);
        (tau, omega)
    }

    fn lp_sp_lp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let (u, t) = Self::polar(x - phi.sin(), y - 1.0 + phi.cos());
        if t >= 0.0 {
            let v = mod2pi(phi - t);
            if v >= 0.0 {
                return Some((t, u, v));
            }
        }
        None
    }

    fn lp_sp_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let (mut u, t) = Self::polar(x + phi.sin(), y - 1.0 - phi.cos());
        let u2 = u * u;
        if u2 < 4.0 {
            return None;
        }
        u = (u2 - 4.0).sqrt();
        let theta = (2.0_f64).atan2(u);
        let t = mod2pi(t + theta);
        let v = mod2pi(t - phi);
        Some((t, u, v))
    }

    fn lp_rm_l(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x - phi.sin();
        let eta = y - 1.0 + phi.cos();
        let (u1, theta) = Self::polar(xi, eta);
        if u1 > 4.0 {
            return None;
        }
        let u = -2.0 * (0.25 * u1).asin();
        let t = mod2pi(theta + 0.5 * u + std::f64::consts::PI);
        let v = mod2pi(phi - t + u);
        Some((t, u, v))
    }

    fn lp_rup_lum_rm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x + phi.sin();
        let eta = y - 1.0 - phi.cos();
        let rho = 0.25 * (2.0 + (xi * xi + eta * eta).sqrt());
        if rho > 1.0 {
            return None;
        }
        let u = rho.acos();
        let (t, v) = Self::tau_omega(u, -u, xi, eta, phi);
        Some((t, u, v))
    }

    fn lp_rum_lum_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x + phi.sin();
        let eta = y - 1.0 - phi.cos();
        let rho = (20.0 - xi * xi - eta * eta) / 16.0;
        if rho >= 0.0 && rho <= 1.0 {
            let u = -rho.acos();
            if u >= -std::f64::consts::FRAC_PI_2 {
                let (t, v) = Self::tau_omega(u, u, xi, eta, phi);
                return Some((t, u, v));
            }
        }
        None
    }

    fn lp_rm_sm_lm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x - phi.sin();
        let eta = y - 1.0 + phi.cos();
        let (rho, theta) = Self::polar(xi, eta);
        if rho < 2.0 {
            return None;
        }
        let r = (rho * rho - 4.0).sqrt();
        let u = 2.0 - r;
        let t = mod2pi(theta + (r).atan2(-2.0));
        let v = mod2pi(phi - std::f64::consts::FRAC_PI_2 - t);
        Some((t, u, v))
    }

    fn lp_rm_sm_rm(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x + phi.sin();
        let eta = y - 1.0 - phi.cos();
        let (rho, theta) = Self::polar(-eta, xi);
        if rho < 2.0 {
            return None;
        }
        let t = theta;
        let u = 2.0 - rho;
        let v = mod2pi(t + std::f64::consts::FRAC_PI_2 - phi);
        Some((t, u, v))
    }

    fn lp_rm_s_lm_rp(x: f64, y: f64, phi: f64) -> Option<(f64, f64, f64)> {
        let xi = x + phi.sin();
        let eta = y - 1.0 - phi.cos();
        let (rho, _theta) = Self::polar(xi, eta);
        if rho >= 2.0 {
            let u = 4.0 - (rho * rho - 4.0).sqrt();
            if u <= 0.0 {
                let t = ((4.0 - u) * xi - 2.0 * eta).atan2(-2.0 * xi + (u - 4.0) * eta);
                let t = mod2pi(t);
                let v = mod2pi(t - phi);
                return Some((t, u, v));
            }
        }
        None
    }

    fn csc(x: f64, y: f64, phi: f64, path: &mut RSPathData) {
        let mut length_min = path.length();
        if let Some((t, u, v)) = Self::lp_sp_lp(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[14], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_lp(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[14], -t, -u, -v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_lp(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[15], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_lp(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[15], -t, -u, -v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_rp(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[12], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_rp(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[12], -t, -u, -v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_rp(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[13], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_sp_rp(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[13], -t, -u, -v, 0.0, 0.0);
            }
        }
    }

    fn ccc(&self, x: f64, y: f64, phi: f64, path: &mut RSPathData) {
        let mut length_min = path.length();
        if let Some((t, u, v)) = Self::lp_rm_l(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[0], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[0], -t, -u, -v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[1], t, u, v, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[1], -t, -u, -v, 0.0, 0.0);
                length_min = l;
            }
        }

        let xb = x * phi.cos() + y * phi.sin();
        let yb = x * phi.sin() - y * phi.cos();
        if let Some((t, u, v)) = Self::lp_rm_l(xb, yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[0], v, u, t, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(-xb, yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[0], -v, -u, -t, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(xb, -yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[1], v, u, t, 0.0, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_l(-xb, -yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[1], -v, -u, -t, 0.0, 0.0);
            }
        }
    }

    fn cccc(x: f64, y: f64, phi: f64, path: &mut RSPathData) {
        let mut length_min = path.length();
        if let Some((t, u, v)) = Self::lp_rup_lum_rm(x, y, phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[2], t, u, -u, v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rup_lum_rm(-x, y, -phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[2], -t, -u, u, -v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rup_lum_rm(x, -y, -phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[3], t, u, -u, v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rup_lum_rm(-x, -y, phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[3], -t, -u, u, -v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rum_lum_rp(x, y, phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[2], t, u, u, v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rum_lum_rp(-x, y, -phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[2], -t, -u, -u, -v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rum_lum_rp(x, -y, -phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[3], t, u, u, v, 0.0);
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rum_lum_rp(-x, -y, phi) {
            let l = t.abs() + 2.0 * u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(RS_PATH_SEGMENT_TYPE[3], -t, -u, -u, -v, 0.0);
            }
        }
    }

    fn ccsc(x: f64, y: f64, phi: f64, path: &mut RSPathData) {
        let mut length_min = path.length() - std::f64::consts::FRAC_PI_2;
        if let Some((t, u, v)) = Self::lp_rm_sm_lm(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[4],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[4],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    -v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[5],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[5],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    -v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[8],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[8],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    -v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[9],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    v,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[9],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    -v,
                    0.0,
                );
                length_min = l;
            }
        }

        let xb = x * phi.cos() + y * phi.sin();
        let yb = x * phi.sin() - y * phi.cos();
        if let Some((t, u, v)) = Self::lp_rm_sm_lm(xb, yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[6],
                    v,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(-xb, yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[6],
                    -v,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(xb, -yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[7],
                    v,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_lm(-xb, -yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[7],
                    -v,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(xb, yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[10],
                    v,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(-xb, yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[10],
                    -v,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(xb, -yb, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[11],
                    v,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    t,
                    0.0,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_sm_rm(-xb, -yb, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[11],
                    -v,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -t,
                    0.0,
                );
            }
        }
    }

    fn ccscc(x: f64, y: f64, phi: f64, path: &mut RSPathData) {
        let mut length_min = path.length() - std::f64::consts::PI;
        if let Some((t, u, v)) = Self::lp_rm_s_lm_rp(x, y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[16],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    v,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_s_lm_rp(-x, y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[16],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -v,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_s_lm_rp(x, -y, -phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[17],
                    t,
                    -std::f64::consts::FRAC_PI_2,
                    u,
                    -std::f64::consts::FRAC_PI_2,
                    v,
                );
                length_min = l;
            }
        }

        if let Some((t, u, v)) = Self::lp_rm_s_lm_rp(-x, -y, phi) {
            let l = t.abs() + u.abs() + v.abs();
            if length_min > l {
                *path = RSPathData::new(
                    RS_PATH_SEGMENT_TYPE[17],
                    -t,
                    std::f64::consts::FRAC_PI_2,
                    -u,
                    std::f64::consts::FRAC_PI_2,
                    -v,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::RSPath;
    use crate::math::Vec3;

    #[test]
    fn distance_zero_for_same_pose() {
        let rs = RSPath::new(1.0);
        let d = rs.distance(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assert!(d.abs() < 1e-9);
    }

    #[test]
    fn distance_straight_line() {
        let rs = RSPath::new(1.0);
        let d = rs.distance(0.0, 0.0, 0.0, 4.0, 0.0, 0.0);
        assert!((d - 4.0).abs() < 1e-6);
    }

    #[test]
    fn distance_symmetric() {
        let rs = RSPath::new(2.0);
        let a = (1.0, 2.0, 0.3);
        let b = (-2.0, 1.5, -0.7);
        let d1 = rs.distance(a.0, a.1, a.2, b.0, b.1, b.2);
        let d2 = rs.distance(b.0, b.1, b.2, a.0, a.1, a.2);
        assert!((d1 - d2).abs() < 1e-6);
    }

    #[test]
    fn sampled_path_hits_goal() {
        let rs = RSPath::new(1.0);
        let start = Vec3::new(1.0, 2.0, 0.3);
        let goal = Vec3::new(4.0, -1.0, -0.5);
        let mut length = 0.0;
        let path = rs.get_rs_path(start, goal, 0.5, &mut length);
        let last = path.last().copied().expect("path should not be empty");
        assert!((last.x - goal.x).abs() < 1e-3);
        assert!((last.y - goal.y).abs() < 1e-3);
        assert!((last.z - goal.z).abs() < 1e-2);
        assert!(length > 0.0);
    }
}
