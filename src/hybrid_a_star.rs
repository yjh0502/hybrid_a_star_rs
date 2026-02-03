use crate::collision::{check_collision, VehicleShape};
use crate::map::OccupancyGrid;
use crate::math::{GridIndex2, GridIndex3, Vec2, Vec3, Vec4};
use crate::rs_path::RSPath;
use crate::utils::mod2pi;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum NodeStatus {
    NotVisited,
    Open,
    Closed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Forward,
    Backward,
    None,
}

#[derive(Clone, Debug)]
struct StateNode {
    node_status: NodeStatus,
    direction: Direction,
    state: Vec3,
    grid_index: GridIndex3,
    g_cost: f64,
    f_cost: f64,
    steering_grade: i32,
    parent: Option<usize>,
    intermediate_states: Vec<Vec3>,
}

#[derive(Clone, Copy, Debug)]
struct OpenEntry {
    f_cost: f64,
    node_index: usize,
}

impl Eq for OpenEntry {}

impl PartialEq for OpenEntry {
    fn eq(&self, other: &Self) -> bool {
        self.f_cost == other.f_cost && self.node_index == other.node_index
    }
}

impl Ord for OpenEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_cost
            .partial_cmp(&self.f_cost)
            .unwrap_or(Ordering::Equal)
            .then_with(|| self.node_index.cmp(&other.node_index))
    }
}

impl PartialOrd for OpenEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[derive(Clone, Debug)]
pub struct PlannerConfig {
    pub steering_angle_deg: f64,
    pub steering_angle_discrete_num: i32,
    pub segment_length: f64,
    pub segment_length_discrete_num: i32,
    pub wheel_base: f64,
    pub steering_penalty: f64,
    pub reversing_penalty: f64,
    pub gear_switch_penalty: f64,
    pub steering_change_penalty: f64,
    pub shot_distance: f64,
    pub grid_size_phi: i32,
    pub vehicle_length: f64,
    pub vehicle_width: f64,
    pub vehicle_rear_axle_dist: f64,
    pub max_iterations: usize,
}

impl Default for PlannerConfig {
    fn default() -> Self {
        Self {
            steering_angle_deg: 10.0,
            steering_angle_discrete_num: 1,
            segment_length: 1.6,
            segment_length_discrete_num: 8,
            wheel_base: 1.0,
            steering_penalty: 1.05,
            reversing_penalty: 2.0,
            gear_switch_penalty: 3.0,
            steering_change_penalty: 1.5,
            shot_distance: 5.0,
            grid_size_phi: 72,
            vehicle_length: 4.7,
            vehicle_width: 2.0,
            vehicle_rear_axle_dist: 1.3,
            max_iterations: 200_000,
        }
    }
}

#[derive(Debug)]
pub struct HybridAStar {
    config: PlannerConfig,
    map: OccupancyGrid,

    state_grid_resolution: f64,
    map_grid_resolution: f64,
    angular_resolution: f64,
    state_grid_size_x: i32,
    state_grid_size_y: i32,
    state_grid_size_phi: i32,

    map_x_lower: f64,
    map_x_upper: f64,
    map_y_lower: f64,
    map_y_upper: f64,

    steering_radian: f64,
    steering_radian_step_size: f64,
    move_step_size: f64,
    tie_breaker: f64,

    rs_path: RSPath,
    vehicle_shape: VehicleShape,

    nodes: Vec<StateNode>,
    state_node_map: Vec<Option<usize>>,
    open_set: BinaryHeap<OpenEntry>,
    terminal_node_index: Option<usize>,
    path_length: f64,
}

impl HybridAStar {
    pub fn new(config: PlannerConfig, map: OccupancyGrid, state_grid_resolution: f64) -> Self {
        let map_grid_resolution = map.resolution;
        let map_x_lower = map.origin.x;
        let map_y_lower = map.origin.y;
        let map_x_upper = map.origin.x + map.width as f64 * map.resolution;
        let map_y_upper = map.origin.y + map.height as f64 * map.resolution;

        let state_grid_size_x = ((map_x_upper - map_x_lower) / state_grid_resolution).floor() as i32;
        let state_grid_size_y = ((map_y_upper - map_y_lower) / state_grid_resolution).floor() as i32;
        let state_grid_size_phi = config.grid_size_phi;
        let angular_resolution = 2.0 * std::f64::consts::PI / state_grid_size_phi as f64;

        let steering_radian = config.steering_angle_deg.to_radians();
        let steering_radian_step_size = steering_radian / config.steering_angle_discrete_num as f64;
        let move_step_size = config.segment_length / config.segment_length_discrete_num as f64;

        let rs_turning_radius = config.wheel_base / steering_radian.tan();
        let rs_path = RSPath::new(rs_turning_radius);
        let vehicle_shape = VehicleShape::new(
            config.vehicle_length,
            config.vehicle_width,
            config.vehicle_rear_axle_dist,
            move_step_size,
        );

        let map_size = (state_grid_size_x * state_grid_size_y * state_grid_size_phi) as usize;

        Self {
            config,
            map,
            state_grid_resolution,
            map_grid_resolution,
            angular_resolution,
            state_grid_size_x,
            state_grid_size_y,
            state_grid_size_phi,
            map_x_lower,
            map_x_upper,
            map_y_lower,
            map_y_upper,
            steering_radian,
            steering_radian_step_size,
            move_step_size,
            tie_breaker: 1.0 + 1e-3,
            rs_path,
            vehicle_shape,
            nodes: Vec::new(),
            state_node_map: vec![None; map_size],
            open_set: BinaryHeap::new(),
            terminal_node_index: None,
            path_length: 0.0,
        }
    }

    pub fn reset(&mut self) {
        self.nodes.clear();
        self.state_node_map.fill(None);
        self.open_set.clear();
        self.terminal_node_index = None;
        self.path_length = 0.0;
    }

    pub fn search(&mut self, start_state: Vec3, goal_state: Vec3) -> bool {
        self.reset();

        let start_grid = self.state_to_index(start_state);
        let goal_grid = self.state_to_index(goal_state);

        let goal_node_index = self.nodes.len();
        self.nodes.push(StateNode {
            node_status: NodeStatus::NotVisited,
            direction: Direction::None,
            state: goal_state,
            grid_index: goal_grid,
            g_cost: 0.0,
            f_cost: 0.0,
            steering_grade: 0,
            parent: None,
            intermediate_states: Vec::new(),
        });

        let start_node_index = self.nodes.len();
        self.nodes.push(StateNode {
            node_status: NodeStatus::Open,
            direction: Direction::None,
            state: start_state,
            grid_index: start_grid,
            g_cost: 0.0,
            f_cost: self.compute_h(start_state, goal_state),
            steering_grade: 0,
            parent: None,
            intermediate_states: vec![start_state],
        });

        let start_map_idx = self.state_map_index(start_grid);
        let goal_map_idx = self.state_map_index(goal_grid);
        self.state_node_map[start_map_idx] = Some(start_node_index);
        self.state_node_map[goal_map_idx] = Some(goal_node_index);

        self.open_set.push(OpenEntry {
            f_cost: self.nodes[start_node_index].f_cost,
            node_index: start_node_index,
        });

        let mut iterations = 0;
        while let Some(entry) = self.open_set.pop() {
            let current_index = entry.node_index;
            if self.nodes[current_index].node_status == NodeStatus::Closed {
                continue;
            }
            self.nodes[current_index].node_status = NodeStatus::Closed;

            let current_state = self.nodes[current_index].state;
            if (current_state.head2() - goal_state.head2()).norm() <= self.config.shot_distance {
                let mut rs_length = 0.0;
                if self.analytic_expansions(current_index, goal_node_index, &mut rs_length) {
                    self.terminal_node_index = Some(goal_node_index);
                    self.path_length = self.reconstruct_path_length(goal_node_index, rs_length);
                    return true;
                }
            }

            let neighbors = self.get_neighbor_candidates(current_index);
            for neighbor in neighbors {
                let neighbor_edge_cost = self.compute_g(current_index, &neighbor);
                let current_h = self.compute_h(current_state, goal_state) * self.tie_breaker;

                let map_idx = self.state_map_index(neighbor.grid_index);
                match self.state_node_map[map_idx] {
                    None => {
                        let new_index = self.nodes.len();
                        self.nodes.push(StateNode {
                            node_status: NodeStatus::Open,
                            direction: neighbor.direction,
                            state: neighbor.state,
                            grid_index: neighbor.grid_index,
                            g_cost: self.nodes[current_index].g_cost + neighbor_edge_cost,
                            f_cost: self.nodes[current_index].g_cost + neighbor_edge_cost + current_h,
                            steering_grade: neighbor.steering_grade,
                            parent: Some(current_index),
                            intermediate_states: neighbor.intermediate_states,
                        });
                        self.state_node_map[map_idx] = Some(new_index);
                        self.open_set.push(OpenEntry {
                            f_cost: self.nodes[new_index].f_cost,
                            node_index: new_index,
                        });
                    }
                    Some(existing_index) => {
                        if self.nodes[existing_index].node_status == NodeStatus::Open {
                            let g_cost_temp = self.nodes[current_index].g_cost + neighbor_edge_cost;
                            if self.nodes[existing_index].g_cost > g_cost_temp {
                                self.nodes[existing_index].g_cost = g_cost_temp;
                                self.nodes[existing_index].f_cost = g_cost_temp + current_h;
                                self.nodes[existing_index].parent = Some(current_index);
                                self.nodes[existing_index].direction = neighbor.direction;
                                self.nodes[existing_index].steering_grade = neighbor.steering_grade;
                                self.nodes[existing_index].state = neighbor.state;
                                self.nodes[existing_index].grid_index = neighbor.grid_index;
                                self.nodes[existing_index].intermediate_states = neighbor.intermediate_states;
                                self.open_set.push(OpenEntry {
                                    f_cost: self.nodes[existing_index].f_cost,
                                    node_index: existing_index,
                                });
                            }
                        }
                    }
                }
            }

            iterations += 1;
            if iterations > self.config.max_iterations {
                return false;
            }
        }

        false
    }

    pub fn path(&self) -> Vec<Vec3> {
        let mut path = Vec::new();
        let Some(mut node_index) = self.terminal_node_index else {
            return path;
        };

        let mut chain = Vec::new();
        while let Some(node) = self.nodes.get(node_index) {
            chain.push(node_index);
            if let Some(parent) = node.parent {
                node_index = parent;
            } else {
                break;
            }
        }

        chain.reverse();
        for idx in chain {
            if let Some(node) = self.nodes.get(idx) {
                path.extend(node.intermediate_states.iter().copied());
            }
        }
        path
    }

    pub fn searched_tree(&self) -> Vec<Vec4> {
        let mut tree = Vec::new();
        for node in &self.nodes {
            if node.parent.is_none() || node.intermediate_states.len() < 2 {
                continue;
            }
            let mut prev = node.intermediate_states[0];
            for pose in node.intermediate_states.iter().skip(1) {
                tree.push(Vec4::new(prev.x, prev.y, pose.x, pose.y));
                prev = *pose;
            }
            if let Some(parent_idx) = node.parent {
                let parent_state = self.nodes[parent_idx].state;
                let first = node.intermediate_states[0];
                tree.push(Vec4::new(first.x, first.y, parent_state.x, parent_state.y));
            }
        }
        tree
    }

    pub fn path_length(&self) -> f64 {
        self.path_length
    }

    pub fn map(&self) -> &OccupancyGrid {
        &self.map
    }

    pub fn vehicle_shape(&self) -> &VehicleShape {
        &self.vehicle_shape
    }

    pub fn steering_angle_deg(&self) -> f64 {
        self.config.steering_angle_deg
    }

    pub fn wheel_base(&self) -> f64 {
        self.config.wheel_base
    }

    pub fn step_size(&self) -> f64 {
        self.move_step_size
    }

    fn reconstruct_path_length(&self, goal_index: usize, rs_length: f64) -> f64 {
        let mut length = 0.0;
        let mut current = self.nodes[goal_index].parent;
        while let Some(idx) = current {
            length += self.config.segment_length;
            current = self.nodes[idx].parent;
        }
        if length >= self.config.segment_length {
            length - self.config.segment_length + rs_length
        } else {
            rs_length
        }
    }

    fn analytic_expansions(
        &mut self,
        current_index: usize,
        goal_index: usize,
        rs_length: &mut f64,
    ) -> bool {
        let current_state = self.nodes[current_index].state;
        let goal_state = self.nodes[goal_index].state;
        let rs_path = self
            .rs_path
            .get_rs_path(current_state, goal_state, self.move_step_size, rs_length);
        for pose in &rs_path {
            if self.beyond_boundary(pose.head2()) || !check_collision(&self.map, &self.vehicle_shape, *pose) {
                return false;
            }
        }

        let mut trimmed_path = rs_path;
        if !trimmed_path.is_empty() {
            trimmed_path.remove(0);
        }
        self.nodes[goal_index].intermediate_states = trimmed_path;
        self.nodes[goal_index].parent = Some(current_index);
        true
    }

    fn get_neighbor_candidates(&self, current_index: usize) -> Vec<NeighborCandidate> {
        let mut neighbors = Vec::new();
        let current_state = self.nodes[current_index].state;

        for steering in -self.config.steering_angle_discrete_num..=self.config.steering_angle_discrete_num {
            let phi = steering as f64 * self.steering_radian_step_size;
            for (direction, step_sign) in &[(Direction::Forward, 1.0), (Direction::Backward, -1.0)] {
                let mut intermediate_states = Vec::with_capacity(self.config.segment_length_discrete_num as usize);
                let mut x = current_state.x;
                let mut y = current_state.y;
                let mut theta = current_state.z;
                let mut has_obstacle = false;

                for _ in 0..self.config.segment_length_discrete_num {
                    self.dynamic_model(self.move_step_size * step_sign, phi, &mut x, &mut y, &mut theta);
                    let pose = Vec3::new(x, y, theta);
                    intermediate_states.push(pose);
                    if !check_collision(&self.map, &self.vehicle_shape, pose) {
                        has_obstacle = true;
                        break;
                    }
                }

                if has_obstacle {
                    continue;
                }

                if let Some(last) = intermediate_states.last() {
                    if self.beyond_boundary(last.head2()) {
                        continue;
                    }
                    let grid_index = self.state_to_index(*last);
                    neighbors.push(NeighborCandidate {
                        state: *last,
                        grid_index,
                        steering_grade: steering,
                        direction: *direction,
                        intermediate_states,
                    });
                }
            }
        }

        neighbors
    }

    fn dynamic_model(&self, step_size: f64, phi: f64, x: &mut f64, y: &mut f64, theta: &mut f64) {
        *x += step_size * theta.cos();
        *y += step_size * theta.sin();
        *theta = mod2pi(*theta + step_size / self.config.wheel_base * phi.tan());
    }

    fn compute_h(&self, current_state: Vec3, goal_state: Vec3) -> f64 {
        let mut h = (current_state.head2() - goal_state.head2()).norm_l1();
        if h < 3.0 * self.config.shot_distance {
            h = self.rs_path.distance(
                current_state.x,
                current_state.y,
                current_state.z,
                goal_state.x,
                goal_state.y,
                goal_state.z,
            );
        }
        h
    }

    fn compute_g(&self, current_index: usize, neighbor: &NeighborCandidate) -> f64 {
        let current = &self.nodes[current_index];
        let steering_changed = neighbor.steering_grade != current.steering_grade;
        let mut g = match neighbor.direction {
            Direction::Forward => {
                if steering_changed {
                    if neighbor.steering_grade == 0 {
                        self.config.segment_length * self.config.steering_change_penalty
                    } else {
                        self.config.segment_length
                            * self.config.steering_change_penalty
                            * self.config.steering_penalty
                    }
                } else if neighbor.steering_grade == 0 {
                    self.config.segment_length
                } else {
                    self.config.segment_length * self.config.steering_penalty
                }
            }
            Direction::Backward => {
                if steering_changed {
                    if neighbor.steering_grade == 0 {
                        self.config.segment_length
                            * self.config.steering_change_penalty
                            * self.config.reversing_penalty
                    } else {
                        self.config.segment_length
                            * self.config.steering_change_penalty
                            * self.config.steering_penalty
                            * self.config.reversing_penalty
                    }
                } else if neighbor.steering_grade == 0 {
                    self.config.segment_length * self.config.reversing_penalty
                } else {
                    self.config.segment_length * self.config.steering_penalty * self.config.reversing_penalty
                }
            }
            Direction::None => self.config.segment_length,
        };

        if current.direction != Direction::None && neighbor.direction != current.direction {
            g *= self.config.gear_switch_penalty;
        }

        g
    }

    fn state_to_index(&self, state: Vec3) -> GridIndex3 {
        let ix = ((state.x - self.map_x_lower) / self.state_grid_resolution).floor() as i32;
        let iy = ((state.y - self.map_y_lower) / self.state_grid_resolution).floor() as i32;
        let iz = ((state.z - (-std::f64::consts::PI)) / self.angular_resolution).floor() as i32;

        GridIndex3::new(
            ix.clamp(0, self.state_grid_size_x - 1),
            iy.clamp(0, self.state_grid_size_y - 1),
            iz.clamp(0, self.state_grid_size_phi - 1),
        )
    }

    fn state_map_index(&self, index: GridIndex3) -> usize {
        (index.z as usize)
            + self.state_grid_size_phi as usize
                * (index.y as usize + self.state_grid_size_y as usize * index.x as usize)
    }

    fn beyond_boundary(&self, pt: Vec2) -> bool {
        pt.x < self.map_x_lower
            || pt.x > self.map_x_upper
            || pt.y < self.map_y_lower
            || pt.y > self.map_y_upper
    }

    #[allow(dead_code)]
    fn coordinate_to_map_grid_index(&self, pt: Vec2) -> GridIndex2 {
        GridIndex2::new(
            ((pt.x - self.map_x_lower) / self.map_grid_resolution).floor() as i32,
            ((pt.y - self.map_y_lower) / self.map_grid_resolution).floor() as i32,
        )
    }
}

#[derive(Clone, Debug)]
struct NeighborCandidate {
    state: Vec3,
    grid_index: GridIndex3,
    steering_grade: i32,
    direction: Direction,
    intermediate_states: Vec<Vec3>,
}

#[cfg(test)]
mod tests {
    use super::{HybridAStar, PlannerConfig};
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
    fn search_finds_path_on_empty_grid() {
        let grid = empty_grid(30, 30);
        let config = PlannerConfig {
            segment_length: 1.0,
            segment_length_discrete_num: 5,
            steering_angle_deg: 20.0,
            steering_angle_discrete_num: 2,
            wheel_base: 1.0,
            ..PlannerConfig::default()
        };
        let mut planner = HybridAStar::new(config, grid, 1.0);
        let start = Vec3::new(5.0, 5.0, 0.0);
        let goal = Vec3::new(20.0, 20.0, 0.0);
        assert!(planner.search(start, goal));
        let path = planner.path();
        assert!(!path.is_empty());
        let first = path.first().copied().unwrap();
        let last = path.last().copied().unwrap();
        assert!((first.x - start.x).abs() < 1e-6);
        assert!((first.y - start.y).abs() < 1e-6);
        assert!((last.x - goal.x).abs() < 1.0);
        assert!((last.y - goal.y).abs() < 1.0);
    }
}
