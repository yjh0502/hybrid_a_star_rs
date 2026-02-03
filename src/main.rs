use hybrid_a_star_rs::hybrid_a_star::{HybridAStar, PlannerConfig};
use hybrid_a_star_rs::collision::check_collision;
use hybrid_a_star_rs::drivability::{check_drivability, DrivabilityOptions};
use hybrid_a_star_rs::map::OccupancyGrid;
use hybrid_a_star_rs::math::{Vec2, Vec3};
use hybrid_a_star_rs::svg::{render_svg, SvgOptions};
use std::env;
use std::hash::{Hash, Hasher};
use std::path::PathBuf;
use std::time::Instant;

fn main() {
    let mut map_path: Option<PathBuf> = None;
    let mut start: Option<Vec3> = None;
    let mut goal: Option<Vec3> = None;
    let mut svg_path: PathBuf = PathBuf::from("output.svg");
    let mut state_grid_resolution = 1.0;
    let mut scale = 10.0;
    let mut vehicle_interval = 8usize;
    let mut allow_nondrivable = false;
    let mut auto_mode = false;
    let mut auto_tries = 40usize;
    let mut auto_margin = 3usize;
    let mut auto_clearance = 1usize;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                return;
            }
            "--map" => {
                map_path = args.next().map(PathBuf::from);
            }
            "--start" => {
                let value = args.next().unwrap_or_default();
                start = Some(parse_vec3(&value));
            }
            "--goal" => {
                let value = args.next().unwrap_or_default();
                goal = Some(parse_vec3(&value));
            }
            "--auto" => {
                auto_mode = true;
            }
            "--auto-tries" => {
                let value = args.next().unwrap_or_default();
                auto_tries = parse_usize(&value, "auto-tries");
            }
            "--auto-margin" => {
                let value = args.next().unwrap_or_default();
                auto_margin = parse_usize(&value, "auto-margin");
            }
            "--auto-clearance" => {
                let value = args.next().unwrap_or_default();
                auto_clearance = parse_usize(&value, "auto-clearance");
            }
            "--allow-nondrivable" => {
                allow_nondrivable = true;
            }
            "--svg" => {
                if let Some(value) = args.next() {
                    svg_path = PathBuf::from(value);
                }
            }
            "--state-grid" => {
                let value = args.next().unwrap_or_default();
                state_grid_resolution = parse_f64(&value, "state-grid");
            }
            "--scale" => {
                let value = args.next().unwrap_or_default();
                scale = parse_f64(&value, "scale");
            }
            "--vehicle-interval" => {
                let value = args.next().unwrap_or_default();
                vehicle_interval = parse_usize(&value, "vehicle-interval");
            }
            other => {
                eprintln!("Unknown argument: {other}");
                print_usage();
                std::process::exit(1);
            }
        }
    }

    let map_path = map_path.unwrap_or_else(|| PathBuf::from("../Hybrid_A_Star/maps/map.yaml"));
    let map = match OccupancyGrid::from_yaml(&map_path) {
        Ok(map) => map,
        Err(err) => {
            eprintln!("Failed to load map {}: {err}", map_path.display());
            std::process::exit(1);
        }
    };

    let mut config = PlannerConfig {
        segment_length: 1.0,
        segment_length_discrete_num: 5,
        steering_angle_deg: 20.0,
        steering_angle_discrete_num: 2,
        wheel_base: 1.0,
        ..PlannerConfig::default()
    };
    let map_cells = map.width * map.height;
    let suggested_max = map_cells / 2;
    if suggested_max > config.max_iterations {
        config.max_iterations = suggested_max;
    }

    let mut planner = HybridAStar::new(config, map, state_grid_resolution);
    let (start, goal, planning_ms) = if auto_mode || start.is_none() || goal.is_none() {
        let plan_start = Instant::now();
        match plan_with_auto(
            &mut planner,
            auto_tries,
            auto_margin,
            auto_clearance,
            map_path.to_string_lossy().as_ref(),
        ) {
            Some((start, goal)) => (start, goal, plan_start.elapsed().as_secs_f64() * 1000.0),
            None => {
                eprintln!("Auto planning failed after {auto_tries} attempts.");
                std::process::exit(2);
            }
        }
    } else {
        let start = start.unwrap();
        let goal = goal.unwrap();
        let plan_start = Instant::now();
        if !planner.search(start, goal) {
            eprintln!("No path found for start={:?} goal={:?}", start, goal);
            std::process::exit(2);
        }
        (start, goal, plan_start.elapsed().as_secs_f64() * 1000.0)
    };

    let path = planner.path();
    let tree = planner.searched_tree();
    let drivability = check_drivability(
        &path,
        planner.steering_angle_deg(),
        planner.wheel_base(),
        planner.step_size(),
        planner.map(),
        planner.vehicle_shape(),
        &DrivabilityOptions::default(),
    );
    let mut svg_options = SvgOptions::default();
    svg_options.scale = scale;
    svg_options.vehicle_interval = vehicle_interval;
    svg_options.debug_lines = vec![
        format!(
            "map: {}",
            map_path.file_name().and_then(|v| v.to_str()).unwrap_or("map")
        ),
        format!("start: {:.2}, {:.2}, {:.2}", start.x, start.y, start.z),
        format!("goal: {:.2}, {:.2}, {:.2}", goal.x, goal.y, goal.z),
        format!("path length: {:.2}", planner.path_length()),
        format!("points: {}", path.len()),
        format!("planning time: {:.2} ms", planning_ms),
        format!(
            "drivable: {} (violations: {})",
            if drivability.is_drivable { "yes" } else { "no" },
            drivability.violations.len()
        ),
    ];

    let svg = render_svg(planner.map(), &path, &tree, planner.vehicle_shape(), &svg_options);
    if let Err(err) = std::fs::write(&svg_path, svg) {
        eprintln!("Failed to write SVG {}: {err}", svg_path.display());
        std::process::exit(1);
    }

    println!(
        "Planned {} points (path length {:.2}). SVG saved to {}",
        path.len(),
        planner.path_length(),
        svg_path.display()
    );

    if !drivability.is_drivable {
        eprintln!("Drivability check failed. Violations: {}", drivability.violations.len());
        for violation in drivability.violations.iter().take(5) {
            eprintln!("  segment {}: {:?} (value {:.3})", violation.index, violation.kind, violation.value);
        }
        if !allow_nondrivable {
            std::process::exit(3);
        }
    }
}

fn parse_vec3(value: &str) -> Vec3 {
    let parts: Vec<&str> = value.split(',').map(|s| s.trim()).filter(|s| !s.is_empty()).collect();
    if parts.len() == 2 {
        let x = parse_f64(parts[0], "start/goal x");
        let y = parse_f64(parts[1], "start/goal y");
        return Vec3::new(x, y, 0.0);
    }
    if parts.len() == 3 {
        let x = parse_f64(parts[0], "start/goal x");
        let y = parse_f64(parts[1], "start/goal y");
        let yaw = parse_f64(parts[2], "start/goal yaw");
        return Vec3::new(x, y, yaw);
    }

    eprintln!("Expected start/goal as x,y,yaw (or x,y). Got: {value}");
    std::process::exit(1);
}

fn parse_f64(value: &str, label: &str) -> f64 {
    value.parse::<f64>().unwrap_or_else(|_| {
        eprintln!("Invalid {label} value: {value}");
        std::process::exit(1);
    })
}

fn parse_usize(value: &str, label: &str) -> usize {
    value.parse::<usize>().unwrap_or_else(|_| {
        eprintln!("Invalid {label} value: {value}");
        std::process::exit(1);
    })
}

fn print_usage() {
    println!(
        "Usage: hybrid_a_star_rs [options]\n\n\
Options:\n\
  --map PATH             Path to ROS map YAML (default: ../Hybrid_A_Star/maps/map.yaml)\n\
  --start x,y,yaw         Start pose in map coordinates (default: 7.5,41.5,0)\n\
  --goal x,y,yaw          Goal pose in map coordinates (default: 40.5,7.5,0)\n\
  --auto                  Auto-pick a start/goal pair from free space\n\
  --auto-tries N          Auto-pick attempts (default: 40)\n\
  --auto-margin N         Border margin in cells (default: 3)\n\
  --auto-clearance N      Obstacle clearance in cells (default: 1)\n\
  --allow-nondrivable     Do not exit non-zero on drivability failures\n\
  --svg PATH              Output SVG path (default: output.svg)\n\
  --state-grid VALUE      State grid resolution (default: 1.0)\n\
  --scale VALUE           SVG scale (default: 10.0)\n\
  --vehicle-interval N    Draw vehicle every N points (default: 8)\n\
  -h, --help              Show this help\n"
    );
}

fn plan_with_auto(
    planner: &mut HybridAStar,
    tries: usize,
    margin: usize,
    clearance: usize,
    seed_source: &str,
) -> Option<(Vec3, Vec3)> {
    let (free_mask, width, height, origin, resolution) = {
        let map = planner.map();
        (
            build_free_mask(map, margin, clearance),
            map.width,
            map.height,
            map.origin,
            map.resolution,
        )
    };
    let component = find_largest_component(&free_mask, width, height);
    if component.len() < 2 {
        return None;
    }

    let mut rng = Lcg::new(hash_str(seed_source));
    let mut pairs = Vec::new();
    let start_cell = component[0];
    let far_a = bfs_farthest(start_cell, &free_mask, width, height);
    let far_b = bfs_farthest(far_a, &free_mask, width, height);
    pairs.push((far_a, far_b));

    for _ in 0..tries {
        let a = component[rng.gen_range(component.len())];
        let b = component[rng.gen_range(component.len())];
        if a != b {
            pairs.push((a, b));
        }
    }

    let yaw_candidates = [
        0.0,
        std::f64::consts::FRAC_PI_2,
        -std::f64::consts::FRAC_PI_2,
        std::f64::consts::PI,
    ];

    for (cell_start, cell_goal) in pairs.into_iter().take(tries + 1) {
        for &start_yaw in &yaw_candidates {
            for &goal_yaw in &yaw_candidates {
                let mut start = cell_center(origin, resolution, cell_start);
                let mut goal = cell_center(origin, resolution, cell_goal);
                start.z = start_yaw;
                goal.z = goal_yaw;
                let (start_ok, goal_ok) = {
                    let map_ref = planner.map();
                    let shape_ref = planner.vehicle_shape();
                    (
                        check_collision(map_ref, shape_ref, start),
                        check_collision(map_ref, shape_ref, goal),
                    )
                };
                if !start_ok || !goal_ok {
                    continue;
                }
                if planner.search(start, goal) {
                    return Some((start, goal));
                }
            }
        }
    }

    None
}

fn build_free_mask(map: &OccupancyGrid, margin: usize, clearance: usize) -> Vec<bool> {
    let mut mask = vec![false; map.width * map.height];
    if map.width <= 2 * margin || map.height <= 2 * margin {
        return mask;
    }

    let x_end = map.width - margin;
    let y_end = map.height - margin;
    for y in margin..y_end {
        for x in margin..x_end {
            if is_free_with_clearance(map, x, y, clearance) {
                mask[y * map.width + x] = true;
            }
        }
    }
    mask
}

fn find_largest_component(
    mask: &[bool],
    width: usize,
    height: usize,
) -> Vec<(usize, usize)> {
    use std::collections::VecDeque;

    let mut visited = vec![false; mask.len()];
    let mut best_component = Vec::new();

    for y in 0..height {
        for x in 0..width {
            let idx = y * width + x;
            if !mask[idx] || visited[idx] {
                continue;
            }

            let mut component = Vec::new();
            let mut queue = VecDeque::new();
            visited[idx] = true;
            queue.push_back((x, y));

            while let Some((cx, cy)) = queue.pop_front() {
                component.push((cx, cy));
                for (nx, ny) in neighbors(cx, cy, width, height) {
                    let nidx = ny * width + nx;
                    if mask[nidx] && !visited[nidx] {
                        visited[nidx] = true;
                        queue.push_back((nx, ny));
                    }
                }
            }

            if component.len() > best_component.len() {
                best_component = component;
            }
        }
    }

    best_component
}

fn bfs_farthest(
    start: (usize, usize),
    mask: &[bool],
    width: usize,
    height: usize,
) -> (usize, usize) {
    use std::collections::VecDeque;

    let mut dist = vec![-1i32; mask.len()];
    let mut queue = VecDeque::new();
    let start_idx = start.1 * width + start.0;
    dist[start_idx] = 0;
    queue.push_back(start);
    let mut farthest = start;
    let mut farthest_dist = 0;

    while let Some((cx, cy)) = queue.pop_front() {
        let current_dist = dist[cy * width + cx];
        if current_dist > farthest_dist {
            farthest_dist = current_dist;
            farthest = (cx, cy);
        }
        for (nx, ny) in neighbors(cx, cy, width, height) {
            let nidx = ny * width + nx;
            if !mask[nidx] || dist[nidx] >= 0 {
                continue;
            }
            dist[nidx] = current_dist + 1;
            queue.push_back((nx, ny));
        }
    }

    farthest
}

fn neighbors(x: usize, y: usize, width: usize, height: usize) -> [(usize, usize); 4] {
    let left = if x > 0 { x - 1 } else { x };
    let right = if x + 1 < width { x + 1 } else { x };
    let down = if y > 0 { y - 1 } else { y };
    let up = if y + 1 < height { y + 1 } else { y };
    [(left, y), (right, y), (x, down), (x, up)]
}

fn is_free_with_clearance(map: &OccupancyGrid, x: usize, y: usize, clearance: usize) -> bool {
    let cx = x as isize;
    let cy = y as isize;
    let c = clearance as isize;
    for dy in -c..=c {
        for dx in -c..=c {
            let nx = cx + dx;
            let ny = cy + dy;
            if nx < 0 || ny < 0 {
                return false;
            }
            let nx = nx as usize;
            let ny = ny as usize;
            if nx >= map.width || ny >= map.height {
                return false;
            }
            if map.is_occupied(nx, ny) {
                return false;
            }
        }
    }
    true
}

fn cell_center(origin: Vec2, resolution: f64, cell: (usize, usize)) -> Vec3 {
    let x = origin.x + (cell.0 as f64 + 0.5) * resolution;
    let y = origin.y + (cell.1 as f64 + 0.5) * resolution;
    Vec3::new(x, y, 0.0)
}

fn hash_str(value: &str) -> u64 {
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    value.hash(&mut hasher);
    hasher.finish()
}

#[derive(Debug)]
struct Lcg {
    state: u64,
}

impl Lcg {
    fn new(seed: u64) -> Self {
        let seed = if seed == 0 { 0x1234_5678_9abc_def0 } else { seed };
        Self { state: seed }
    }

    fn next_u32(&mut self) -> u32 {
        self.state = self
            .state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1);
        (self.state >> 32) as u32
    }

    fn gen_range(&mut self, upper: usize) -> usize {
        if upper <= 1 {
            0
        } else {
            (self.next_u32() as usize) % upper
        }
    }
}
