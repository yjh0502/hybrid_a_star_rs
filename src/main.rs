use hybrid_a_star_rs::hybrid_a_star::{HybridAStar, PlannerConfig};
use hybrid_a_star_rs::map::OccupancyGrid;
use hybrid_a_star_rs::math::Vec3;
use hybrid_a_star_rs::svg::{render_svg, SvgOptions};
use std::env;
use std::path::PathBuf;

fn main() {
    let mut map_path: Option<PathBuf> = None;
    let mut start: Option<Vec3> = None;
    let mut goal: Option<Vec3> = None;
    let mut svg_path: PathBuf = PathBuf::from("output.svg");
    let mut state_grid_resolution = 1.0;
    let mut scale = 10.0;
    let mut vehicle_interval = 8usize;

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
    let start = start.unwrap_or_else(|| Vec3::new(7.5, 41.5, 0.0));
    let goal = goal.unwrap_or_else(|| Vec3::new(40.5, 7.5, 0.0));

    let map = match OccupancyGrid::from_yaml(&map_path) {
        Ok(map) => map,
        Err(err) => {
            eprintln!("Failed to load map {}: {err}", map_path.display());
            std::process::exit(1);
        }
    };

    let config = PlannerConfig {
        segment_length: 1.0,
        segment_length_discrete_num: 5,
        steering_angle_deg: 20.0,
        steering_angle_discrete_num: 2,
        wheel_base: 1.0,
        ..PlannerConfig::default()
    };

    let mut planner = HybridAStar::new(config, map, state_grid_resolution);
    if !planner.search(start, goal) {
        eprintln!("No path found for start={:?} goal={:?}", start, goal);
        std::process::exit(2);
    }

    let path = planner.path();
    let tree = planner.searched_tree();
    let mut svg_options = SvgOptions::default();
    svg_options.scale = scale;
    svg_options.vehicle_interval = vehicle_interval;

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
  --svg PATH              Output SVG path (default: output.svg)\n\
  --state-grid VALUE      State grid resolution (default: 1.0)\n\
  --scale VALUE           SVG scale (default: 10.0)\n\
  --vehicle-interval N    Draw vehicle every N points (default: 8)\n\
  -h, --help              Show this help\n"
    );
}
