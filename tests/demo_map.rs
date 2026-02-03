use hybrid_a_star_rs::hybrid_a_star::{HybridAStar, PlannerConfig};
use hybrid_a_star_rs::map::OccupancyGrid;
use hybrid_a_star_rs::math::Vec3;
use std::path::Path;

#[test]
fn demo_map_search_finds_path() {
    let map_path = Path::new("../Hybrid_A_Star/maps/map.yaml");
    let map = OccupancyGrid::from_yaml(map_path).expect("load map");
    let config = PlannerConfig {
        segment_length: 1.0,
        segment_length_discrete_num: 5,
        steering_angle_deg: 20.0,
        steering_angle_discrete_num: 2,
        wheel_base: 1.0,
        ..PlannerConfig::default()
    };
    let mut planner = HybridAStar::new(config, map, 1.0);
    let start = Vec3::new(7.5, 41.5, 0.0);
    let goal = Vec3::new(40.5, 7.5, 0.0);
    assert!(planner.search(start, goal));
}
