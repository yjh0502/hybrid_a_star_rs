use crate::collision::VehicleShape;
use crate::map::OccupancyGrid;
use crate::math::{Vec3, Vec4};

#[derive(Clone, Debug)]
pub struct SvgOptions {
    pub scale: f64,
    pub obstacle_color: String,
    pub background_color: String,
    pub path_color: String,
    pub tree_color: String,
    pub vehicle_color: String,
    pub vehicle_interval: usize,
    pub tree_stroke_width: f64,
    pub path_stroke_width: f64,
}

impl Default for SvgOptions {
    fn default() -> Self {
        Self {
            scale: 10.0,
            obstacle_color: "#1b1b1b".to_string(),
            background_color: "#f5f2ea".to_string(),
            path_color: "#d1495b".to_string(),
            tree_color: "#6b7c93".to_string(),
            vehicle_color: "#00798c".to_string(),
            vehicle_interval: 8,
            tree_stroke_width: 0.05,
            path_stroke_width: 0.2,
        }
    }
}

pub fn render_svg(
    grid: &OccupancyGrid,
    path: &[Vec3],
    tree: &[Vec4],
    vehicle_shape: &VehicleShape,
    options: &SvgOptions,
) -> String {
    let map_width = grid.width as f64 * grid.resolution;
    let map_height = grid.height as f64 * grid.resolution;
    let width_px = map_width * options.scale;
    let height_px = map_height * options.scale;

    let mut svg = String::new();
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{}\" height=\"{}\" viewBox=\"0 0 {} {}\">\n",
        fmt_f(width_px),
        fmt_f(height_px),
        fmt_f(map_width),
        fmt_f(map_height)
    ));
    svg.push_str(&format!(
        "  <rect width=\"100%\" height=\"100%\" fill=\"{}\"/>\n",
        options.background_color
    ));
    svg.push_str(&format!(
        "  <g transform=\"translate(0,{}) scale(1,-1)\">\n",
        fmt_f(map_height)
    ));

    svg.push_str(&format!(
        "    <g id=\"obstacles\" fill=\"{}\">\n",
        options.obstacle_color
    ));
    for y in 0..grid.height {
        for x in 0..grid.width {
            if grid.is_occupied(x, y) {
                let wx = grid.origin.x + x as f64 * grid.resolution;
                let wy = grid.origin.y + y as f64 * grid.resolution;
                svg.push_str(&format!(
                    "      <rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\"/>\n",
                    fmt_f(wx),
                    fmt_f(wy),
                    fmt_f(grid.resolution),
                    fmt_f(grid.resolution)
                ));
            }
        }
    }
    svg.push_str("    </g>\n");

    if !tree.is_empty() {
        svg.push_str(&format!(
            "    <g id=\"search-tree\" stroke=\"{}\" stroke-width=\"{}\" fill=\"none\" opacity=\"0.6\">\n",
            options.tree_color,
            fmt_f(options.tree_stroke_width)
        ));
        for seg in tree {
            svg.push_str(&format!(
                "      <line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\"/>\n",
                fmt_f(seg.x),
                fmt_f(seg.y),
                fmt_f(seg.z),
                fmt_f(seg.w)
            ));
        }
        svg.push_str("    </g>\n");
    }

    if !path.is_empty() {
        let mut points = String::new();
        for pose in path {
            points.push_str(&format!("{},{} ", fmt_f(pose.x), fmt_f(pose.y)));
        }
        svg.push_str(&format!(
            "    <polyline points=\"{}\" stroke=\"{}\" stroke-width=\"{}\" fill=\"none\"/>\n",
            points.trim_end(),
            options.path_color,
            fmt_f(options.path_stroke_width)
        ));

        let start = path.first().unwrap();
        let goal = path.last().unwrap();
        svg.push_str(&format!(
            "    <circle cx=\"{}\" cy=\"{}\" r=\"0.4\" fill=\"#2e8b57\"/>\n",
            fmt_f(start.x),
            fmt_f(start.y)
        ));
        svg.push_str(&format!(
            "    <circle cx=\"{}\" cy=\"{}\" r=\"0.4\" fill=\"#ff9900\"/>\n",
            fmt_f(goal.x),
            fmt_f(goal.y)
        ));
    }

    if !path.is_empty() && options.vehicle_interval > 0 {
        svg.push_str(&format!(
            "    <g id=\"vehicles\" stroke=\"{}\" stroke-width=\"0.05\" fill=\"none\" opacity=\"0.8\">\n",
            options.vehicle_color
        ));
        for (i, pose) in path.iter().enumerate() {
            if i % options.vehicle_interval != 0 {
                continue;
            }
            let corners = vehicle_shape.transformed_corners(*pose);
            let points = corners
                .iter()
                .map(|p| format!("{},{}", fmt_f(p.x), fmt_f(p.y)))
                .collect::<Vec<_>>()
                .join(" ");
            svg.push_str(&format!("      <polygon points=\"{}\"/>\n", points));
        }
        svg.push_str("    </g>\n");
    }

    svg.push_str("  </g>\n</svg>\n");
    svg
}

fn fmt_f(value: f64) -> String {
    format!("{:.3}", value)
}

#[cfg(test)]
mod tests {
    use super::{render_svg, SvgOptions};
    use crate::collision::VehicleShape;
    use crate::map::OccupancyGrid;
    use crate::math::{Vec2, Vec3, Vec4};

    #[test]
    fn svg_contains_path_and_obstacles() {
        let grid = OccupancyGrid {
            width: 2,
            height: 2,
            resolution: 1.0,
            origin: Vec2::new(0.0, 0.0),
            data: vec![0, 1, 0, 0],
        };
        let path = vec![Vec3::new(0.5, 0.5, 0.0), Vec3::new(1.5, 1.5, 0.0)];
        let tree = vec![Vec4::new(0.5, 0.5, 1.0, 1.0)];
        let shape = VehicleShape::new(2.0, 1.0, 1.0, 0.5);
        let svg = render_svg(&grid, &path, &tree, &shape, &SvgOptions::default());
        assert!(svg.contains("<svg"));
        assert!(svg.contains("polyline"));
        assert!(svg.contains("rect"));
        assert!(svg.contains("polygon"));
    }
}
