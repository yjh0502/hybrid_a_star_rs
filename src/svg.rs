use crate::collision::VehicleShape;
use crate::map::OccupancyGrid;
use crate::math::{Vec3, Vec4};

#[derive(Clone, Debug)]
pub struct SvgOptions {
    pub scale: f64,
    pub obstacle_color: String,
    pub background_color: String,
    pub path_color: String,
    pub path_reverse_color: String,
    pub tree_color: String,
    pub vehicle_color: String,
    pub vehicle_interval: usize,
    pub tree_stroke_width: f64,
    pub path_stroke_width: f64,
    pub debug_lines: Vec<String>,
    pub debug_font_size: f64,
    pub debug_color: String,
    pub debug_padding: f64,
}

impl Default for SvgOptions {
    fn default() -> Self {
        Self {
            scale: 10.0,
            obstacle_color: "#1b1b1b".to_string(),
            background_color: "#f5f2ea".to_string(),
            path_color: "#d1495b".to_string(),
            path_reverse_color: "#f4a261".to_string(),
            tree_color: "#6b7c93".to_string(),
            vehicle_color: "#00798c".to_string(),
            vehicle_interval: 8,
            tree_stroke_width: 0.05,
            path_stroke_width: 0.2,
            debug_lines: Vec::new(),
            debug_font_size: 0.6,
            debug_color: "#2b2b2b".to_string(),
            debug_padding: 0.6,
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

    if !options.debug_lines.is_empty() {
        let mut y = options.debug_padding + options.debug_font_size;
        svg.push_str(&format!(
            "  <g id=\"debug\" fill=\"{}\" font-family=\"sans-serif\" font-size=\"{}\">\n",
            options.debug_color,
            fmt_f(options.debug_font_size)
        ));
        for line in &options.debug_lines {
            svg.push_str(&format!(
                "    <text x=\"{}\" y=\"{}\">{}</text>\n",
                fmt_f(options.debug_padding),
                fmt_f(y),
                escape_xml(line)
            ));
            y += options.debug_font_size * 1.4;
        }
        svg.push_str("  </g>\n");
    }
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
        let segments = segment_path_by_direction(path);
        for (segment, forward) in segments {
            if segment.len() < 2 {
                continue;
            }
            let mut points = String::new();
            for pose in &segment {
                points.push_str(&format!("{},{} ", fmt_f(pose.x), fmt_f(pose.y)));
            }
            let color = if forward {
                &options.path_color
            } else {
                &options.path_reverse_color
            };
            svg.push_str(&format!(
                "    <polyline points=\"{}\" stroke=\"{}\" stroke-width=\"{}\" fill=\"none\"/>\n",
                points.trim_end(),
                color,
                fmt_f(options.path_stroke_width)
            ));
        }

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

fn segment_path_by_direction(path: &[Vec3]) -> Vec<(Vec<Vec3>, bool)> {
    if path.len() < 2 {
        return Vec::new();
    }

    let mut segments: Vec<(Vec<Vec3>, bool)> = Vec::new();
    let mut current_segment: Vec<Vec3> = Vec::new();
    let mut current_forward: Option<bool> = None;

    for i in 0..path.len() - 1 {
        let p0 = path[i];
        let p1 = path[i + 1];
        let dx = p1.x - p0.x;
        let dy = p1.y - p0.y;
        let heading_x = p0.z.cos();
        let heading_y = p0.z.sin();
        let forward = heading_x * dx + heading_y * dy >= 0.0;

        if current_forward.map_or(true, |dir| dir != forward) {
            if !current_segment.is_empty() {
                segments.push((current_segment, current_forward.unwrap()));
            }
            current_segment = Vec::new();
            current_forward = Some(forward);
            current_segment.push(p0);
        }

        current_segment.push(p1);
    }

    if let Some(dir) = current_forward {
        if !current_segment.is_empty() {
            segments.push((current_segment, dir));
        }
    }

    segments
}

fn escape_xml(input: &str) -> String {
    input
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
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
