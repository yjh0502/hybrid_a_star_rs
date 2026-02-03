use crate::math::Vec2;
use serde::Deserialize;
use std::path::{Path, PathBuf};

#[derive(Debug)]
pub struct OccupancyGrid {
    pub width: usize,
    pub height: usize,
    pub resolution: f64,
    pub origin: Vec2,
    pub data: Vec<u8>,
}

impl OccupancyGrid {
    pub fn from_yaml(path: &Path) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let yaml = std::fs::read_to_string(path)?;
        let meta: MapYaml = serde_yaml::from_str(&yaml)?;

        let image_path = resolve_image_path(path, &meta.image);
        let image = image::open(&image_path)?;
        let gray = image.to_luma8();
        let (width, height) = gray.dimensions();
        let width_usize = width as usize;
        let height_usize = height as usize;
        let mut data = vec![0u8; width_usize * height_usize];

        let occupied_thresh = meta.occupied_thresh;
        let free_thresh = meta.free_thresh;
        let negate = meta.negate != 0;

        for y in 0..height {
            for x in 0..width {
                let pixel = gray.get_pixel(x, y)[0] as f64 / 255.0;
                let occ = if negate { pixel } else { 1.0 - pixel };
                let value = if occ > occupied_thresh {
                    1
                } else if occ < free_thresh {
                    0
                } else {
                    1
                };

                let grid_y = height - 1 - y;
                let idx = (grid_y * width + x) as usize;
                data[idx] = value;
            }
        }

        Ok(Self {
            width: width_usize,
            height: height_usize,
            resolution: meta.resolution,
            origin: Vec2::new(meta.origin[0], meta.origin[1]),
            data,
        })
    }

    pub fn index(&self, x: usize, y: usize) -> usize {
        y * self.width + x
    }

    pub fn is_occupied(&self, x: usize, y: usize) -> bool {
        if x >= self.width || y >= self.height {
            return false;
        }
        self.data[self.index(x, y)] != 0
    }

    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        let x_lower = self.origin.x;
        let y_lower = self.origin.y;
        let x_upper = self.origin.x + self.width as f64 * self.resolution;
        let y_upper = self.origin.y + self.height as f64 * self.resolution;
        (x_lower, x_upper, y_lower, y_upper)
    }
}

#[derive(Debug, Deserialize)]
struct MapYaml {
    image: String,
    resolution: f64,
    origin: [f64; 3],
    occupied_thresh: f64,
    free_thresh: f64,
    negate: i32,
}

fn resolve_image_path(yaml_path: &Path, image: &str) -> PathBuf {
    let image_path = Path::new(image);
    if image_path.is_absolute() {
        image_path.to_path_buf()
    } else {
        yaml_path
            .parent()
            .unwrap_or_else(|| Path::new("."))
            .join(image)
    }
}

#[cfg(test)]
mod tests {
    use super::OccupancyGrid;
    use std::path::Path;

    #[test]
    fn load_demo_map_has_obstacles_and_free() {
        let map_path = Path::new("../Hybrid_A_Star/maps/map.yaml");
        assert!(map_path.exists(), "demo map.yaml missing");
        let grid = OccupancyGrid::from_yaml(map_path).expect("load map");
        assert!(grid.width > 0);
        assert!(grid.height > 0);
        assert!(grid.data.len() == grid.width * grid.height);
        assert!((grid.resolution - 1.0).abs() < 1e-9);

        let mut has_free = false;
        let mut has_occupied = false;
        for value in grid.data.iter() {
            if *value == 0 {
                has_free = true;
            } else {
                has_occupied = true;
            }
            if has_free && has_occupied {
                break;
            }
        }
        assert!(has_free, "expected some free cells");
        assert!(has_occupied, "expected some occupied cells");
    }
}
