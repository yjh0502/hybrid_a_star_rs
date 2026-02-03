use std::fs;
use std::process::Command;

#[test]
fn cli_generates_svg() {
    let exe = env!("CARGO_BIN_EXE_hybrid_a_star_rs");
    let svg_path = std::env::temp_dir().join(format!(
        "hybrid_astar_smoke_{}.svg",
        std::process::id()
    ));

    let status = Command::new(exe)
        .args([
            "--map",
            "../Hybrid_A_Star/maps/map.yaml",
            "--start",
            "7.5,41.5,0",
            "--goal",
            "40.5,7.5,0",
            "--svg",
            svg_path.to_str().expect("svg path"),
        ])
        .status()
        .expect("run CLI");

    assert!(status.success());
    let svg = fs::read_to_string(&svg_path).expect("read svg");
    assert!(svg.contains("<svg"));

    let _ = fs::remove_file(&svg_path);
}
