# TODO

- [x] Step 1: Scaffold Rust crate structure (lib + bin), add base math/types utilities, and add initial unit tests.
- [x] Step 2: Port Reeds-Shepp (RS) path module with unit tests for invariants and known cases.
- [x] Step 3: Implement ROS map YAML + PNG loader into an occupancy grid; add tests using demo map files.
- [x] Step 4: Implement vehicle shape discretization, Bresenham line check, and collision checking; add unit tests on synthetic grids.
- [x] Step 5: Port Hybrid A* core (state node, neighbor expansion, g/h cost, search loop) with unit tests on small maps.
- [x] Step 6: Integrate planner with real map loading and demo start/goal; add an integration test that finds a path.
- [x] Step 7: Implement SVG emitter for obstacles, search tree, path, and vehicle footprints; add output tests.
- [x] Step 8: Build CLI wiring (args, file outputs) and a smoke test for end-to-end planning + SVG output.
- [x] Step 9: Add batch runner script + HTML index for all map YAMLs.
- [x] Step 10: Add SVG debug overlay (planning time, path stats, poses).
- [x] Step 11: Diagnose zigzag rendering and fix via gear-switch penalty + forward/reverse path segmentation.
