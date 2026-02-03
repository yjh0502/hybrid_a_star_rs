# TODO

- [x] Step 1: Scaffold Rust crate structure (lib + bin), add base math/types utilities, and add initial unit tests.
- [x] Step 2: Port Reeds-Shepp (RS) path module with unit tests for invariants and known cases.
- [ ] Step 3: Implement ROS map YAML + PNG loader into an occupancy grid; add tests using demo map files.
- [ ] Step 4: Implement vehicle shape discretization, Bresenham line check, and collision checking; add unit tests on synthetic grids.
- [ ] Step 5: Port Hybrid A* core (state node, neighbor expansion, g/h cost, search loop) with unit tests on small maps.
- [ ] Step 6: Integrate planner with real map loading and demo start/goal; add an integration test that finds a path.
- [ ] Step 7: Implement SVG emitter for obstacles, search tree, path, and vehicle footprints; add output tests.
- [ ] Step 8: Build CLI wiring (args, file outputs) and a smoke test for end-to-end planning + SVG output.
