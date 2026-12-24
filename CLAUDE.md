# CLAUDE.md

SEB-Naver (IROS 2025, arXiv 2503.02412): local navigation of car-like robots on uneven terrain. ROS 1 Noetic
catkin workspace (C++14, CUDA); `src/` is the workspace source folder.

## Pipeline (`plan_manage/launch/multi_sim.launch`)

- `simulator/fake_ugv` (package `kimatic_simulator`): kinematic car on a point cloud map (`maps/*.pcd`), 100 Hz odometry.
- `simulator/laser_simulator`: 32-line lidar rendered on the CPU.
- `uneven_mapping/terrain_analyzer`: local elevation map and SE(2) traversability in CUDA (`src/TerrainBank.cu`),
  signed distance field on the CPU. `params/elevation_map_gpu.yaml`. Arrays are fixed: 100000 cells, 65536 points.
- `planner/arc_planner/path_search`: hybrid A* with Reeds-Shepp shots (OMPL).
- `planner/arc_planner/plan_manage`: state machine (`replan_fsm.cpp`), PHR-ALM + L-BFGS trajectory optimisation
  (`include/arcPlan/Trajopt_alm.hpp`), `config/planning.yaml`.
- `mpc_controller`: tracking MPC (CasADi `sqpmethod` with qpOASES), `params/controller.yaml`.

Goals arrive on `/move_base_simple/goal` (RViz "2D Nav Goal"); trajectories leave on `/planner/dptrajectory`.
`tank_sdk`, `tank_slam` and `plan_debug.launch` belong to the real robot.

## Build and run

`catkin_make -DCMAKE_BUILD_TYPE=Release` needs CUDA, OMPL, CasADi built with qpOASES, and the message packages built
first (undeclared dependencies on `tank_sdk`). The Docker image does all this for the simulation packages only.

## Docker

- `Dockerfile`: CUDA 11.1 + ROS Noetic + CasADi 3.5.5; an NVIDIA GPU is required at run time.
- `docker/sebnaver_demo`: catkin package with the headless launch file, the mapping benchmark (Fig. 6), the
  closed-loop test, the planning benchmark (Table II) and `scripts/run_demo.sh`, the entry point.
- `docker run --rm --gpus all <image> [all|mapping|nav|planning|lidar]`; variables `PAIRS`, `GOALS`, `MAPS`, `OUT_DIR`, `STRICT=1`,
  `SETTINGS=alt` (attitude limit 0.52 rad, `past` 3, `delta` 1e-4). `planning` uses the whole known terrain, `lidar` one second of lidar.
- `docker/patches/suggested_fixes.patch`: optional, `--build-arg PATCH=suggested_fixes`.
