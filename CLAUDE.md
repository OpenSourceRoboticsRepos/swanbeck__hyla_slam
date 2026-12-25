# CLAUDE.md

## What this is

Hyla-SLAM (Swanbeck and Pryor, IROS 2025, doi 10.1109/IROS60139.2025.11247133): LiDAR odometry and mapping for ROS 2
whose map is cut into cubic chunks. Chunks which are not needed are written to disk and dropped from memory, and are
read again when the robot comes back. The SLAM loop itself is a behaviour tree. C++20, ROS 2 Humble, CPU only.

## Packages

- `hyla_slam`: node `behaviors_node` (node name `hyla_slam`).
  - `hylacomylus/`: the map. `hasher.hpp` turns a point into a 256-bit chunk key (sign octant, |x|, |y|, |z| in chunk
    units), `chunk.hpp` loads and saves one chunk as a binary PCD named after its key, `hylacomylus.cpp` adds clouds,
    keeps the chunks of the last `scan_memory_horizon` clouds and writes the others to disk (`pruneStorage`).
  - `hyla_icp/`: localization, KISS-ICP (submodule, v1.0.0 + 9 commits) with a constant-velocity guess that uses the
    arrival times of the clouds (steady clock).
  - `ros/`: parameters (`generate_parameter_library`) and services (`~/index_data`, `~/get_map`, `~/unload_data`, ...).
- `hyla_slam_interfaces`: the service types. `hyla_slam_behaviors`: one BehaviorTree.CPP node per service (plugin).

There is no loop closure and no pose graph on `main` (an unfinished pose graph is on the branch `gtsam`).

## Build and run

`kiss-icp` is a submodule; the root `CMakeLists.txt` of `hyla_slam` needs it beside the package also for its Sophus patch.

    docker build -t osrr/swanbeck__hyla_slam:demo .
    docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/swanbeck__hyla_slam:demo          # simulated drive
    docker run --rm osrr/swanbeck__hyla_slam:demo --help                                          # datasets

## Docker section (replication files)

- `Dockerfile`: `ros:humble-ros-base`, KISS-ICP at the pinned commit, the three packages and the runner. No build type by
  default, as in the authors' own image (swanbeck/coral_hyla_slam); see the comment there for Release.
- `docker/hyla_replication/`: `bt_runner`, runs a tree without the Coral CLI. It loads the behaviours of this repository
  and has replacements for three behaviours whose source is not public (GetPointCloudData of watertender,
  RunningIsFailure, WaitForRemoteTrigger).
- `docker/demo/`: `bt.xml` and `params.yaml` are those of swanbeck/coral_examples (MIT); `demo.py` has the modes `demo`,
  `slam`, `identical`, `global`, `checks`; `session.py` drives the node; `sources.py` reads KITTI, NCLT, ROS 2 bags and
  makes the simulated street; `evaluate.py` has the errors and the PCD reader.
- `docker/fetch_kitti.py`: KITTI odometry 00 by range requests. `docker/patches/`: displacement, frames, storage; applied only with `--build-arg FIXES="..."`.
