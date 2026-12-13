# Repository Guidelines

## Project Structure & Module Organization

This repository builds and launches a ROS 2 Jazzy development container for the ProVANT Simulator. Podman is the primary runtime (`build.sh`, `run.sh`, `Makefile`); `build_docker.sh`, `run_docker.sh`, and `clean_docker.sh` are the legacy Docker equivalents.

`Containerfile` has two stages. `BASE_ROS` (from `osrf/ros:jazzy-desktop-full`) installs the apt and pip dependencies, then runs `install-gcc.sh` (GCC 13), `install-casadi.sh` (CasADi 3.7.2 with IPOPT), and `install-boost.sh` (Boost 1.81). `install-cmake.sh` is copied but not run. `FINAL_ROS` creates a user matching the host user and UID/GID with passwordless sudo, runs `rosdep install` against `shared/prov_sim_agents/RMF_ProVANT_Enviroment`, and symlinks `shared/.bash_history` and `shared/.zsh_history` into the user's home.

`shared/` is mounted at `/mnt/shared` in the container:

- `shared/prov_sim_agents/` is a separate Git repository (`iurobpn/prov_sim_agents`), not tracked here. It is the default container workdir and the ROS 2 workspace for integrated Open-RMF + ProVANT work, coordinated through its `RMF_ProVANT_Enviroment/` submodule. Its own `AGENTS.md` governs work inside it; read it before changing anything there.
- `shared/ros2_ws/` is the standalone simulator workspace. `shared/ros2_ws/src/ProVANT_Simulator_Developer` is this repository's only submodule; its code is organized by ROS package (`provant_simulator_*`, `provant_virtual_hardware/`).
- `shared/scene/` holds obstacle scenes: `scene_3D_*.json` with matching `scene_world_*.sdf`.
- ROS 1 (Noetic/catkin) leftovers: `shared/launch_gz.sh`, `shared/.prov`, and the git-ignored `catkin_ws/`, `sim/`, `sim_quad/`, `json/`, and `provant-simulator-adds/`. `shared/reown.sh` resets ownership of `/mnt/shared`.

Two checkouts of ProVANT_Simulator_Developer exist: the submodule in `shared/ros2_ws/src/` and the one in `shared/prov_sim_agents/RMF_ProVANT_Enviroment/ProVANT_Simulator_Developer/`. Confirm which one a task targets before editing.

`README.md` still describes the old ROS 1/catkin Docker workflow; trust this file and the scripts over it. `build/`, `install/`, and `log/` directories are generated and git-ignored.

Agents must not commit, push, or otherwise change Git state in this repository, its submodule, or `prov_sim_agents`; leave that to the user.

## Build, Run, and Development Commands

- `git submodule update --init --recursive` fetches the simulator submodule.
- Clone `prov_sim_agents` into `shared/prov_sim_agents/` with its submodules before building: the image build bind-mounts it for `rosdep` and fails without it.
- `make [img=name]` or `./build.sh [-u username] [image_name]` builds `provant` (default) and tags the `BASE_ROS` stage as `provant-base`. The host user and UID/GID are baked into the image unless `-u` is given.
- `./run.sh [-n|--new] [image_name] [command...]` starts the container `prov` from `image_name` (default `provant`) on the Podman network `prov-ros-dev` and runs `command` (default `bash`). If `prov` is already running, the command runs in it via `podman exec`. If it exists but is stopped, it restarts with its original image and command; `--new` removes and recreates it. It uses `pod_run`/`pod_start` from `~/git/scripts/containers.sh` (downloaded to `~/.cache/provant/` if missing). Those mount `shared/` at `/mnt/shared`, forward X11, and detect AMD or NVIDIA GPUs (override with `GPU=auto|nvidia|amd|none`; NVIDIA needs a CDI spec). `~/.gz` and `~/.gazebo` are mounted at the same paths. The workdir is `/mnt/shared/prov_sim_agents` when that directory exists. `run.sh` has no `-g` flag; that belongs to `run_docker.sh`.
- Simulator workspace: `cd /mnt/shared/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install`, then `source install/setup.bash` before running ROS tools.
- Integrated workspace, from `/mnt/shared/prov_sim_agents`: `./init.sh` does a clean rebuild with `rosdep`; `source rosenv.sh` (or `rosenv.zsh`) sets up ROS with `ROS_DOMAIN_ID=53`; `./run_rmf.sh --profile x500|x500-scout [--record]` launches the RMF simulation; `./kill.sh` stops leftover ROS and Gazebo processes. See that repository's `AGENTS.md` and `docs/` for details.
- Run `colcon test --event-handlers console_direct+` and `colcon test-result --verbose` from the workspace you built to execute package tests and report failures.

## Coding Style & Naming Conventions

Follow the surrounding ROS 2 package conventions. C++ targets C++17 and enables `-Wall -Wextra -Wpedantic`; use `snake_case` for files, variables, ROS packages, topics, and executables, and PascalCase for C++ types. Match existing two-space CMake indentation and use the configured `ament_lint_auto` checks. The custom linter package (`provant_simulator_linters`) intentionally disables flake8 and uncrustify; keep Python code PEP 8-like and format C++ with the project clang-format setup (`ament_cmake_clang_format` is installed in the image). Shell helpers are bash or zsh scripts with `-h` usage text; keep that pattern.

## Testing Guidelines

Place C++ unit tests in a package's `tests/` directory using `test_<component>.cpp` and register them with `ament_add_gtest`. Keep ROS launch tests in `launch_tests/` and Python tests named `test_*.py`. Integration test packages live in `provant_simulator_tests/`. Script tests for `prov_sim_agents` live in its `tests/` directory and run with pytest. Add a regression test for behavior changes when practical; this repository specifies no coverage threshold. Container changes have no automated tests: verify them by rebuilding with `./build.sh` and launching with `./run.sh`.
