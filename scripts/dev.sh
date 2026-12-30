#!/usr/bin/env bash
# Single entry point to the project's container. Run it from the host.
#
#   dev.sh up                      start the container
#   dev.sh codegen                 generate the acados solver from python_model/
#   dev.sh build                   codegen + colcon build of min_laptime_msgs, min_laptime_actuators, cone_track_planner, min_laptime_mpc
#   dev.sh slam                    build the EKF SLAM (private: needs its branch and external/, not in this repo)
#   dev.sh graph-slam [jobs]       build the graph SLAM (private: needs its repo and external/, not in this repo)
#   dev.sh test                    gtest unit tests
#   dev.sh offline [args]          closed-loop simulation without ROS
#   dev.sh robust [args]           offline, 10 tracks x 7 plants that differ from the model
#   dev.sh colours [args]          offline, planner with, without and with wrong cone colours
#   dev.sh tune [tune.py args]     parameter search on the offline simulator
#   dev.sh sim [run_sim.py args]   PACSim runs, e.g. --tracks FSE23 --laps 2
#   dev.sh battery <label>         10 tracks x 3 repetitions, 5 at a time
#   dev.sh faults <label> [chain]  full chain (slam | graph_slam), 5 tracks, everything that can go wrong
#   dev.sh foxglove                ws://localhost:8766 shows the run started with sim --foxglove; layout in config/foxglove_layout.json
#   dev.sh exec <command>          any command, with ROS and acados set up
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="$(dirname "$PKG_DIR")"

# The devcontainer is found by the label VS Code puts on it, not by its random name.
CONTAINER="${ETDV_CONTAINER:-$(docker ps -aq --filter "label=devcontainer.local_folder=${WS_DIR}" | head -1)}"
if [ -z "$CONTAINER" ]; then
    echo "No devcontainer for ${WS_DIR}: open it once in VS Code (Reopen in Container) or set ETDV_CONTAINER." >&2
    exit 1
fi
if [ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER")" != "true" ]; then
    docker start "$CONTAINER" >/dev/null
fi

in_container() {
    docker exec -i "$CONTAINER" bash -c '
        set -e
        export ACADOS_SOURCE_DIR=/opt/acados LD_LIBRARY_PATH=/opt/acados/lib:${LD_LIBRARY_PATH:-}
        source /opt/ros/humble/setup.bash
        [ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash
        cd /workspace
        "$@"' _ "$@"
}

# The SLAMs are private: what is needed to build them is not versioned here.
private_file() {
    [ -f "$PKG_DIR/external/$1" ] || { echo "external/$1 is missing: the SLAMs are private and not part of this repository." >&2; exit 1; }
}

codegen() { in_container .venv_mpc/bin/python3 Min_laptime_MPC/python_model/generate_mpcc.py; }

# One block, so that editing this file does not disturb a running instance.
{
cmd="${1:-}"
[ $# -gt 0 ] && shift
case "$cmd" in
    up)      docker ps --filter "id=$CONTAINER" --format '{{.Names}} {{.Status}}' ;;
    codegen) codegen ;;
    build)   codegen
             in_container env MAKEFLAGS=-j8 colcon build --symlink-install --packages-select min_laptime_msgs min_laptime_actuators cone_track_planner min_laptime_mpc \
                 --cmake-args -DCMAKE_BUILD_TYPE=Release "$@" ;;
    slam)    private_file ekf_slam.patch
             mkdir -p "$WS_DIR/external/ekf_slam"
             git -C "$WS_DIR" archive "${1:-origin/ekf_slam}" ekf_slam/CMakeLists.txt ekf_slam/package.xml ekf_slam/README.md \
                 ekf_slam/config ekf_slam/include ekf_slam/launch ekf_slam/scripts ekf_slam/src | tar -x -C "$WS_DIR/external"
             patch -s -d "$WS_DIR/external/ekf_slam" -p2 < "$PKG_DIR/external/ekf_slam.patch"
             in_container colcon build --symlink-install --packages-select ekf_slam --cmake-args -DCMAKE_BUILD_TYPE=Release ;;
    graph-slam)
             # Private code: it stays in ../external, never in our repositories. Needs GTSAM.
             private_file graph_slam.commit
             rm -rf "$WS_DIR/external/etdv_slam" && mkdir -p "$WS_DIR/external/etdv_slam"
             git -C "$WS_DIR/external/team_ref/submodules/slam" archive "$(cat "$PKG_DIR/external/graph_slam.commit")" | tar -x -C "$WS_DIR/external/etdv_slam"
             in_container env MAKEFLAGS="-j${1:-4}" colcon build --packages-select etdv_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
             in_container colcon test --packages-select etdv_slam --event-handlers console_direct+
             in_container colcon test-result --test-result-base build/etdv_slam --verbose ;;
    test)    in_container colcon test --packages-select min_laptime_actuators cone_track_planner min_laptime_mpc --event-handlers console_direct+
             in_container colcon test-result --test-result-base build/min_laptime_actuators --verbose
             in_container colcon test-result --test-result-base build/cone_track_planner --verbose
             in_container colcon test-result --test-result-base build/min_laptime_mpc --verbose ;;
    offline) in_container install/min_laptime_mpc/lib/min_laptime_mpc/closed_loop_sim "$@" ;;
    tune)    in_container python3 Min_laptime_MPC/scripts/tune.py "$@" ;;
    robust)  in_container python3 Min_laptime_MPC/scripts/robustness.py "$@" ;;
    colours) in_container python3 Min_laptime_MPC/scripts/colours.py "$@" ;;
    sim)     in_container python3 Min_laptime_MPC/scripts/run_sim.py "$@" ;;
    battery) in_container python3 Min_laptime_MPC/scripts/run_sim.py --tracks all --laps 2 --reps 3 --jobs 5 --label "${1:?label}" ;;
    faults)  in_container python3 Min_laptime_MPC/scripts/run_sim.py --tracks tune --laps 2 --fault all --label "${1:?label}" \
                 --chain "${2:-slam}" --jobs "$([ "${2:-slam}" = graph_slam ] && echo 2 || echo 3)" ;;  # The graph SLAM needs more memory
    foxglove) exec python3 "$PKG_DIR/scripts/foxglove_tunnel.py" "$CONTAINER" "$@" ;;
    exec)    in_container "$@" ;;
    *)       sed -n '2,19p' "$0"; exit 1 ;;
esac
exit
}
