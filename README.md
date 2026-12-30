# min_laptime_mpc

**Model Predictive Contouring Control for a Formula Student Driverless car.** The controller receives the track as known so far and the state of the car, and decides 100 times per second how to steer, accelerate and brake. Nobody gives it a racing line or a speed profile: both come out of one optimization over the next 2 seconds, solved with [acados](https://docs.acados.org/).

The goal is the real car. [PACSim](https://github.com/PacSim/pacsim) is the test bench.

> **Status: simulation only.** Every result on this page comes from a simulator. Nothing has been tested on the real car yet, and several vehicle parameters are still assumptions.

ROS 2 Humble · C++17 · Python 3.10 · CasADi 3.7.2 · acados (SQP-RTI, HPIPM)

![Line and speed on FSI24](docs/images/fsi24_line_and_speed.png)

*One PACSim run on FSI24 with the full chain (simulated perception up to 25 m, SLAM, planner, MPC): 34.1 s for the first lap, 25.9 s for the second, no cones hit.*

**Contents:** [The chain](#the-chain) · [How it works](#how-it-works) · [Results](#results) · [What you need](#what-you-need) · [Build and run](#build-and-run) · [Interfaces](#interfaces) · [Key parameters](#key-parameters) · [Known limits](#known-limits) · [Layout](#repository-layout) · [Documentation](#documentation)

## The chain

```mermaid
flowchart TB
    P["Perception"] -->|"cones"| S["SLAM"]
    P -->|"cones, colour"| T["cone_track_planner"]
    S -->|"pose, cone map"| T
    T -->|"TrackEstimate:<br/>centerline, left and right cones"| M["min_laptime_mpc<br/>(this repository)"]
    S -->|"pose, speed, yaw rate"| M
    M -->|"steering"| V["Car or PACSim"]
    M -->|"planned force"| A["min_laptime_actuators"]
    A -->|"rear motors, hydraulic brake"| V
```

The centerline is only a coordinate axis, not a path to follow. On the first lap it grows as cones are seen, and the car always plans to be able to stop within the part it knows.

The actuator layer is optional: by default (`actuators: false`) the node sends four ideal wheel torques straight to PACSim. The chain has been run with an EKF SLAM and with a graph SLAM, both in private repositories.

## How it works

**Model in track coordinates.** The state is the distance `s` along the centerline, the lateral offset, the heading error, speed, steering angle, yaw rate and acceleration; the inputs are jerk and steering rate. The model is a kinematic single track with three corrections that can be read off a driving log: rear slip, understeer and yaw lag.

**Progress as the objective.** The cost rewards the distance reached at the end of the horizon. The other terms are small and only keep the commands smooth. Curvature and track widths are functions of `s` inside the optimization, so the solver knows that braking makes it reach a corner later.

**Corridor from the cones.** The free width is measured from the cones, perpendicular to the centerline, and checked at the front, the middle and the rear of the car's outline. In a corner the nose swings outwards, and that counts.

**Two friction ellipses.** One for the whole car, with downforce and separate limits for traction and braking. One for the rear axle alone, with load transfer: braking unloads it, and beyond its limit the car spins even though the whole-car ellipse is still satisfied.

**Excess yaw rate.** When the rear slides, the car turns more than its steering explains. That difference is measured and carried into the prediction; without it the solver would not see that the rear limit is already exceeded.

**Delay compensation.** Before solving, the state is moved forward to the moment when the new steering command will take effect, using the commands already sent.

**Terminal speed limit.** The solver cannot see the corner after the horizon. The speed at the last stage is limited so that the car can still brake for what follows; on a track that is still open the limit is zero at the last known point.

**Safe stop.** An old state, repeated solver failures, leaving the track limits or the end of the known track lead to a controlled stop, still steering along the track as long as there is something to steer by. When no known cones are seen for a while, the allowed speed falls until they are back.

All constraints are soft, with a high price, so the solver has a solution from any state. Each cycle does one SQP-RTI iteration. The full formulation, with equations, is in [docs/THEORY.md](docs/THEORY.md).

## Results

**PACSim, 10 tracks, 3 runs per track and per column, 2 laps per run: 60 runs out of 60 completed, 0 cones hit.** Lap times and cones come from PACSim's own report. Simulated car of 230 kg. Mean of the 3 runs, in seconds:

| Track | Exact track and state<br/>lap 1 / lap 2 | Full chain, cones up to 25 m<br/>lap 1 / lap 2 |
|---|---|---|
| FSE23 | 19.97 / 19.68 | 22.84 / 19.65 |
| FSG21 | 16.89 / 16.44 | 19.63 / 16.47 |
| FSI24 | 26.62 / 25.72 | 34.12 / 25.89 |
| FSG23 | 25.43 / 24.79 | 29.91 / 24.89 |
| FSCZ24 | 22.19 / 21.75 | 26.89 / 21.79 |
| FSE22 (control) | 14.90 / 14.69 | 16.82 / 14.76 |
| FSG19 (control) | 20.98 / 20.33 | 26.51 / 20.35 |
| FSO20 (control) | 29.21 / 28.33 | 35.40 / 28.41 |
| FSS22_V1 (control) | 17.89 / 17.50 | 25.48 / 17.52 |
| FSS22_V2 (control) | 11.95 / 11.66 | 13.26 / 11.75 |
| **Sum** | **206.0 / 200.9** | **250.8 / 201.5** |

- *Exact track and state*: whole map and true pose given, to judge the controller alone. *Full chain*: simulated perception, SLAM, planner and MPC; nothing is known in advance.
- The *control* tracks were never used for tuning.
- The first lap depends on how far the cones are seen: with 15 m instead of 25 m, same tracks and runs, its sum goes from 250.8 to 383.3 s, and that of the second laps from 201.5 to 202.8 s, again with 0 cones.

| Other tests | Setup | Outcome |
|---|---|---|
| Grip 15% lower than the controller believes | PACSim with load transfer added, a different car, 10 tracks x 3 | 30 of 30 runs completed, 0 cones, second laps 208.9 s in total (207.6 s with nominal grip). Without the rear axle limit and the excess yaw rate: 12 of 30, 58 cones |
| Faults: perception gaps, false cones, pose jumps and slips, frozen SLAM, missing cones | PACSim, full chain, cones up to 15 m, 5 tracks, 55 runs, version before the rear axle limit | No run left the track, 2 cones hit. The car stopped when the SLAM froze (5 of 5, as intended) and in 3 of 10 runs with one or two cones missing in a corner |
| Computing time of a control cycle | PACSim, 10 tracks, one simulation at a time, development computer | 99th percentile of 3.3 ms or less on every track, for a period of 10 ms |

More tests, earlier versions and failed attempts: [docs/ROADMAP.md](docs/ROADMAP.md) (in Italian).

## What you need

This package does not build on its own. It needs three sibling packages that are **not public at the moment**: `min_laptime_msgs`, `min_laptime_actuators` and `cone_track_planner`. It also needs PACSim, with the additions described below.

**Without them** you can read the formulation and generate the solver as C code. With acados installed (we use commit `5554d3bc`):

```bash
python3 -m venv .venv && source .venv/bin/activate
export ACADOS_SOURCE_DIR=/opt/acados LD_LIBRARY_PATH=/opt/acados/lib
pip install -r python_model/requirements.txt -e $ACADOS_SOURCE_DIR/interfaces/acados_template
python3 python_model/generate_mpcc.py      # writes c_generated_code/
```

**With them**, the workspace looks like this. Paths are fixed in the scripts, so this repository must be cloned into a folder called `Min_laptime_MPC`:

```
<workspace>/                  mounted as /workspace in the container
  Min_laptime_MPC/            this repository
  min_laptime_msgs/
  min_laptime_actuators/
  cone_track_planner/
  pacsim/
  .venv_mpc/                  Python environment for the code generation
```

- **Container:** Ubuntu 22.04 with ROS 2 Humble and acados in `/opt/acados`. `scripts/dev.sh` finds the VS Code devcontainer of the workspace; for any other container set `ETDV_CONTAINER` to its name. [`scripts/setup_acados.sh`](scripts/setup_acados.sh) installs acados and the Python environment.
- **PACSim:** ours publishes the centerline on `/pacsim/track/centerline_smoothed`. The runs use track files called `<track>_dense_centerline.yaml`, written by [`scripts/densify_centerline.py`](scripts/densify_centerline.py).

## Build and run

Everything goes through `scripts/dev.sh`, launched from the host:

```bash
scripts/dev.sh build                                      # solver generation and colcon build
scripts/dev.sh test                                       # unit tests
scripts/dev.sh offline --track all                        # closed loop without ROS, 10 tracks in seconds
scripts/dev.sh offline --track all --chain perception     # the car knows only the cones it has seen
scripts/dev.sh offline --track FSG23 --grip 0.85          # a car that differs from the model
scripts/dev.sh robust                                     # 10 tracks x 7 cases: grip, mass, delay, noise
scripts/dev.sh sim --tracks FSE23 --laps 2 --label try1   # PACSim, results in ../test_results/try1
scripts/dev.sh sim --tracks FSE23 --chain perception      # PACSim with simulated perception and our planner
scripts/dev.sh sim --tracks FSE23 --actuators             # with rear motors and hydraulic brake
scripts/dev.sh foxglove                                   # in another terminal: ws://localhost:8766 shows runs started with sim --foxglove
scripts/dev.sh sim --tracks FSE23 --chain perception --bag  # saves FSE23.db3, to replay in Foxglove with config/foxglove_video_layout.json
scripts/dev.sh battery try2                               # PACSim, 10 tracks x 3
```

`--chain slam` and `--chain graph_slam` run the full chain and need the corresponding private SLAM.

To watch a run live, from a shell inside the container with the workspace sourced:

```bash
ros2 launch min_laptime_mpc mpc_pacsimlaunch.py track_name:=FSG21_dense_centerline.yaml
```

then open `ws://localhost:8765` in Foxglove. The node writes `mpc_telemetry.csv`, `mpc_timing.csv` and `mpc_main.log` into `log_dir`.

## Interfaces

Node `mpc_controller`, executable `mpc_pacsim_node`. Poses are in the `map` frame and refer to the centre of gravity, x forward, y left.

**Inputs**

| Topic | Type | When |
|---|---|---|
| `track_topic`, normally `/planner/track` | `min_laptime_msgs/TrackEstimate` | Track from the planner |
| `/planner/cones_seen` | `std_msgs/Header` | With `track_topic`: time of the last scan with known cones |
| `/pacsim/track/landmarks` | `pacsim/Track` | `track_topic` empty: true cones |
| `centerline_topic`, default `/pacsim/track/centerline_smoothed` | `visualization_msgs/MarkerArray` | `track_topic` empty: true centerline |
| `odometry_topic` | `nav_msgs/Odometry`, velocities in the car frame | State from a SLAM |
| TF `map` → `car` and `/pacsim/velocity` | `geometry_msgs/TwistWithCovarianceStamped` | `odometry_topic` empty: true state |

**Outputs**

| Topic | Type | Content |
|---|---|---|
| `/pacsim/steering_setpoint` | `pacsim/StampedScalar` | Steering wheel angle [rad] |
| `/pacsim/torques_max` | `pacsim/Wheels` | Four motor torques [Nm], with `actuators: false` |
| `/mpc/drive_command` | `min_laptime_msgs/DriveCommand` | Force planned for the next 0.3 s or more [N], with `actuators: true` |
| `/mpc/predicted_path`, `/mpc/predicted_spheres` | `visualization_msgs/Marker` | Predicted motion over the horizon, starting in green |
| `/mpc/reference_path`, `/mpc/reference_spheres` | `visualization_msgs/Marker` | Centerline, in cyan |

A stop can be requested while driving; it is final until the node is restarted:

```bash
ros2 param set /mpc_controller emergency_stop true
```

## Key parameters

All values, with units, are in [`config/mpc_params.yaml`](config/mpc_params.yaml). These matter most:

| Parameter | Value | Meaning |
|---|---|---|
| `mpc_horizon`, `mpc_dt` | 40, 0.05 s | Horizon of 2 s. The only two that need a new `dev.sh build` |
| `mu_lat`, `mu_drive`, `mu_brake` | 1.05, 0.55, 0.75 | Usable grip of the car: lateral, traction, braking |
| `mu_rear_lat`, `mu_rear_lon`, `cg_height` | 1.05, 1.0, 0.28 m | Limit of the rear axle and load transfer |
| `safety_margin` | 0.25 m | Between the side of the car and the cones |
| `max_straight_speed` | 25 m/s | Speed limit |
| `exploration_grip`, `exploration_speed` | 0.8, 15 m/s | Share of grip and speed limit until the lap is closed |
| `terminal_decel` | 4 m/s² | Braking assumed beyond the horizon |
| `steering_delay`, `torque_delay` | 0.05, 0.02 s | From command to effect |

Vehicle, delays and tyre behaviour are to be measured, not tuned: if the car oscillates, look at the model before the weights. How to choose each one: [docs/PARAMETERS.md](docs/PARAMETERS.md).

## Known limits

- **Grip has to be measured.** Offline, with a car 20% less grippy than the controller believes, 7 tracks out of 10 are completed; at 25%, 4 out of 10. With 15% less grip, 10% more mass also costs 3 cones over the 10 tracks, and 20 ms of extra delay costs 2.
- **PACSim is kinder than reality.** Its tyres have no longitudinal limit, so the ones in the controller are ours; it has no load transfer unless added; its simulated perception has about 2 cm of noise.
- **Missing cones.** With one or more cones missing in a row, the car may stop at the end of the track it knows and not start again.
- **Motors and brake.** Delays and limits of `min_laptime_actuators` are assumptions, not measurements.
- **Not a safety system.** If the MPC process dies, only the actuator layer brakes, with the steering held: in simulation, from a fast straight, the car left the track in 5 runs out of 10. A real car needs an independent watchdog on the emergency brake.
- **Tied to PACSim.** The node still uses PACSim messages. The controller class (`MpcController`) depends on neither ROS nor PACSim.

What is missing for the real car, in order: [docs/VEHICLE.md](docs/VEHICLE.md) (in Italian).

## Repository layout

```
config/mpc_params.yaml     All parameters of the controller
python_model/              CasADi model and generation of the acados solver
include/, src/             Controller (no ROS), track, solver wrapper, logger, ROS node
sim/                       Offline closed loop with PACSim's vehicle model
test/                      Unit tests; loss of the pose against PACSim
launch/                    Live run with Foxglove; headless run used by run_sim.py
scripts/dev.sh             Entry point: build, test, simulate
scripts/run_sim.py         PACSim runs judged by the official report
scripts/                   Tuning, robustness, model identification, faults, plots
docs/                      Formulation, parameters, results, path to the real car
```

`c_generated_code/` is written by `dev.sh build` and is not versioned.

## Documentation

- [Formulation](docs/THEORY.md): model, constraints, cost, from measurement to command
- [Parameters](docs/PARAMETERS.md): where each value comes from and how to tune
- [Results and open points](docs/ROADMAP.md) (Italian)
- [Towards the real car](docs/VEHICLE.md): interfaces, missing pieces, track tests (Italian)
- [Review of the first version](docs/REVIEW_2026-12.md) (Italian)
