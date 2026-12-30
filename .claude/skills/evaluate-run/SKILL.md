---
name: evaluate-run
description: Run PACSim simulations of min_laptime_mpc and diagnose the result (cones, lap time, latency). Use when validating a controller change, comparing two versions, or explaining why a cone was hit.
---

# Evaluate a run

## Run

```bash
scripts/dev.sh sim --tracks FSG23 --laps 2 --label my_change
scripts/dev.sh sim --tracks tune --laps 2 --jobs 4 --label my_change_tune
scripts/dev.sh sim --tracks FSG23 --controller pid --laps 3 --label pid_ref
```

`--chain` says what the MPC is given: `truth` (default, isolates the controller), `perception` (cones as seen, true pose), `slam` (everything estimated). `--fault all` with a chain breaks things on purpose: see `FAULTS` in `scripts/run_sim.py`.

`--actuators` puts rear motors and hydraulic brake between the MPC and PACSim, with `--fault actuators` for their failures; `actuators.csv` then holds what the wheels got. PACSim's tyres have no longitudinal limit: judge the balance from *tyre use* in the summary, not from cones.

Outputs in `../test_results/<label>/`: `summary.md`, and per run `result.json`, `report-*.yaml`, `mpc_telemetry.csv.gz`, `stdout.log`.

Status other than `OK` means the run is invalid: read `stdout.log` before drawing conclusions.

## Compare

Compare on the same tracks, laps and `--jobs`. Runs are not bit-identical: treat lap differences under 0.05 s as noise and use at least 3 repetitions before claiming an improvement.

## Diagnose a cone

1. `report-*.yaml` gives `occurence_time` and `car_position` of each `doo`.
2. In the telemetry, look at the 1.5 s before that time.
3. With `--chain perception|slam`, first find the link at fault: compare the same track with `truth`, then
   `scripts/dev.sh exec python3 Min_laptime_MPC/scripts/chain_error.py test_results/<label>`. *Beside* above `safety_margin` means map and pose, not control. For a wrong path, `offline --chain perception --trace <dir>` and `scripts/plot_planner.py`. If the car stops with "lateral error limit exceeded", suspect the planner: run with `--trace-planner` and replay `planner_trace.txt` with `build/cone_track_planner/replay_planner` (its README has the options).
4. Decide which one failed, in this order:
   - **Corridor**: do `w_l`, `w_r` match the real width there? Compare with the cones in the track file.
   - **Constraint**: was `e_y` inside the bounds but the vehicle footprint outside (large `e_psi`)?
   - **Prediction**: is `error_pred_ey` or `error_pred_v` growing? Then it is a model or delay error.
   - **Speed**: is steering saturated while `|e_y|` grows? Then it entered too fast.
5. Fix the missing model or constraint. Do not add a branch for that corner.
