# Parameters

All of them live in [`config/mpc_params.yaml`](../config/mpc_params.yaml), with unit and meaning next to each value. This page says how to choose them; it does not repeat the values.

`mpc_horizon` and `mpc_dt` shape the generated solver: run `scripts/dev.sh build` after changing them. Everything else is read when the node starts.

## Measured, not tuned

| Parameters | Where they come from |
|---|---|
| Vehicle, outline, steering ratio | The car, or PACSim's `vehicleModel.yaml` |
| `steering_delay`, `torque_delay` | Time from command to first response, on a step |
| `yaw_time_constant`, `slip_per_lat_accel`, `understeer_gradient` | `scripts/identify_model.py` on a driving log |
| `max_steering_angle`, `max_steering_rate` | The actuator |

If the car oscillates or runs wide, look here first. No weight makes up for a wrong model: with the slip and the yaw lag missing, the best weights found still hit 17 cones.

Motors and hydraulic brake have their own file, `../min_laptime_actuators/config/actuators.yaml`, read by the allocator, by the controller and by the simulators. **None of those values has been measured yet.** What matters is that `brake_delay` and `brake_lag` are true, not that they are small: see [Roadmap](ROADMAP.md).

## Choices: speed against safety

| Parameter | Raise it to | It costs |
|---|---|---|
| `mu_lat` | Corner faster | Robustness: closer to the peak of the tyres, where the model stops being valid |
| `mu_drive`, `mu_brake` | Accelerate or brake harder, also while cornering | On the real car, wheel spin and locking. PACSim does not show either |
| `max_accel`, `min_accel` | The same, on straights | The same |
| `safety_margin` | Stay further from the cones | A little time |
| `exploration_grip`, `exploration_speed` | Faster first lap | Reserve while the track is still being discovered. How far the sensors see matters more |
| `terminal_decel` | Brake later for what is beyond the horizon | Too high: the car reaches a corner it cannot take |

`config/velocity_curvature_limits.csv` holds the skidpad speeds measured on PACSim that the first `mu_lat` came from. The controller does not read it.

## Weights

`w_progress` is the unit of measure: only ratios matter, so leave it at 1.

- `w_steering_rate`, `w_jerk`, `w_heading`: smoothness. Too low, nervous commands; too high, late turn-in.
- `w_lateral`: pull towards the centerline. Nearly zero, or it fights the racing line.
- `w_corridor`, `w_grip`, `w_speed`: price of violating a constraint. They must exceed what the violation earns in progress; beyond that they change little. `slack_*` in the telemetry shows the violations accepted.

## Procedure

```bash
scripts/dev.sh offline --track tune --set mu_lat=1.0,safety_margin=0.2     # one trial, seconds
scripts/dev.sh tune --scenario "" "--grip 0.85" --vary mu_lat=0.8:1.1 safety_margin=0.15:0.35 --iters 40
scripts/dev.sh robust --set mu_lat=1.0                                     # 10 tracks x 7 plants
scripts/dev.sh battery my_label                                            # PACSim, the referee
```

Always tune with the low-grip scenario too: on the nominal plant alone, the fastest set is the one with no reserve.
