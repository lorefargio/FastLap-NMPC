---
name: tune
description: Tune min_laptime_mpc for lap time or robustness, or find out why it oscillates, runs wide or is slow. Use before changing any value in config/mpc_params.yaml.
---

# Tune

1. Look at the model before the weights. `scripts/dev.sh offline --track tune --trace /workspace/test_results/x`, then `scripts/dev.sh exec .venv_mpc/bin/python3 Min_laptime_MPC/scripts/identify_model.py /workspace/test_results/x`. If the identified values differ from the YAML, correct those first.
2. Look at `slack_corridor`, `slack_grip`, `slack_speed` and `friction_util_pct` in the telemetry: which constraint is active where the time or the cone is lost?
3. Search, always with a low-grip scenario:
   `scripts/dev.sh tune --scenario "" "--grip 0.85" --iters 40 --vary mu_lat=0.8:1.1 safety_margin=0.15:0.35`
4. Do not copy the optimum if it sits on the edge of the range or has no reserve. Round towards the safe side.
5. `scripts/dev.sh robust`: 0 cones everywhere except, at most, in `all adverse`. Then PACSim.

The search uses the tuning tracks only. If a control track fails, find the cause; do not add it to the search.
Meaning of each parameter: `docs/PARAMETERS.md`.
