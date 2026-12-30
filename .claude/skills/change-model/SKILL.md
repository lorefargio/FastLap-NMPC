---
name: change-model
description: Change the MPCC formulation of min_laptime_mpc (states, inputs, constraints, cost, horizon) and regenerate the acados solver. Use when editing python_model/ or when codegen, the solver or its layout fail.
---

# Change the model

1. Edit `python_model/mpcc_model.py`. The lists `PARAMS`, `STATES`, `INPUTS`, `CONSTRAINTS` define names and order; `generate_mpcc.py` writes them to `c_generated_code/mpcc_layout.hpp`, and C++ uses those names (`mpcc::P_KAPPA`, `mpcc::X_V`). Never write an index by hand.
2. Fill new parameters in `MpcController::stageParameters`, new weights and prices in `AcadosMpcSolver::setWeights`. Numbers go in `config/mpc_params.yaml` and in `ControllerConfig` (declaration and `forEach`), never in Python.
3. `scripts/dev.sh build`, then `test`, `offline --track all`, `robust`.
4. Update `docs/THEORY.md`.

## Things that go wrong

- Constraints apply to stages 1..N: at stage 0 the state is given.
- Keep every `h` soft. A hard state bound that the initial state can violate makes the QP infeasible.
- Stage costs and prices are multiplied by the stage time, terminal ones are not.
- The integrator step bounds the fastest dynamics: with 50 ms stages, time constants under about 30 ms are unstable.
- `omp_set_num_threads(1)` must come before the solver is created.
- `solver_status` 4 means the QP failed: look at `qp_status` in `mpc_timing.csv` and at NaN in the parameters.
