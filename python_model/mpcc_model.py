"""
mpcc_model.py - symbolic model of the MPCC in Frenet coordinates.

No numeric vehicle or tuning value lives here: everything that is not a state or an
input is an online parameter, filled by the C++ controller from config/mpc_params.yaml.
"""

import casadi as ca
from acados_template import AcadosModel

# Online parameters. generate_mpcc.py writes the same list to c_generated_code/mpcc_layout.hpp,
# so C++ addresses them by name.
PARAMS = [
    # Track, first order in s around s_lin (previous solution at the same stage)
    "s_lin", "kappa", "dkappa",
    # Lateral room for the car side (left/right) at the front, middle and rear section
    "wl_f", "dwl_f", "wr_f", "dwr_f",
    "wl_m", "dwl_m", "wr_m", "dwr_m",
    "wl_r", "dwl_r", "wr_r", "dwr_r",
    # Speed limit of the stage
    "v_max", "dv_max",
    # Vehicle: axles and ends of the outline from the CG [m], accelerations per v^2 [1/m], [m/s^2]
    "lf", "lr", "front", "rear", "c_drag", "c_down", "a_roll",
    # Tyres: rear slip per lateral acceleration, understeer, yaw lag, yaw rate beyond what the steering explains
    "k_beta", "k_us", "tau", "yaw_excess",
    # Usable grip: lateral, drive, brake
    "mu_lat", "mu_drive", "mu_brake",
    # Rear axle: share of the weight and of the downforce, load moved per net acceleration (h / L),
    # share of the braking, usable grip of its tyres
    "rear_weight", "rear_down", "k_transfer", "rear_brake", "mu_rear_lat", "mu_rear_lon",
]
STATES = ["s", "e_y", "e_psi", "v", "delta", "r", "a"]
INPUTS = ["jerk", "v_delta"]
CONSTRAINTS = ["left_f", "right_f", "left_m", "right_m", "left_r", "right_r", "grip", "rear_grip", "speed"]
G = 9.81


def export_mpcc_model() -> AcadosModel:
    x = ca.vertcat(*[ca.SX.sym(n) for n in STATES])
    u = ca.vertcat(*[ca.SX.sym(n) for n in INPUTS])
    xdot = ca.SX.sym("xdot", len(STATES))
    P = {n: ca.SX.sym(n) for n in PARAMS}
    s, e_y, e_psi, v, delta, r, a = ca.vertsplit(x)
    jerk, v_delta = ca.vertsplit(u)

    ds = s - P["s_lin"]
    kappa = P["kappa"] + P["dkappa"] * ds

    # Kinematic single track with first-order yaw response. The rear tyre slip needed for the
    # lateral force turns the velocity towards the outside of the corner by k_beta * a_lat.
    L = P["lf"] + P["lr"]
    a_lat = v * r
    beta = ca.atan(P["lr"] / L * ca.tan(delta)) - P["k_beta"] * a_lat
    s_dot = v * ca.cos(e_psi + beta) / ca.fmax(0.1, 1.0 - e_y * kappa)
    f_expl = ca.vertcat(
        s_dot,
        v * ca.sin(e_psi + beta),
        r - kappa * s_dot,
        a,
        v_delta,
        (v * ca.tan(delta) / (L + P["k_us"] * v ** 2) + P["yaw_excess"] - r) / P["tau"],
        jerk,
    )

    # Lateral position of the car axis at the ends of the outline, measured from the centerline
    # at that station (the last term is the centerline bending away from its tangent).
    y_f = e_y + P["front"] * ca.sin(e_psi) - 0.5 * kappa * P["front"] ** 2
    y_r = e_y - P["rear"] * ca.sin(e_psi) - 0.5 * kappa * P["rear"] ** 2

    def sides(y, n):
        return [y - (P[f"wl_{n}"] + P[f"dwl_{n}"] * ds), -y - (P[f"wr_{n}"] + P[f"dwr_{n}"] * ds)]

    # Friction ellipse on the tyre force: a is net of drag and rolling resistance
    load = G + P["c_down"] * v ** 2
    a_tyre = a + P["c_drag"] * v ** 2 + P["a_roll"]
    mu_lon = ca.if_else(a_tyre > 0, P["mu_drive"], P["mu_brake"])
    grip = (a_tyre / (mu_lon * load)) ** 2 + (a_lat / (P["mu_lat"] * load)) ** 2

    # The same for the rear axle alone. Braking unloads it, and beyond its limit the car spins: the
    # whole-car ellipse does not see that. It drives alone and takes its share of the braking. Its share
    # of the lateral force is the steady one: given the yaw acceleration too, the optimizer unloads the
    # axle on paper by turning in faster, and the car spins.
    load_r = P["rear_weight"] * G + P["rear_down"] * P["c_down"] * v ** 2 + P["k_transfer"] * a
    a_x_r = a_tyre * ca.if_else(a_tyre > 0, 1.0, P["rear_brake"])
    a_y_r = P["rear_weight"] * a_lat
    rear_grip = ((a_x_r / P["mu_rear_lon"]) ** 2 + (a_y_r / P["mu_rear_lat"]) ** 2) / ca.fmax(load_r, 1.0) ** 2

    # Every entry must be <= 0, in the order of CONSTRAINTS
    h = ca.vertcat(*sides(y_f, "f"), *sides(e_y, "m"), *sides(y_r, "r"),
                   grip - 1.0,
                   rear_grip - 1.0,
                   v - (P["v_max"] + P["dv_max"] * ds))

    model = AcadosModel()
    model.name = "mpcc"
    model.x, model.xdot, model.u = x, xdot, u
    model.p = ca.vertcat(*[P[n] for n in PARAMS])
    model.f_expl_expr = f_expl
    model.f_impl_expr = xdot - f_expl
    model.con_h_expr = h
    model.con_h_expr_e = h
    # Stage: regularisation only. Terminal: progress on s plus the same regularisation.
    model.cost_y_expr = ca.vertcat(e_y, e_psi + beta, a, jerk, v_delta)
    model.cost_y_expr_e = ca.vertcat(s, e_y, e_psi + beta)
    return model
