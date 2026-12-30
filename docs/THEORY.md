# Formulation of the controller

A Model Predictive Contouring Controller (MPCC): over a finite horizon it maximizes the distance travelled along the track, subject to what the car and the cones allow. There is no reference speed and no reference line. The source is [`python_model/mpcc_model.py`](../python_model/mpcc_model.py); the values are in [`config/mpc_params.yaml`](../config/mpc_params.yaml).

## 1. Coordinates and model

$s$ is the arc length along the centerline, $e_y$ the lateral offset (positive to the left), $e_\psi$ the heading of the car axis with respect to the centerline, $\kappa(s)$ its curvature.

States $x = [s, e_y, e_\psi, v, \delta, r, a]$, inputs $u = [j, \dot\delta]$ (longitudinal jerk, steering rate).

$$
\begin{aligned}
\dot s &= \frac{v\cos(e_\psi+\beta)}{1-e_y\,\kappa(s)} &
\dot e_y &= v\sin(e_\psi+\beta) &
\dot e_\psi &= r-\kappa(s)\,\dot s \\
\dot v &= a & \dot a &= j & \dot\delta &= u_2 \\
\dot r &= \frac{1}{\tau}\left(\frac{v\tan\delta}{L+K_{us}v^2}+\Delta r-r\right) &
\beta &= \arctan\!\left(\tfrac{l_r}{L}\tan\delta\right)-k_\beta\,v r
\end{aligned}
$$

It is a kinematic single track with three corrections, each one number that can be read off a driving log (`scripts/identify_model.py`):

- $k_\beta$: the rear tyres need a slip angle to produce lateral force, which turns the velocity outwards;
- $K_{us}$: understeer, the yaw rate lost with speed;
- $\tau$: the yaw rate follows the steering with a lag.

They hold in the linear range of the tyres. Close to the peak of the tyre curve the real car slides more than the model says: this is why the usable grip below stays well under the peak.

**Yaw that the steering does not explain.** When the rear axle slides, the car turns more than its steering asks: on a slippery track the lateral acceleration was 13.5 m/s² where the steering alone gives 9. Without $\Delta r$ the prediction forgets the difference within $\tau$, so it sees no violated grip limit and goes on until the car spins. $\Delta r$ is the measured yaw rate minus the one that the commands already sent should have given, through a first-order filter (`yaw_excess_filter`); along the horizon it fades as $e^{-t/T}$ (`yaw_excess_hold`). Only an excess counts: with less yaw than expected the front axle is sliding, and more steering would not help it.

Acceleration is a state driven by jerk, rather than an input followed by a first-order lag: the command stays continuous and one bound covers the rate of both throttle and brake. The remaining delay of the motors is handled in section 5.

## 2. Track along the horizon

$\kappa(s)$ and the corridor are functions of $s$, and $s$ is a state. At every stage they are replaced by their first-order expansion around the position $\bar s_k$ that the previous solution, moved forward by one control period, gives to that stage:

$$\kappa_k(s)=\kappa(\bar s_k)+\kappa'(\bar s_k)\,(s-\bar s_k)$$

so the optimizer knows that braking makes it reach a corner later. Sampling at constant speed, as the previous version did, was off by up to 6 m at the end of the horizon.

**A track that grows.** On the first lap only the cones seen so far are known, and the planner sends a new centerline several times per second. The previous solution is then moved to it through Cartesian coordinates, stage by stage, so the solver starts from the same trajectory and the command does not jump. If a stage does not fit the new line (more than 2 m of difference), the solution is dropped and the solver restarts.

## 3. Constraints

All of them hold on stages $1..N$, the last one included, and all are soft (linear plus quadratic price), so a solution exists from any state. Stage 0 is the measured state: nothing can be decided there.

**Corridor.** The outline of the car is checked at three sections, front end ($l=l_F$), centre of gravity ($l=0$) and rear end ($l=-l_R$):

$$-w_R(s+l)+m\;\le\;e_y+l\sin e_\psi-\tfrac12\kappa\,l^2\;\le\;w_L(s+l)-m,\qquad m=\text{half width}+\text{cone radius}+\text{margin}$$

The last term is the centerline bending away from its tangent: in a corner the nose swings outwards. The widths are measured from the cones, perpendicular to the centerline. Before use, each takes the minimum over half the largest distance between two stages; otherwise a single cone that sticks into the track can fall between them.

**Friction ellipse.** On the tyre force, so including drag and rolling resistance, and with the downforce:

$$\left(\frac{a+c_d v^2+a_r}{\mu_x\,(g+c_l v^2)}\right)^2+\left(\frac{v r}{\mu_y\,(g+c_l v^2)}\right)^2\le1,\qquad \mu_x=\begin{cases}\mu_{drive}&\text{traction}\\ \mu_{brake}&\text{braking}\end{cases}$$

Traction is lower because only the rear wheels are driven. PACSim has no longitudinal limit; the ellipse imposes one anyway.

**Friction ellipse of the rear axle.** The whole car can be inside its ellipse while the rear axle is not, because braking takes load away from it. Per unit of mass, with $h$ the height of the centre of gravity and $\gamma$ the front share of the downforce:

$$n_r=\frac{l_f}{L}g+(1-\gamma)c_l v^2+\frac{h}{L}a,\qquad \left(\frac{\eta\,(a+c_d v^2+a_r)}{\mu_{r,x}\,n_r}\right)^2+\left(\frac{l_f}{L}\,\frac{v r}{\mu_{r,y}\,n_r}\right)^2\le1,\qquad \eta=\begin{cases}1&\text{traction}\\0.4&\text{braking}\end{cases}$$

It works only together with $\Delta r$ above. The lateral force leaves out the yaw acceleration on purpose: with it the optimizer unloads the axle on paper by turning in faster, and the car spins more often.

**End of the horizon.** The optimizer does not see the corner after its last stage and would arrive there too fast. $v_N\le v_{safe}(s_N)$ prevents it: $v_{safe}$ is the speed at which the centerline can be followed on the grip limit, lowered backwards along the whole track so that braking at `terminal_decel` is always enough. On an open track it is zero at the last known point: the car can always stop within what it has seen. Until the lap is closed the grip is multiplied by `exploration_grip` and the speed limited to `exploration_speed`. If the car does get close to the end it brakes while still steering along the path (`HOLD`) and goes on when the track grows; after `track_end_timeout` at standstill the stop is final.

**Bounds** on $\delta$, $\dot\delta$, $a$, $j$.

## 4. Cost

$$\min\; -q_s\,s_N+\int\left(q_y e_y^2+q_\psi(e_\psi+\beta)^2+q_a a^2+q_j j^2+q_\delta\dot\delta^2\right)dt+\text{price of violations}$$

The first term is the objective. The others only choose among nearly equivalent solutions and keep the QP well conditioned. The progress term is written as a least-squares residual against a point 1 km ahead: same gradient, negligible curvature, and the Gauss-Newton Hessian stays convex.

## 5. From measurement to command

1. The pose is propagated with the commands already sent up to the moment when the new steering command will act (`steering_delay`). The solver therefore starts from the state it can influence.
2. The previous solution is shifted by one control period and becomes the linearization point.
3. One SQP-RTI iteration (Gauss-Newton Hessian, 4th order Runge-Kutta, partial condensing, HPIPM). After a start or a solver failure, ten.
4. The input holds for one control period (10 ms), not for one stage (50 ms): $\delta_{cmd}=\delta_{prev}+\dot\delta\,\Delta t_{ctrl}$, and the same for the acceleration.
5. Acceleration to torque: $T=m\,(a+c_d v^2+a_r)\,r_w/i$, on the rear wheels in traction, 60/40 front/rear in braking.

**Motors and brake** (`actuators: true`). Instead of torques the controller sends the force it has planned for the next 0.3 s and more; `min_laptime_actuators` divides it. Of a braking force $F$, with $b$ the front share of the hydraulic brake alone:

$$F_{hyd}=\frac{0.6}{b}F,\qquad F_{regen}=\left(1-\frac{0.6}{b}\right)F$$

so the front axle takes 60% of the whole. The hydraulic brake answers after a dead time and a first-order lag: it is given the force planned for the moment it will have responded. The controller keeps a twin of the allocator and of that response, so the state it starts from (step 1) includes the braking still on its way. A known delay then costs almost nothing, 0.3 s over ten tracks for 250 ms + 100 ms; the same delay unknown costs 7 s, and cones when the grip is low.

If the brake gives less than asked, the allocator compares impulses, asked and measured, and asks for more; an impulse does not depend on the delay. Only a brake far weaker than that is declared failed, and the car stops.

The plan is applied as soon as the motors can respond, about 30 ms ahead of the steering it was computed with. That lead covers part of what the model misses: without it the all-adverse case hits a third more cones.

**Stops.** Two kinds, both with `emergency_decel`:

- *Along the track*, while the solver keeps steering: the state is older than `state_timeout`, the end of the known track is too close, or a stop was requested. Without a fresh state the car steers by the pose the model predicts from the commands already sent. If the state comes back within `state_lost_timeout`, or the track grows, it drives on; otherwise the stop is final.
- *With the steering held*, when there is nothing to steer by: the solver keeps failing, the car is outside the track limits, the state is not finite, or an open track has ended.

**Without cones.** The SLAM then goes on with the IMU alone and its pose drifts from the cones: in PACSim up to 0.14 m after 0.5 s, 0.25 m after 1 s, 0.6 m after 2 s, against a margin of 0.25 m. Beyond `cones_timeout` without seeing two known cones, the speed allowed falls by `emergency_decel` per second. It is a limit inside the optimization, so the car brakes on the grip that the corner leaves. When the cones are back it speeds up again. This reduces the drift, it does not remove it.

**Starting again.** At rest the previous solution stands still and the last command is a braking one. Both are dropped, or every new solution would plan to wait a little longer.

The pose predicted without any state drifts too, so a stop from high speed without any pose can still touch cones: only an independent measurement (IMU, wheels) removes that.
