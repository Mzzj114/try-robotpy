# Arm Control: Levels 3-5 (Task Space, Optimization, Learning)

Background notes on the modern control strategies that sit above Level 2 in
[`arm-control.md`](arm-control.md). None of these are planned for this robot;
they are here so the vocabulary in papers and modern robot stacks is readable.

Math uses LaTeX and renders in the VSCode markdown preview (`Ctrl+Shift+V`).

---

## 0. Scope and where these fit

| Level | Strategy | Status on this robot |
|---|---|---|
| 0 | Plain PID | superseded |
| 1 | Feedforward + feedback | **the plan** |
| 2 | Computed torque | optional, cheap follow-on |
| 3 | Task-space control | not planned |
| 4 | QP / MPC | not planned |
| 5 | Learned policies | not planned |

The ladder is cumulative in *model*, not in *code*: 3 changes the coordinate
system you control in, 4 changes how the control decision is made, 5 changes
who makes it. All of them still assume a joint-level servo (Level 1 or 2)
underneath.

---

## 1. Notation added by this document

| Symbol | Units | Meaning |
|---|---|---|
| $x$ | m | Tip position, $[x_e, y_e]$ (end-effector) |
| $x_d$ | m | Desired tip position |
| $\dot{x}$ | m/s | Tip velocity |
| $f(q)$ | m | Forward kinematics, joint space to task space |
| $J(q)$ | m | Jacobian, $\partial f / \partial q$, $2\times2$ here |
| $J_c$ | m | Contact Jacobian (Level 4) |
| $F$ | N | Task-space force at the tip |
| $K_{p,x}$ | N/m | Task-space stiffness |
| $K_{d,x}$ | N$\cdot$s/m | Task-space damping |
| $\lambda$ | various | Damping factor (DLS) or regularization weight |
| $\mu(q)$ | -- | Manipulability, $\sqrt{\det(JJ^T)}$ |
| $J^{\#}$ | -- | Moore-Penrose pseudo-inverse of $J$ |
| $N$ | -- | Nullspace projector, $I - J^{\#}J$ |
| $H,\ g$ | -- | QP cost matrix and cost vector |
| $A,\ b$ | -- | QP constraint matrix and bound |
| $f_c$ | N | Contact force vector |
| $f_n,\ f_t$ | N | Normal and tangential contact force |
| $\mu_f$ | -- | Friction coefficient |
| $S$ | -- | Selection matrix, maps actuator torque to joints |
| $a_i^{\text{des}}$ | m/s$^2$ | Desired task acceleration for task $i$ |
| $w_i$ | -- | Weight on task $i$ in a soft-priority QP |
| $N_h$ | -- | MPC horizon length in steps |
| $Q,\ R,\ Q_f$ | -- | MPC state, input, and terminal cost matrices |
| $u_k$ | -- | MPC control input at step $k$ |
| $\pi_\theta$ | -- | Policy with parameters $\theta$ |
| $\gamma$ | -- | RL discount factor |
| $r_t$ | -- | RL reward at time $t$ |

---

## 2. Level 3 -- Task-space (operational-space) control

### 2.1 The idea

Level 2 controls $q$. Level 3 controls $x$ -- the position of the tip -- and
lets the joints sort themselves out. This is what a driver actually wants:
"put the end of the arm there," not "put the shoulder at $37^\circ$."

### 2.2 Forward kinematics and the Jacobian

$$
x = f(q) =
\begin{bmatrix}
L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2) \\
L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)
\end{bmatrix}
$$

Differentiate with respect to time. By the chain rule, $\dot{x} = J(q)\dot{q}$
with

$$
J(q) =
\begin{bmatrix}
-L_1\sin\theta_1 - L_2\sin(\theta_1+\theta_2) & -L_2\sin(\theta_1+\theta_2) \\[4pt]
\phantom{-}L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2) & \phantom{-}L_2\cos(\theta_1+\theta_2)
\end{bmatrix}
$$

$J$ maps joint velocity to tip velocity. It is configuration-dependent: the
same joint speed produces a different tip speed depending on the pose.

### 2.3 Statics: where $J^T$ comes from

Work is force times displacement, and power is force times velocity. If the
joints and the tip are the same physical system, the power flowing in at the
joints must equal the power flowing out at the tip, for **any** joint velocity:

$$
\tau^T \dot{q} = F^T \dot{x} = F^T J \dot{q}
\quad \text{for all } \dot{q}
$$

Since that holds for every $\dot{q}$, the coefficients must match:

$$
\tau = J^T F
$$

That single line is the heart of Level 3: choose the force you want at the
tip, push it through $J^T$, and the joints produce exactly the torque that
realizes it. No inverse kinematics required.

### 2.4 Two implementations

| | IK then joint loop | Operational-space control |
|---|---|---|
| Structure | $x_d \to q_d$ via IK, then Level 1/2 | $F$ from tip error, then $\tau = J^T F + G$ |
| Reuses existing code | yes, entirely | no, new torque path |
| Branch handling | must pick elbow-up/down and hold it | implicit, smooth |
| Singularities | IK fails or jumps | handled by damping |
| Stiffness/compliance | indirect | natural: $K$ is a spring at the tip |

The operational-space controller is

$$
F = K_{p,x}(x_d - x) + K_{d,x}(\dot{x}_d - \dot{x}),
\qquad
\tau = J^T F + G(q)
$$

Notice the shape: it is a PD controller, but in metres and newtons instead of
radians and volts, and $J^T$ converts the result into joint torque.

### 2.5 Analytic inverse kinematics (for the IK route)

For two links in a plane, the law of cosines gives the elbow angle directly:

$$
\cos\theta_2 = \frac{x_e^2 + y_e^2 - L_1^2 - L_2^2}{2 L_1 L_2}
$$

$$
\theta_2 = \pm\arccos\!\left(\cos\theta_2\right)
\qquad\text{(the two branches: elbow up / elbow down)}
$$

$$
\theta_1 = \operatorname{atan2}(y_e, x_e)
         - \operatorname{atan2}\!\left(L_2\sin\theta_2,\ L_1 + L_2\cos\theta_2\right)
$$

If $|\cos\theta_2| > 1$ the target is out of reach and must be clamped. The
$\pm$ choice is the branch, and it must not change mid-motion or the arm
teleports to the mirror solution.

### 2.6 Singularities

The determinant of the Jacobian collapses:

$$
\det J(q) = L_1 L_2 \sin\theta_2
$$

So the arm is singular when $\theta_2 = 0$ (fully extended) or
$\theta_2 = \pi$ (folded back on itself). At those poses the tip cannot move
radially, and $\dot{q} = J^{-1}\dot{x}$ demands infinite joint speed.

The standard fix is **damped least squares**:

$$
\dot{q} = J^T\left(JJ^T + \lambda^2 I\right)^{-1}\dot{x}
$$

$\lambda$ trades a little tracking accuracy for bounded joint speed near the
singularity. Every production arm has some version of this.

### 2.7 Manipulability

A scalar summary of "how easily can the tip move in all directions":

$$
\mu(q) = \sqrt{\det\!\left(JJ^T\right)}
$$

It goes to zero exactly at the singularities. Plotting $\mu$ over the joint
range is the standard way to find the bad regions of a workspace before the
driver does.

### 2.8 Impedance and admittance

Same equation, different intent. Instead of "go to this point," you command a
**virtual spring-damper at the tip**:

$$
\tau = J^T\left[K_{p,x}(x_d - x) + K_{d,x}(\dot{x}_d - \dot{x})\right] + G(q)
$$

- **Impedance control**: command motion, get force. Stiff $K$ = rigid, small
  $K$ = compliant. The arm yields when it touches something.
- **Admittance control**: measure force, command motion. Needs a force sensor.
  Used when the robot is stiff and the environment is soft.

This is how humanoids shake hands without breaking fingers. On a robot with
no force sensing, impedance becomes **open-loop stiffness**: the controller
cannot distinguish contact from a stalled motor or a broken chain.

### 2.9 Redundancy

A 2-DOF arm doing a 2-D task has exactly as many joints as constraints, so the
solution is unique (up to the branch). Humanoid arms have 7 DOF for a 6-DOF
hand pose, leaving one **redundant** DOF. That extra freedom is spent in the
**nullspace** -- typically to keep the elbow away from the body, avoid joint
limits, or minimize torque:

$$
\dot{q} = J^{\#}\dot{x} + \underbrace{\left(I - J^{\#}J\right)}_{\text{nullspace projector}}\dot{q}_0
$$

The second term moves the arm without moving the tip. With 2 DOF there is no
nullspace to use, which is one reason the humanoid machinery feels heavy
relative to this arm.

### 2.10 Why it does not fit this robot

- $J(q)$ uses the true joint angles. The elbow encoder sits at the base of the
  chain and reports link 2's absolute angle with respect to the robot base, so
  software subtracts the shoulder angle; it still measures the motor side, so
  backlash puts the real tip somewhere else and no task-space math can recover
  it.
- No force or torque sensing, so impedance is blind.
- The driver interface would have to change from "angle presets" to a
  tip-velocity stick, which is more to tune and to explain.

---

## 3. Level 4 -- Optimization: QP and MPC

### 3.1 The idea

Stop hand-designing the control law. At every tick, state the goal as a cost,
state the physical limits as constraints, and *solve* for the best control.

### 3.2 What a quadratic program is

A QP is least squares with limits:

$$
\min_{z}\ \tfrac{1}{2} z^T H z + g^T z
\qquad \text{subject to}\qquad
A z \le b
$$

The cost is a bowl. Without constraints the answer is
$z = -H^{-1}g$. Constraints only change the answer when the unconstrained
optimum lies **outside** the allowed region -- which is exactly the interesting
case in robotics: at a torque limit, at a joint stop, at the edge of a friction
cone.

### 3.3 Whole-body control as a QP

A whole-body controller solves for joint accelerations and contact forces
together, with the dynamics as a hard constraint:

$$
\min_{\ddot{q},\,f_c}\ \sum_i w_i \left\lVert J_i\ddot{q} + \dot{J}_i\dot{q} - a_i^{\text{des}} \right\rVert^2
+ \lambda\left\lVert \ddot{q} \right\rVert^2
$$

subject to

$$
M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) = S^T\tau + J_c^T f_c
\qquad\text{(equations of motion)}
$$

$$
\tau_{\min} \le \tau \le \tau_{\max}
\qquad\text{(motor limits)}
$$

$$
\left| f_t \right| \le \mu_f f_n,\quad f_n \ge 0
\qquad\text{(no foot slip: friction cone)}
$$

$$
q_{\min} \le q \le q_{\max}
\qquad\text{(joint stops)}
$$

Each $i$ is a **task**: hand pose, centre of mass, torso orientation, posture.
The solver finds one torque vector that does all of them as well as possible
without violating physics.

### 3.4 Task hierarchy

Not all tasks are equal. Safety must never be traded for hand accuracy. Two
ways to express that:

- **Strict hierarchy**: solve the top task, project the next into its
  nullspace, repeat. Lower tasks cannot disturb higher ones at all.
- **Soft hierarchy with slack**: one QP, with slack variables on the
  low-priority tasks so they are *allowed* to fail, and a large weight
  discouraging it. Easier to solve, slightly weaker guarantees.

### 3.5 Model predictive control

MPC is the same optimization unrolled over a horizon:

$$
\min_{u_0,\dots,u_{N_h-1}}\
\sum_{k=0}^{N_h-1}\left(\left\lVert x_k - x_k^{\text{ref}} \right\rVert_Q^2
+ \left\lVert u_k \right\rVert_R^2\right)
+ \left\lVert x_{N_h} - x_{N_h}^{\text{ref}} \right\rVert_{Q_f}^2
$$

subject to

$$
x_{k+1} = f(x_k, u_k)
\qquad\text{(the model predicts the future)}
$$

plus the same limits at every step. Solve it, apply **only the first control**,
then re-solve on the next tick. That is the *receding horizon*: the plan is
always one step long in practice, but it is computed with the future in view.

The payoff is **anticipation**. A model-based controller knows it must start
decelerating before the target, and it can plan foot placement a second ahead.
A PD loop can only react.

### 3.6 Typical rates on a humanoid

| Layer | Rate | Job |
|---|---|---|
| Motor current loop | 10-20 kHz | torque tracking in the drive |
| Whole-body control QP | 200-1000 Hz | resolve tasks into torques |
| MPC | 50-100 Hz | contacts, centre of mass, anticipation |
| Planner / perception | 1-10 Hz | where to go |

Each layer talks to the one below it through a slowly-varying reference, which
is what keeps the whole stack stable.

### 3.7 The trapezoid profile is a tiny MPC

A `TrapezoidProfile` is the time-optimal solution for a 1-D double integrator
under velocity and acceleration limits. If you wrote it as an optimization:

$$
\min_{u}\ \sum_k \Delta t
\quad\text{subject to}\quad
\dot{v} = u,\ |u| \le a_{\max},\ |v| \le v_{\max},\ \text{start and end states}
$$

That is an MPC with a trivial model and a time cost. You already run an
optimizer; it just has a closed-form answer. This is a good way to feel what
Level 4 buys: a closed form exists for a double integrator and stops existing
as soon as the dynamics and constraints get interesting.

### 3.8 Why it is overkill here

- No contacts and no floating base, so the friction cone and the contact
  Jacobian vanish from the QP.
- Two joints, two task dimensions: no redundancy, so no nullspace projection.
- Torque limits are a box constraint on two variables. The QP collapses to
  "clip the torque," which is a `min`/`max`.
- MPC buys anticipation, and the trapezoid profile already provides it for a
  mechanism this simple.

---

## 4. Level 5 -- Learned control

### 4.1 The idea

Stop writing the decision rule. Fit it from data -- either by trial and error
in simulation, or by imitating a human.

### 4.2 Reinforcement learning

The setup is a Markov decision process: a state $s$, an action $a$, a reward
$r$, and a transition model. A policy $\pi_\theta$ is trained to maximize
discounted return:

$$
\max_{\theta}\ \mathbb{E}_{\tau \sim \pi_\theta}
\left[\sum_{t=0}^{\infty} \gamma^t r_t\right]
$$

The reward is where the engineering lives, because that is where the desired
behavior is written down:

$$
r_t = v_{\text{forward}} - 0.1\left\lVert \tau \right\rVert^2
      - 10\left\lVert \text{body tilt} \right\rVert^2
      - 50\cdot\mathbb{1}\{\text{fell}\}
$$

Typical algorithms: PPO for locomotion (on-policy, stable, parallelizable),
SAC for manipulation (off-policy, sample-efficient).

### 4.3 Why simulation is enough

The policy is trained entirely in a simulator, then transferred to hardware.
That works because of **domain randomization**: every episode samples different
masses, friction coefficients, motor strengths, sensor noise, and control
latency. A policy that only works for one exact parameter set fails; a policy
trained across the distribution learns to be robust.

Modern training runs thousands of robots in parallel (Isaac Gym, MuJoCo MJX),
which is what turned RL locomotion from a research curiosity into something
that ships.

### 4.4 Imitation learning

Instead of a reward, collect demonstrations and fit the policy by supervised
learning:

- **Behavior cloning**: predict the demonstrated action from the observed
  state. Simple, but drifts when the policy visits states the demos never
  covered.
- **ACT / diffusion policies**: predict short action *sequences*, which is
  more stable than one action at a time and handles multimodal behavior
  (there may be several right ways to grasp a cup).

Manipulation leans on imitation because "put the cup in the drawer" is easy to
demonstrate and miserable to write as a reward.

### 4.5 The part people miss: the classical loop stays

A learned policy almost never replaces the joint servo. The usual stack is:

```
learned policy (30-50 Hz)  ->  joint position or torque targets
        ->  classical PD / impedance loop (500-1000 Hz)
        ->  motor currents
        ->  classical safety layer: limits, rate limits, e-stop
```

RL changed the **reference generator**, not the servo. The Level 1 and Level 2
material in the other document is still underneath every learned policy you
will read about.

### 4.6 What learning cannot do

- **No guarantees.** There is no proof of stability or of constraint
  satisfaction. That is why a classical safety layer stays wrapped around it.
- **No interpretability.** When it fails, you have a weight file, not a
  reason.
- **Sim-to-real gap.** Unmodeled effects (compliance, backlash, thermal
  drift) show up as a policy that worked perfectly in simulation and limps on
  the robot.
- **Data or compute cost.** Either a simulator farm or a few hundred human
  demonstrations.

### 4.7 Why it is wrong for this robot

- No GPU on the roboRIO, and a 50 Hz Python loop.
- One robot, no simulator farm, no demonstration dataset.
- The task -- reach preset joint angles -- has a closed-form answer. A table
  of angles beats a neural network at every metric that matters here.

---

## 5. Levels 2-5 compared

| | Level 2 | Level 3 | Level 4 | Level 5 |
|---|---|---|---|---|
| What it controls | joint torque | tip force | torques + contacts | learned action |
| Model required | full rigid-body dynamics | dynamics + kinematics | dynamics + constraints | none explicit |
| Handles constraints | no (saturate after) | no | yes, by construction | no (safety layer does) |
| Anticipation | no | no | yes (MPC) | learned, implicit |
| Guarantees | linear closed loop | local stability | constraint satisfaction | none |
| Data needed | none | none | none | large |
| Compute | trivial | trivial | QP solver, 100s of Hz | GPU offline, CPU inference |
| Fits this robot | yes, optional | no | no | no |

**The compression:** Level 3 is a coordinate change, Level 4 is a constraint
solver, Level 5 is a function approximator. Each one replaces a piece of
hand-written logic with a general tool, and each one needs the level below it
to actually move a motor.

---

## 6. References

- Khatib, *Inertial Properties in Robotic Manipulation: An Object-Level
  Framework* (operational-space control).
- Lynch & Park, *Modern Robotics*, chapters 5 (Jacobians), 8 (dynamics),
  11 (control).
- Boyd & Vandenberghe, *Convex Optimization*, chapter 4 (QP duality and
  constraint interpretation).
- Siciliano & Khatib, *Springer Handbook of Robotics*, chapters on
  whole-body control and MPC.
- Hwangbo et al., *Learning Agile and Dynamic Motor Skills for Legged Robots*
  (sim-to-real with domain randomization).
- Zhao et al., *Learning Fine-Grained Bimanual Manipulation with Low-Cost
  Hardware* (ACT).
- Chi et al., *Diffusion Policy*.
