# Arm Control: Levels, and the Difference Between Level 1 and Level 2

Reference notes for the double-stage (two-link) arm.

Math uses LaTeX so it renders in the VSCode markdown preview
(`Ctrl+Shift+V`). The plain TUI shows the raw source instead.

---

## 0. Why this document

The arm has two independently driven joints:

- **Shoulder** -- pivots the whole arm at the base.
- **Elbow** -- pivots the upper link at the top of the lower link.

That makes it a **2-DOF serial manipulator**. The two joints are dynamically
coupled: each one's torque equation contains the other one's angle and
velocity. The purpose of this document is to lay out the "control ladder" --
the standard progression of control strategies from simple to model-based --
and to show exactly where Level 1 and Level 2 differ.

---

## 1. Conventions

All quantities are SI unless noted.

**Angle convention** (used throughout; a different convention changes signs
and swaps $\cos$ for $\sin$, so keep it consistent):

$$
\theta_1 = \text{shoulder angle, measured from horizontal, CCW positive}
$$

- $\theta_1 = 0$: lower link pointing horizontally forward.
- $\theta_1 = \pi/2$: lower link pointing straight up.

$$
\theta_2 = \text{elbow angle, measured relative to link 1, CCW positive}
$$

- $\theta_2 = 0$: upper link collinear with the lower link (arm straight).
- $\theta_2 = \pi/2$: upper link bent $90^\circ$ CCW from the lower link.

**Sensor convention.** Each joint uses the Spark MAX relative encoder on the
first motor of its stage group. Both motor-to-joint gearboxes are $1/60$, so
one motor turn is $1/60$ of a joint turn:

$$
\Delta q = \frac{2\pi}{60}\,\Delta\text{motor turns}
$$

Before startup the arm is assumed to be placed at its home pose,
$\theta_1 = \pi/2$ (first stage pointing up) and $\theta_2 = \pi$ (second
stage folded back down along the first). Initialization seeds both relative
encoders to those joint angles; from then on the encoders report continuous,
unwrapped joint positions and velocities directly in radians and radians per
second. The rest of this document uses $\theta_2$, the relative elbow joint
coordinate, because that is what the rigid-body model and joint-space control
require.

**Naming collision note.** Robotics literature uses $g(q)$ for the gravity
torque vector *and* $g$ for gravitational acceleration. This document uses:

$$
g_0 = \text{gravitational acceleration} = 9.81\ \mathrm{m/s^2}
\qquad
G(q) = \text{gravity torque vector}\ \mathrm{[N \cdot m]}
$$

---

## 2. The plant

### 2.1 Two ways to describe the arm

| Space | Coordinates | What it is |
|---|---|---|
| Joint space | $q = [\theta_1,\ \theta_2]$ | Joint coordinates measured directly by the two stage relative encoders |
| Task space | $x = [x_{\text{tip}},\ y_{\text{tip}}]$ | Where the end of the arm is |

Forward kinematics maps joint space to task space:

$$
\begin{aligned}
x_{\text{tip}} &= L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2) \\
y_{\text{tip}} &= L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)
\end{aligned}
$$

2 DOF means 2 constraints, so a target tip position generally has **two**
joint-space solutions (elbow up / elbow down) plus a reachable-region limit.
Any inverse-kinematics layer has to choose a branch and reject unreachable
targets.

### 2.2 Equation of motion

The rigid-body dynamics of the arm, in joint space:

$$
\tau = M(q)\,\ddot{q} + C(q,\dot{q})\,\dot{q} + G(q) + \tau_f
$$

Read it as four separate physical effects adding up:

| Term | Physical meaning |
|---|---|
| $M(q)\,\ddot{q}$ | torque needed to accelerate the links' inertia |
| $C(q,\dot{q})\,\dot{q}$ | torque from Coriolis and centrifugal effects |
| $G(q)$ | torque needed to hold the links against gravity |
| $\tau_f$ | friction: static breakaway, viscous, gearbox and chain losses |

### 2.3 Symbol table

| Symbol | Units | Meaning |
|---|---|---|
| $q$ | rad | Joint position vector $[\theta_1, \theta_2]$ |
| $\theta_1$ | rad | Shoulder angle from horizontal, CCW positive |
| $\theta_2$ | rad | Elbow angle relative to link 1, CCW positive |
| $\phi_2$ | rad | Absolute angle of link 2 with respect to the robot base, $\phi_2 = \theta_1 + \theta_2$ |
| $\dot{q}$ | rad/s | Joint velocity vector $[\dot{\theta}_1, \dot{\theta}_2]$ |
| $\dot{\theta}_1$ | rad/s | Shoulder angular velocity |
| $\dot{\theta}_2$ | rad/s | Elbow angular velocity (relative to link 1) |
| $\ddot{q}$ | rad/s$^2$ | Joint acceleration vector |
| $\tau$ | N$\cdot$m | Joint torque vector $[\tau_1, \tau_2]$ |
| $\tau_1$ | N$\cdot$m | Shoulder joint torque |
| $\tau_2$ | N$\cdot$m | Elbow joint torque |
| $\tau_f$ | N$\cdot$m | Friction torque vector |
| $M(q)$ | kg$\cdot$m$^2$ | $2\times2$ joint-space inertia (mass) matrix |
| $M_{11},\,M_{12},\,M_{21},\,M_{22}$ | kg$\cdot$m$^2$ | Entries of $M(q)$; $M_{12}=M_{21}$ (symmetric) |
| $C(q,\dot{q})$ | -- | $2\times2$ Coriolis/centrifugal matrix |
| $C(q,\dot{q})\,\dot{q}$ | N$\cdot$m | Velocity-product torque vector |
| $G(q)$ | N$\cdot$m | Gravity torque vector $[G_1, G_2]$ |
| $G_1$ | N$\cdot$m | Gravity torque at the shoulder |
| $G_2$ | N$\cdot$m | Gravity torque at the elbow |
| $m_1$ | kg | Mass of link 1 (lower link) |
| $m_2$ | kg | Mass of link 2 (upper link) |
| $L_1$ | m | Length of link 1, shoulder pivot to elbow pivot |
| $L_2$ | m | Length of link 2, elbow pivot to tip |
| $c_1$ | m | Distance from shoulder pivot to link 1 centre of mass |
| $c_2$ | m | Distance from elbow pivot to link 2 centre of mass |
| $I_1$ | kg$\cdot$m$^2$ | Link 1 inertia about its own centre of mass |
| $I_2$ | kg$\cdot$m$^2$ | Link 2 inertia about its own centre of mass |
| $g_0$ | m/s$^2$ | Gravitational acceleration, $9.81$ |
| $h$ | kg$\cdot$m$^2$ | Coriolis coupling coefficient, $m_2 L_1 c_2 \sin\theta_2$ |
| $V$ | V | Voltage applied to a motor |
| $k_S$ | V | Static-friction feedforward gain |
| $k_V$ | V$\cdot$s/rad | Velocity feedforward gain |
| $k_A$ | V$\cdot$s$^2$/rad | Acceleration feedforward gain |
| $k_G$ | V | Gravity feedforward gain (one-link form) |
| $k_{Ga},\,k_{Gb}$ | V | Two-term gravity feedforward gains for the shoulder |
| $K_p$ | see 4.6 / 5.5 | Proportional gain (units depend on control level) |
| $K_d$ | see 4.6 / 5.5 | Derivative gain (units depend on control level) |
| $K_i$ | see 4.6 | Integral gain |
| $e$ | rad | Position error, $q_d - q$ |
| $\dot{e}$ | rad/s | Velocity error, $\dot{q}_d - \dot{q}$ |
| $q_d$ | rad | Desired joint position |
| $\dot{q}_d$ | rad/s | Desired joint velocity |
| $\ddot{q}_d$ | rad/s$^2$ | Desired joint acceleration |
| $k_t$ | N$\cdot$m/A | Motor torque constant |
| $k_e$ | V$\cdot$s/rad | Motor back-EMF constant |
| $R$ | $\Omega$ | Motor winding resistance |
| $n$ | -- | Gear ratio, motor revolutions per joint revolution |
| $\eta$ | -- | Drivetrain efficiency, $0 \le \eta \le 1$ |
| $J(q)$ | m | $2\times2$ Jacobian, $\mathrm{d}x/\mathrm{d}q$ |
| $F$ | N | Task-space force vector applied at the tip |
| $x_d$ | m | Desired tip position |
| $\omega_n$ | rad/s | Desired closed-loop natural frequency (Level 2) |
| $\zeta$ | -- | Desired closed-loop damping ratio (Level 2) |

### 2.4 Expanded form of each term

**Inertia matrix.** $M(q)$ is symmetric, and three of its entries depend on
$\theta_2$:

$$
\begin{aligned}
M_{11} &= I_1 + I_2 + m_1 c_1^2 + m_2\left(L_1^2 + c_2^2 + 2L_1 c_2\cos\theta_2\right) \\
M_{12} &= M_{21} = I_2 + m_2\left(c_2^2 + L_1 c_2\cos\theta_2\right) \\
M_{22} &= I_2 + m_2 c_2^2
\end{aligned}
$$

Only $M_{22}$ is constant. A torque applied at the shoulder accelerates the
elbow, and vice versa -- that is what $M_{12}$ means physically.

**Coriolis/centrifugal torque.** With

$$
h = m_2 L_1 c_2 \sin\theta_2
$$

the vector is

$$
C(q,\dot{q})\,\dot{q} =
\begin{bmatrix}
-h\left(2\dot{\theta}_1\dot{\theta}_2 + \dot{\theta}_2^2\right) \\[4pt]
h\,\dot{\theta}_1^2
\end{bmatrix}
$$

At arm speeds this is usually small, but it is not zero, and it grows with the
square of speed.

**Gravity torque.** With the angle convention above:

$$
\begin{aligned}
G_1 &= g_0\left[(m_1 c_1 + m_2 L_1)\cos\theta_1 + m_2 c_2\cos(\theta_1+\theta_2)\right] \\
G_2 &= g_0\, m_2 c_2\cos(\theta_1+\theta_2)
\end{aligned}
$$

Both terms depend on **both** joint angles. That is the coupling a one-link
feedforward cannot represent.

### 2.5 Why the coupling matters concretely

Two consequences, both from the equations above:

1. **Gravity is configuration-dependent.** $G_1$ contains a
   $\cos(\theta_1+\theta_2)$ term. Folding the elbow changes how much torque
   the shoulder needs to hold position. No single constant $k_G$ is correct
   everywhere.
2. **Inertia is configuration-dependent.** The $2 m_2 L_1 c_2\cos\theta_2$
   term in $M_{11}$ swings by $\pm 2 m_2 L_1 c_2$. With $L_1 \approx 0.69\
   \mathrm{m}$, $L_2 \approx 0.40\ \mathrm{m}$, $m_2 \approx 2\ \mathrm{kg}$,
   the shoulder's effective inertia changes by roughly **2.5x** between
   elbow-tucked and elbow-extended. A fixed voltage-domain PID gain therefore
   responds about 2.5x differently at the two ends of the same move.

---

## 3. The control ladder

Six rungs, in increasing order of how much model they use. Each rung assumes
everything below it.

| Level | Strategy | Command computed | Uses model? | Typical use |
|---|---|---|---|---|
| 0 | Plain PID | $V = \mathrm{PID}(e)$ | no | Horizontal mechanisms, first bring-up |
| 1 | Feedforward + feedback | $V = \mathrm{FF}(q,\dot{q}) + \mathrm{PID}(e)$ | gravity and velocity only | Most FRC arms; the workhorse |
| 2 | Computed torque (feedback linearization) | $\tau = M(\ddot{q}_d + K_p e + K_d \dot{e}) + C\dot{q} + G$ | full rigid-body dynamics | Industrial arms, humanoid joints |
| 3 | Task-space / operational space | $\tau = J^T F + G$ with $F = K_{p,x}(x_d-x) + K_{d,x}(\dot{x}_d-\dot{x})$ | full dynamics and kinematics | Driver commands a tip position |
| 4 | Whole-body QP / MPC | solve an optimization each tick | full dynamics + constraints | Humanoids, legged robots, contact |
| 5 | Learned policy (RL / imitation) | a neural network outputs actions | no explicit model; learned | Modern humanoid locomotion and manipulation, layered on 2-4 |

**Where this project's current code sits: Level 0 with a one-link
approximation.** `ArmFeedforward(kS, kG, kV)` computes $k_G\cos\theta_1$ plus
a velocity term; `ProfiledPIDControllerRadians` supplies the feedback. It is
the right shape for Level 1, but the gravity term assumes one link.

---

## 4. Level 1 -- model-based feedforward + feedback

### 4.1 The idea in one sentence

**Predict the torque the motion will need, apply it open-loop, then let a PID
correct only the residual error.**

### 4.2 Structure

```
setpoint generator  ->  q_d, q_dot_d        (trapezoid profile / profiled PID)
                            |
feedforward         ->  FF(q, q_dot_d)      (gravity + friction + velocity)
                            |
feedback            ->  PID(q_d - q)        (corrects modelling error)
                            |
                        sum  ->  V  ->  motors
```

### 4.3 Equations (per joint, voltage domain)

$$
\begin{aligned}
V_1 ={}& k_{S1}\,\operatorname{sgn}(\dot{\theta}_1) + k_{V1}\,\dot{\theta}_1
      + k_{Ga1}\cos\theta_1 + k_{Gb1}\cos(\theta_1+\theta_2) \\
     &+ K_{p1}e_1 + K_{i1}\!\int e_1\,\mathrm{d}t + K_{d1}\dot{e}_1
\end{aligned}
$$

$$
\begin{aligned}
V_2 ={}& k_{S2}\,\operatorname{sgn}(\dot{\theta}_2) + k_{V2}\,\dot{\theta}_2
      + k_{G2}\cos(\theta_1+\theta_2) \\
     &+ K_{p2}e_2 + K_{i2}\!\int e_2\,\mathrm{d}t + K_{d2}\dot{e}_2
\end{aligned}
$$

The gravity gains are the torque equations from section 2.4 divided by the
motor's torque-per-volt, which is why they are in volts:

$$
k_{Ga1} = \frac{g_0 (m_1 c_1 + m_2 L_1) R}{k_t\, n\, \eta},
\qquad
k_{Gb1} = \frac{g_0 m_2 c_2 R}{k_t\, n\, \eta},
\qquad
k_{G2} = \frac{g_0 m_2 c_2 R}{k_t\, n\, \eta}
$$

At low speed, voltage and torque are related by

$$
V \approx \frac{\tau R}{k_t\, n\, \eta}
\qquad\text{and more exactly}\qquad
\tau = \frac{k_t\left(V - k_e n \dot{\theta}\right)}{R}
$$

The $k_V$ term absorbs most of the back-EMF correction in practice.

### 4.4 What Level 1 fixes

- Steady-state droop under gravity, without waiting for integral windup.
- The worst of the pose-dependent holding torque, since the two $\cos$ terms
  follow the actual configuration.
- Velocity lag during slow moves, via $k_V$.

### 4.5 What Level 1 does not fix

- **Inertial coupling.** $M_{12}$ is absent. When the elbow accelerates, the
  shoulder receives a reaction torque that the PID must reject as a
  disturbance.
- **Configuration-dependent loop gain.** The PID output is a voltage applied
  to an inertia that changes with $\theta_2$. The effective closed-loop
  bandwidth therefore changes with pose; one set of gains is optimal only at
  one configuration.
- **Coriolis.** Absent. Small at arm speeds, but real.

### 4.6 Gain units at Level 1

| Gain | Units |
|---|---|
| $K_p$ | V/rad |
| $K_i$ | V/(rad$\cdot$s) |
| $K_d$ | V$\cdot$s/rad |

### 4.7 Tuning order

1. Set all gains to zero. Increase $k_G$ (or $k_{Ga}$/$k_{Gb}$) until the arm
   holds in place at several different poses.
2. Increase $k_V$ until slow moves track without lag.
3. Raise $K_p$ until the response is crisp but not oscillatory.
4. Add $K_d$ only if needed to damp overshoot; encoder velocity is noisy.
5. Leave $K_i$ alone unless a persistent offset remains.

### 4.8 Failure modes

- Gravity gains taken from a single-pose measurement: holds at that pose,
  droops elsewhere.
- Folding the elbow while the shoulder is meant to hold still: the shoulder
  sags, then PID pulls it back.
- Gains tuned with the arm light behave sluggishly when the arm is loaded, or
  vice versa.

---

## 5. Level 2 -- computed torque (feedback linearization)

### 5.1 The idea in one sentence

**Use the full model to cancel the nonlinear dynamics, so the remaining system
is a plain linear spring-damper that behaves identically at every pose.**

### 5.2 Structure

```
setpoint generator  ->  q_d, q_dot_d, q_ddot_d
                            |
feedback in acceleration domain:
    a_cmd = q_ddot_d + Kp*(q_d - q) + Kd*(q_dot_d - q_dot)
                            |
inverse dynamics with MEASURED state:
    tau_cmd = M(q)*a_cmd + C(q, q_dot)*q_dot + G(q)
                            |
        torque -> voltage  ->  motors
```

### 5.3 The equation

$$
a_{\text{cmd}} = \ddot{q}_d + K_p e + K_d \dot{e}
              = \ddot{q}_d + K_p(q_d - q) + K_d(\dot{q}_d - \dot{q})
$$

$$
\tau_{\text{cmd}} = M(q)\,a_{\text{cmd}} + C(q,\dot{q})\,\dot{q} + G(q)
$$

Note what changed relative to Level 1:

- $M(q)$, $C$, and $G$ are all present.
- They are evaluated at the **measured** $q$ and $\dot{q}$, not at the
  reference.
- The feedback term $K_p e + K_d \dot{e}$ is **inside** the $M(q)$ product.

### 5.4 Why it works

Substitute $\tau_{\text{cmd}}$ for $\tau$ in the real plant equation:

$$
M(q)\ddot{q} + C\dot{q} + G
= M(q)\left(\ddot{q}_d + K_p e + K_d \dot{e}\right) + C\dot{q} + G
$$

Cancel $C\dot{q} + G$ on both sides, then cancel $M(q)$ (it is always
invertible for a real arm):

$$
\ddot{q} = \ddot{q}_d + K_p e + K_d \dot{e}
$$

Move everything to one side, and use $\ddot{e} = \ddot{q}_d - \ddot{q}$:

$$
\ddot{e} + K_d \dot{e} + K_p e = 0
$$

That is a linear, decoupled, second-order system. Each joint now behaves like
a mass on a spring with damping, with the same response at every
configuration. The nonlinearity has been divided out, not approximated away.

### 5.5 Gain units at Level 2

| Gain | Units | Meaning |
|---|---|---|
| $K_p$ | 1/s$^2$ | desired natural frequency squared, $\omega_n^2$ |
| $K_d$ | 1/s | desired damping ratio times $2\omega_n$ |

For a target natural frequency $\omega_n$ and damping ratio $\zeta$:

$$
K_p = \omega_n^2,
\qquad
K_d = 2\zeta\omega_n
$$

This is the practical payoff: you pick $\omega_n$ and $\zeta$ directly, and
the arm behaves that way everywhere. At Level 1 the same numbers mean
nothing.

### 5.6 Requirements

- **A model good enough to be useful.** $m$, $c$, $L$, $I$ from the CAD mass
  properties. Wrong values degrade performance but do not destabilize the
  loop, because the PD term still closes it.
- **Measured $q$ and $\dot{q}$.** Both joints need an encoder; $\dot{q}$ is
  used inside $C$.
- **Torque-domain output.** Either real torque control or the approximate
  torque-to-voltage conversion from section 4.3.
- **A setpoint that provides $\ddot{q}_d$.** Otherwise the feedforward
  acceleration is simply zero and part of the benefit is lost.

### 5.7 Failure modes

- Bad $I$ values: the model over- or under-estimates inertia, so the effective
  gains drift from the intended $\omega_n$.
- Chain backlash: the encoder reads the motor-side angle, so the tip lags the
  command by the backlash; torque control cannot see it.
- Noisy $\dot{q}$ differentiated from position: $C$ and $K_d$ amplify the
  noise. Prefer the encoder's reported velocity.
- Saturation: when the commanded torque exceeds what the motors can deliver,
  cancellation fails and the system reverts to roughly Level 1 behaviour.

---

## 6. Level 1 vs Level 2, side by side

| | Level 1 | Level 2 |
|---|---|---|
| Model used | $G(q)$, velocity $k_V$ | $M(q)$, $C(q,\dot{q})$, $G(q)$ |
| State used by model | setpoint or measured pose | measured pose and velocity |
| Feedback location | added after the model | inside $M(q)$ |
| Feedback domain | volts | acceleration (rad/s$^2$) |
| Closed loop | nonlinear, pose-dependent | linear, identical at every pose |
| Linearity assumption | none, but no cancellation | cancels the nonlinearity |
| Needs $\ddot{q}_d$ | no | yes |
| Handles inertial coupling | no | yes |
| Handles Coriolis | no | yes |
| Cost | a few gains, a table of poses | ~15 lines of model code + CAD masses |
| Fails how | droop or sluggishness that varies by pose | loses cancellation, degrades toward Level 1 |
| Right for | preset moves, one joint at a time | fast coordinated moves, tip holding |

**The one-line distinction:** Level 1 uses the model to *predict*; Level 2
uses the model to *cancel*, and then controls what is left.

---

## 7. Levels 3-5

These are background only; nothing in this project uses them. They are
covered in a separate document so this one stays focused on the control the
arm actually runs:

- [`arm-control-advanced.md`](arm-control-advanced.md) -- task-space control,
  QP/MPC, and learned policies, with their own equations and symbol table.

In one line each: Level 3 controls the tip instead of the joints (via the
Jacobian), Level 4 solves a constrained optimization each tick instead of
running a fixed control law, and Level 5 replaces the hand-written control
law with a policy fitted from data. All three still need a joint-level servo
(Level 1 or 2) underneath.

---

## 8. What the robot imposes

| Constraint | Consequence |
|---|---|
| Control loop at 50 Hz on the roboRIO, in Python | Fine for Level 1 and 2 on a slow arm; no high-rate inner loop |
| Spark MAX driven by voltage, no torque sensor | Level 2 needs the $\tau \to V$ conversion above |
| Relative encoders on the arm motor Spark MAX controllers | Each stage's first motor reads its joint directly through the $1/60$ gearbox; startup assumes the arm is physically at home ($\theta_1 = \pi/2$, $\theta_2 = \pi$) and seeds both encoders there. Both measure the motor side, so backlash appears as tip error |
| Chain-driven elbow from a base motor | Reaction torque passes into the shoulder structure |
| Masses and lengths only known from CAD | Model will be approximate; expect to trim the gains |
| No force or torque sensing | Impedance control is out of reach; voltage-domain PD only |

---

## 9. Practical recommendation

1. Build the arm as **two joint loops** with a shared setpoint interface that
   takes $(\theta_{1d}, \theta_{2d})$.
2. Ship **Level 1** first, with the two-term gravity model from section 4.3.
   It is small, tunable with the existing dashboard, and physically honest.
3. Put $M$, $C$, $G$ in one function of $(q, \dot{q})$. Turning Level 2 on
   then means swapping the feedforward call, not rewriting the subsystem.
4. Keep everything in joint space until the mechanism is trustworthy. Add the
   Level 3 IK layer only if the driver genuinely needs tip control.

---

## 10. References

- WPILib, Introduction to Feedforward (the $k_G\cos\theta$ arm model):
  https://docs.wpilib.org/en/stable/docs/software/advanced-controls/introduction/introduction-to-feedforward.html
- WPILib, Feedforward controllers (`ArmFeedforward` gains):
  https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/feedforward.html
- WPILib, Profiled PID controller:
  https://docs.wpilib.org/en/stable/docs/software/advanced-controls/controllers/profiled-pidcontroller.html
- Modern Robotics (Lynch & Park), chapters on manipulator dynamics and
  computed torque.
