# Hardware Abstraction: When to Add One, and Why We Are Not Adding One Yet

A decision record for how robot code should be separated from the motor
controllers and sensors it drives. This document is about the architecture, not
about any one mechanism. Mechanism-specific plans live next to the code they
describe.

---

## 0. Why this document

Every FRC season ends with a new robot. The mechanisms change, but the question
that gets asked every time is the same:

> Should the control code talk to an abstract "motor" instead of a concrete
> vendor class?

The tempting answer is yes, because a vendor wrapper sounds like the definition
of good layering. The honest answer is that it depends entirely on *what you are
trying to make swappable*, and a wrapper around a motor controller is often the
least valuable place to cut.

This document writes down the reasoning so the next person -- including future
us -- does not have to redo it. It records a decision, the alternatives we
rejected, and the conditions under which the decision should be revisited.

---

## 1. What already separates control from hardware

Before adding any layer, it helps to notice the layer that already exists. In
this project the dependency direction is:

```
constants  <-  devices/modules  <-  mechanisms  <-  commands  <-  robot
```

- **Vendor calls are already clustered.** Vendor libraries appear in a small
  number of modules: the mechanism implementations and the physics engine. They
  do not appear in commands, in autonomous routines, or in path following.
- **The layer above the device already speaks in SI and WPILib types.** Kinematics,
  odometry, pose estimation, trajectory generation, and feedforward math all
  operate on seconds, meters, radians, and WPILib value objects. None of them
  name a vendor.
- **The simulation boundary is single-file.** `physics.py` is the only place that
  knows how a device's simulated inputs get written. The robot code above it runs
  unmodified in simulation.

That is already a meaningful amount of isolation. The realistic question is
therefore not "should we separate control from hardware" -- we have -- but "is
the boundary in the right place, and is it at the right *height*".

---

## 2. The pressures that make us ask

Abstraction earns its keep by absorbing change. The changes we actually expect:

1. **A sensor's attachment point is uncertain.** A given encoder may be readable
   from the motor controller, from a remote sensor on the same bus, or directly
   from the roboRIO. Until the wiring is fixed, the code has three shapes.
2. **Code reuse across seasons.** The next robot keeps the same control ideas
   with different mechanisms and different budgets.
3. **A different motor family.** Different vendors have different torque
   density, different closed-loop firmware, and different configuration models.

Notice that all three are "we expect to swap hardware," which is exactly the
condition under which an abstraction pays. That is why this was worth thinking
about rather than dismissing. The reason to still reject a device wrapper is not
"abstractions are bad" -- it is the specific ways a motor wrapper fails to
absorb exactly these changes.

---

## 3. Why a wrapper around a motor controller is the wrong height

The proposed shape is usually:

```python
class Motor(ABC):
    def set_voltage(self, volts: float) -> None: ...
    def get_velocity(self) -> float: ...
    def get_position(self) -> float: ...
    def stop(self) -> None: ...
```

and then one subclass per vendor. There are five problems, in increasing order
of seriousness.

### 3.1 The diagnostic surface collapses

Control code needs three numbers from a motor. *Telemetry and debugging* need
many more: applied output, bus voltage, output current, temperature, fault bits
(sticky and current), firmware version, and serial number. A minimal interface
either drops all of that, or grows to roughly ten methods that do nothing but
forward a call to the vendor object.

A wrapper whose methods are all one-line forwards has negative value: it adds an
indirection, an import, and a stack frame to every call site while hiding
nothing.

### 3.2 Control-loop ownership is the real contract

This is the decisive one. Vendors do not agree on *where the control loop runs*:

- One family expects the roboRIO to compute PID plus feedforward and command a
  voltage. Position and velocity sensing is just an input.
- Another expects the motor controller's own firmware to close the loop against
  an internal, remote, or fused sensor. The roboRIO commands a *setpoint*, and
  the gains live in the controller's configuration.

An interface built around `set_voltage` silently forces the second family to
operate in the first family's mode. That is not neutral portability -- it is
discarding the closed-loop features that were the reason to buy the hardware.
Adding `set_velocity` to the same interface does not fix it either, because the
method then means "the roboRIO closes this loop" in one implementation and "the
firmware closes this loop" in the other. Same signature, different plant, same
tuning constants that no longer mean the same thing.

**Rule that follows from this:** an abstraction must not cross a change in who
owns the control loop. A seam above the loop can absorb it; a seam that has to
pretend both families work the same way cannot.

### 3.3 Sensors and actuators are separate axes

Folding an encoder into the motor object freezes a wiring choice into a class
hierarchy. The same physical encoder can legitimately arrive as:

- an absolute sensor on the controller's auxiliary port (survives reboots, no
  homing routine),
- a quadrature/relative sensor on the same port (needs a homing routine, rolls
  over),
- a sensor on the roboRIO's DIO/PWM (vendor-neutral, but bypasses the
  controller),
- a remote sensor read by the controller for its own loop.

These are not interchangeable at the API level, and which one you get is decided
by a configuration call plus a physical connector. Bundling them means the
abstraction encodes a wiring decision that is still being made.

**Rule:** the actuator and the sensor should be separable, because the actuator
and the sensor are what actually change independently.

### 3.4 Simulation needs a way back through

Every vendor exposes a different simulation API. The simulation engine has to
reach the concrete device to write simulated inputs. An abstraction therefore
needs either a "give me the real hardware" escape hatch -- which defeats the
point of the abstraction -- or a simulated implementation of its own interface,
which is a second plant model to keep in sync with the real one.

Neither is fatal, but both are real work, and they are the usual reason these
layers quietly stop paying for themselves after the first season.

### 3.5 The wrapper rarely stops at one level

Once `Motor` exists, the next request is `Encoder`, then `LimitSwitch`, then
`MotorGroup`. Each one is individually reasonable, and together they are a
parallel device API that has to be maintained against three vendor libraries and
re-tested every January when the vendor libraries update.

---

## 4. Where an abstraction does pay

Abstract at the level of the **unit of replacement**, not the unit of
construction.

- You do not replace one motor in isolation. You replace a *mechanism*'s
  hardware: both motors, its encoders, its gearing, and the place its loop runs.
- Therefore the useful seam is one interface per mechanism (or per
  mechanism-class, such as a drivetrain), with one implementation per hardware
  set. The contract is expressed only in what the rest of the robot needs:
  "command this state", "report this measured state", "stop", "publish
  telemetry".
- Inside that seam, each implementation is free to own its loop location, its
  tuning, its sensor wiring, and its simulation hook. Nothing has to lie.
- Above that seam, code stays vendor-free -- which it largely already is.

The cost is duplicated code between implementations, and it is the right kind of
duplication: two different plants described twice, rather than one interface
describing both badly.

An abstraction is also worth adding when the *same* code must drive two hardware
sets **at the same time** (two robots in the shop, a mixed-vendor chassis, one
mechanism built from parts of another). A git branch cannot do that; an interface
can. That is the strongest argument for one, and it is not our situation yet.

---

## 5. Options considered

| Option | What it is | Verdict |
| --- | --- | --- |
| **A. Branch per hardware set** | One branch per mechanism/hardware family; merge only shared improvements | **Chosen for this season** |
| **B. Device-level wrapper** | `Motor` / `Encoder` / etc. over each vendor's API | Rejected -- §3.2 and §3.3 make it dishonest about loop ownership and sensor placement, and it buys little telemetry-wise |
| **C. Mechanism-level seam** | One interface per mechanism, one implementation per hardware set | Best real abstraction; deferred until a trigger in §8 fires |
| **D. IO layer plus log replay** | Interfaces split into inputs and outputs, so logged inputs can be replayed in simulation | Out of reach in Python without adopting a third-party library; see below |

A note on **D**, since it is the pattern that shows up in Java team repositories
and is worth knowing about. The published version of this pattern (AdvantageKit)
is Java/C++ only. In Python the closest equivalent is a community library (PyKit),
which is a separate dependency with its own maintenance risk. The pattern's real
payoff is deterministic replay of a match log in simulation, which is a
worthwhile goal -- but it is a logging project, not a hardware-swap project, and
it should not be smuggled in as part of one.

---

## 6. Decision

**For this season we keep the hardware boundary where it is and use git
branches to hold parallel hardware variants.**

Concretely:

- Each hardware family gets its own branch when its code diverges.
- `main` stays the reference implementation.
- Changes that are not hardware-specific (control improvements, tuning, path
  following, vision) are developed on `main` and merged into the hardware
  branches, not the other way around.
- We do not introduce a vendor-wrapper layer.

The reasoning in short: a device-level wrapper costs real work, adds a
maintenance surface against three vendor libraries, and -- by §3.2 -- has to
misrepresent the single most important difference between vendors, which is
where the control loop runs. Meanwhile, the isolation that actually delivers
reuse (SI units at the boundary, vendor-free kinematics and odometry, one
simulation file, telemetry by prefix) already exists and is cheaper to protect
than to duplicate behind an interface.

---

## 7. What branching costs, and how to keep it cheap

Branching is a valid choice only if the branch diff stays small. The rules that
keep it small:

1. **Keep hardware constants central.** CAN IDs, encoder IDs, gear ratios,
   inversion flags, and conversion factors belong in one constants module. A
   hardware branch should mostly be a diff to constants plus a few device calls.
2. **Keep vendor calls in the shallowest possible files.** If a mechanism module
   is the only file that names a vendor, a hardware branch touches one file per
   mechanism. If a vendor name leaks into a command, the branch touches commands.
3. **Keep the simulation adapter separable.** Physics code is where euphemisms die:
   the simulation API differs *more* between vendors than the runtime API does.
   Expect the physics hook to be the largest part of a hardware branch and keep
   it in its own class per device.
4. **Do not let a branch carry control-logic changes.** If a mechanism's control
   structure changes with the hardware, that is a signal the hardware change is
   architectural, and §8 may have fired.
5. **Verify with the existing tests.** Simulation-backed tests that drive the
   real robot code are what tell you a branch still works. Pure-Python tests of
   kinematics and unit conversion must pass on every branch, unchanged -- if a
   hardware branch has to edit them, something vendor-specific leaked upward.

---

## 8. When to revisit

Reopen this decision when any of these become true:

- **Two hardware sets must run simultaneously** -- two robots, a practice
  chassis, or a mixed-vendor drivetrain. Branching cannot express this.
- **More than two live hardware families**, or three or more branches that all
  need the same fix, so cherry-picking becomes the main workflow.
- **The branch diff stops being small.** If a hardware change starts touching
  control structure rather than device calls, the seam is already wrong.
- **Replay-based debugging becomes a goal.** Then adopt an IO-style layer
  deliberately, as a logging project, rather than growing one by accident.

When it does fire, the shape to reach for is Option C: an interface per
mechanism, one implementation per hardware set, with the loop location and
sensor wiring owned inside each implementation.

---

## 9. Summary

- Control and hardware are already separated at the mechanism level; the vendor
  surface is small and shallow.
- A wrapper around a motor controller is the wrong height: it hides diagnostics,
  conflates actuator and sensor, needs a simulation escape hatch, and most
  importantly cannot express which side owns the control loop.
- Abstract at the unit of replacement -- the mechanism -- not the unit of
  construction.
- This season: branches, kept cheap by central constants, shallow vendor calls,
  an isolated physics adapter, and tests that must pass unchanged.
- Next season, or when two hardware sets have to coexist: build the
  mechanism-level seam.
