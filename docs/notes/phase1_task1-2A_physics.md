# Phase 1 · Tasks 1 and 2A — From the physics to the MATLAB code

**Code covered:** `models/L1_analytical/drone_dynamics.m`, `run_phase1_free_fall.m`, `run_phase1_hover.m`

**Status:** Task 1 (free fall) done and validated. Task 2A (hover, translation only) done and validated. The tilt-45° case is a prediction, not yet simulated.

**Related:** [Concept 1.1 notes](phase1_concept_1-1_notes.md), [Concept 1.2 notes](phase1_concept_1-2_notes.md), [conventions](../conventions.md)

This note records the reasoning that led to each line of code, so that the physics is documented and not only the script. For every step it states the physical idea, the equation, and the MATLAB line that implements it.

---

## 1. What the simulator does

The simulator integrates the equations of motion of the drone in time. `ode45` repeatedly calls `drone_dynamics`, which receives the current state and returns **how fast each state variable is changing** (its derivative). `ode45` uses that to advance one small step and repeats.

**State used so far** (6 numbers, all in the geodetic NED frame):

```
x = [ pos ; vel ] = [ N ; E ; D ; vN ; vE ; vD ]
```

Altitude is the negative of D, because D points down. The drone is not allowed to rotate yet, so the attitude and the angular velocity are not in the state. Concept 1.2 defines what will be added (quaternion and ω).

**Table 1.** Inputs and output of `drone_dynamics`.

| Name | Meaning | Where it comes from |
|---|---|---|
| `t` | Current time | Given by `ode45`; unused for now because nothing depends explicitly on time |
| `x` | State (6×1) | Given by `ode45` |
| `u` | Rotor thrusts `[T1; T2; T3]` in N | Control input; set by the run script (later, by the controller) |
| `p` | Fixed parameters (mass, g, tilt limits) | `params/initialize_project.m` |
| `dx` | State derivative (6×1) | Output: `[pos_dot; vel_dot]` |

Reading Table 1: `u` is kept apart from `p` on purpose. The thrusts will change at every instant when a controller is acting, while `p` only holds quantities that stay fixed.

---

## 2. Task 1 — Free fall

### 2.1 Purpose

Task 1 is a **test of the simulator**, not a study of free fall. Free fall has a known closed-form answer, so if the simulated altitude matches it, the following are confirmed at once: the state layout, the sign of gravity in NED, the derivative vector, and the integration with `ode45`.

### 2.2 Physics

The only force is the weight, `m·g`, and it always points **down**, which is **+D** in NED. Gravity and weight are the same force, so it is counted once.

```
F_total = [ 0 ; 0 ; m·g ]
```

The two kinematic relations are:

```
pos_dot = vel                 (the derivative of position is velocity)
vel_dot = F_total / m         (Newton's second law)
```

Substituting, the mass cancels: `vel_dot = [0; 0; g]`. The acceleration does not depend on the mass, which is why a feather and a bowling ball fall alike in vacuum.

### 2.3 Analytical solution used as reference

Starting at rest at altitude `h0` (that is, `D0 = -h0`):

```
h(t) = h0 - ½·g·t²
```

### 2.4 Equation to code

**Table 2.** Task 1: each equation and the line that implements it.

| Physical idea | Equation | MATLAB |
|---|---|---|
| Split the state | `pos = x(1:3)`, `vel = x(4:6)` | `pos = x(1:3);` `vel = x(4:6);` |
| Weight, pointing down (+D) | `F = [0; 0; m·g]` | `F_total = [0;0;p.m*p.g];` |
| Position changes with velocity | `pos_dot = vel` | `pos_dot = vel;` |
| Newton's second law | `vel_dot = F/m` | `vel_dot = F_total / p.m;` |
| Pack for `ode45` | `dx = [pos_dot; vel_dot]` | `dx = [pos_dot;vel_dot];` |

Reading Table 2: the translation from physics to code is one line per idea. The recurring MATLAB details were: parameters are read as `p.name`, vectors are columns (separated with `;`), and a trailing `;` stops MATLAB from printing at every call.

### 2.5 Result

![Figure 1](../../plots/phase1_free_fall.png)

**Figure 1.** Simulated altitude against the analytical parabola, `plots/phase1_free_fall.png`. Initial altitude 50 m, 3 s of simulation, `m = 10 kg` (placeholder), `g = 9.81 m/s²`.

At t = 3 s the altitude is about 5.9 m, `50 − ½·9.81·3²`. The two curves overlap, so the pipeline is validated. Note that the script integrates a fixed time and has no ground model, so a longer simulation would pass through the floor (no contact forces yet).

---

## 3. Task 2A — Hover (translation only)

### 3.1 Scope

Task 2 splits in two parts. **Part A** adds the rotor thrusts to the translation. It assumes the drone stays level, which means the rotation matrix is the identity (`R = I`), so a vector written in the body frame has the same components in the world frame. **Part B** (not done) needs attitude, ω, the inertia matrix and the rotor positions to compute moments. Part B depends on concepts 1.3 and 1.4 and on CAD data.

### 3.2 Conventions used

- Body frame: x forward (nose), y right, z down. Therefore "up" in the body is **−z**.
- Tilt angle τ of the two front motors: **τ = 90° is hover** (thrust straight up) and **τ = 0° is cruise** (thrust forward). The range is 0° to 90°.
- The rear motor is fixed and always points up.
- τ is **not** the body pitch θ. τ is the angle of the motor with respect to the fuselage, and θ is the orientation of the whole drone with respect to NED. They need different names in the code.
- The **magnitude** of each thrust comes from the rotor speed (rpm); the **direction** comes from the tilt.

### 3.3 Direction of the front-motor thrust

The direction is a unit vector that depends on τ. It is found by fixing the two known cases and then generalising.

**Table 3.** Anchor cases for the front-motor thrust direction in the body frame.

| Case | τ | Direction | Why |
|---|---|---|---|
| Hover | 90° | `[0; 0; -1]` | Up is −z |
| Cruise | 0° | `[1; 0; 0]` | Forward is +x |

A rotation about the y axis that produces both anchors is:

```
dir_front(τ) = [ cos τ ; 0 ; -sin τ ]
```

Check: τ = 0° gives `[1; 0; 0]` and τ = 90° gives `[0; 0; -1]`. A first attempt with `+sin τ` gave `[0; 0; +1]` at hover, which points down, so the sign of the z component was corrected. This is the kind of error that testing the anchor cases catches.

The rear motor has a constant direction, `[0; 0; -1]`.

### 3.4 Total thrust in the body frame

Each rotor contributes its magnitude times its direction. With `T1`, `T2` the front thrusts and `T3` the rear thrust:

```
F_thrust = T1·[cos τ; 0; -sin τ] + T2·[cos τ; 0; -sin τ] + T3·[0; 0; -1]
         = [ (T1+T2)·cos τ ;  0 ;  -(T1+T2)·sin τ - T3 ]
```

At hover (τ = 90°, so cos τ = 0 and sin τ = 1):

```
F_thrust = [ 0 ; 0 ; -(T1 + T2 + T3) ]
```

All three thrusts point straight up and simply add.

### 3.5 Hover condition

Adding the weight (`+m·g` in D) to the thrust, the vertical force is `m·g − (T1 + T2 + T3)`. For the drone to neither rise nor sink, the net force must be zero:

```
T1 + T2 + T3 = m·g
```

Splitting evenly gives `T_i = m·g/3` per rotor. **Caution (validar):** an even split balances the **forces** only. Whether it also balances the **moments** depends on where the rotors are relative to the CG. That needs the CAD distances and belongs to Part B.

### 3.6 Equation to code

**Table 4.** Task 2A: each equation and the line that implements it.

| Physical idea | Equation | MATLAB |
|---|---|---|
| Thrust magnitudes | `T1, T2, T3` | `T1 = u(1); T2 = u(2); T3 = u(3);` |
| Tilt angle (degrees) | `τ = 90°` at hover | `tau_deg = p.tilt.hover_deg;` |
| Front-motor direction | `[cos τ; 0; -sin τ]` | `dir_front = [cosd(tau_deg); 0; -sind(tau_deg)];` |
| Total thrust in the body | `(T1+T2)·dir_front + T3·[0;0;-1]` | `F_thrust = (T1 + T2) * dir_front + T3 * [0;0;-1];` |
| Add weight (`R = I`) | `F = [0;0;m·g] + F_thrust` | `F_total = [0;0;p.m*p.g] + F_thrust;` |

Reading Table 4: `cosd` and `sind` take degrees, so the tilt can stay in degrees as in the parameter file. The plain `cos` and `sin` of MATLAB expect radians. Because `u` is a new argument, the signature changed from `(t, x, p)` to `(t, x, u, p)`, and every caller had to be updated. The free-fall script now passes `[0;0;0]`, which expresses that free fall is hover with zero thrust.

### 3.7 Validation

**Regression test.** After changing the function, the free-fall script was re-run and the parabola was identical. A change to shared code is checked against the earlier result.

**Hover test** (`run_phase1_hover.m`): `u = [m·g/3; m·g/3; m·g/3]`, τ = 90°. The expected altitude is a flat line at `h0 = 50 m`.

![Figure 2](../../plots/phase1_hover.png)

**Figure 2.** Simulated and expected altitude at hover, `plots/phase1_hover.png`. Both lines stay flat at 50 m, so the condition `T1 + T2 + T3 = m·g` is confirmed in code.

### 3.8 What this test does not cover

At τ = 90°, `cos τ = 0`, so the forward component of `dir_front` was never exercised. The hover test confirms the vertical part (`−sin τ`) but could hide an error in the forward part. Testing needs a tilt different from 90°.

---

## 4. Prediction for tilt = 45° (not yet simulated)

Keep the same thrusts (`m·g/3` each) and tilt the front motors to 45°. Predicting before running:

**Table 5.** Predicted forces and accelerations, `m = 10 kg` (placeholder), `g = 9.81 m/s²`. Calculated by hand from the equations above; to be compared with the simulation.

| Quantity | τ = 90° (hover) | τ = 45° | τ = 0° |
|---|---|---|---|
| Upward thrust / weight | 1.000 | 0.805 | 0.333 |
| Forward thrust / weight | 0 | 0.471 | 0.667 |
| Acceleration forward (m/s²) | 0 | 4.62 | 6.54 |
| Acceleration downward (m/s²) | 0 | 1.92 | 6.54 |

Reading Table 5: inclining a motor does not change its force, it **shares** the force between lifting and pushing forward. At 45° each front motor lifts with `sin 45° = 0.707` of its thrust, so the total lift drops to 0.805 of the weight and the drone sinks while it accelerates forward. As a reference, with constant acceleration the drone would lose about 8.6 m of altitude and gain about 21 m forward in 3 s (valid here only because the attitude is frozen and the thrust is constant). (validar when the tilt is an input and the case is simulated.)

### 4.1 Consequence for the transition

To avoid losing altitude while tilting, the thrusts `T1, T2, T3` must **increase** as τ decreases. The relation between them and τ is the job of the control-allocation layer (the allocation depends on the tilt and on the flight mode). In a real transition there is a second actor: the wing. Its lift grows with the square of the airspeed, so the flight is a **relay**: at near-hover the motors carry the weight, as speed grows the wing takes over, and in cruise the wing carries all the weight while the front motors only push forward and the rear motor is off. Coordinating tilt, speed and thrust so the wing takes over in time is what makes the transition hard, and it is a candidate research topic. The wing is not modelled yet.

---

## 5. Limitations and decisions

- **(decidir)** Make the tilt τ an input of the model, like `u`, so that 45° and other values can be simulated. At the moment τ is read from `p.tilt.hover_deg`, which is fixed at 90°.
- **Provisional values:** `p.m = 10 kg`; the inertia `p.J` and the rotor positions are NaN until the CAD is final.
- **Frozen attitude:** `R = I`. The thrust only rotates into the world frame once the attitude is in the state (concepts 1.2 and 1.4).
- **No ground contact, no aerodynamics, no motor dynamics.** The thrust is applied instantly.
- **Part B** (moments, rotation) is pending the CAD data and concepts 1.3 and 1.4.

---

## 6. Mistakes made on the way (kept on purpose)

**Table 6.** Errors found while writing the code and how they were fixed.

| Error | Fix |
|---|---|
| Column vector written with commas (row vector) | Separate with `;` |
| Used `m`, `g` instead of `p.m`, `p.g` | Fields of a structure are read as `p.name` |
| Ran the function file directly | A function needs arguments; run the script that calls it |
| `+sin τ` gave a downward thrust at hover | Up is −z, so the sign is `−sin τ` |
| Rear thrust written without its magnitude | Contribution is `T3·[0;0;-1]`, not just the direction |
| Expected the drone to rise at τ = 45° | Lift is `sin τ` of the thrust, so it falls below the weight |
| Changing the signature broke the free-fall script | Update every caller and re-run the old test |

Reading Table 6: the most useful habit was testing each formula at the cases whose answer is known (τ = 0° and τ = 90°) before trusting it.
