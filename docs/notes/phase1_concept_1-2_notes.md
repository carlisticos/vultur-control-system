# Phase 1 · Concept 1.2 — Attitude and rotational kinematics (notes)

**Source:** Stephan (2025), Sect. 3.2.2 "Rotational Kinematics" (3.2.2.1 Attitude Quaternion).
**Status:** in progress. Covers the attitude concept, the three representations and the quaternion. The rotation matrix (3.2.2.2) and Cardan angles are still to be added.
**Related:** [Concept 1.1 notes](phase1_concept_1-1_notes.md), [conventions](../conventions.md)

---

## 1. What "attitude" means

The **attitude** is the orientation of the vehicle relative to a reference frame. It answers "how is the drone rotated?", not "where is it?" (that is the position) and not "how high is it?" (that is the altitude).

The book uses the **geodetic frame (g)** as the reference frame. It is the frame I already sketched in concept 1.1, and its two defining properties are:

- **Axes:** north-east-down (NED). They stay pointing north, east and down, **no matter how the drone rotates**.
- **Origin:** the drone's CG. The origin travels with the aircraft, but the axes do not rotate with it.

This is what separates it from the body frame (b): the body frame is glued to the drone and rotates with it. The geodetic frame only follows the CG. The attitude is, in effect, "how far is b rotated with respect to g".

---

## 2. Three ways to express the same attitude

The book introduces three representations. They are **alternatives**, not three terms that are needed together: one of them is enough to describe the orientation, and all three carry the same information. Table 1 compares them.

**Table 1.** Three attitude representations in Stephan, Sect. 3.2.2.

| Representation | Symbol | Numbers used | What it is |
|---|---|---|---|
| Attitude quaternion | **q** | 4 (unit norm) | Four numbers that describe any rotation. The book says it is the preferred form for flight mechanics modelling, control-law design and state estimation. |
| Rotation matrix | **R**<sub>gb</sub> | 9 (3×3 matrix) | A matrix that converts the components of a vector from one frame to another. (validar: the book's subscript convention, expected to take vectors from b to g.) |
| Cardan angles | **Φ** = (φ, θ, ψ) | 3 | Roll φ, pitch θ and heading (yaw) ψ. The easiest of the three to read and picture. |

Reading Table 1: the angles are the easiest to interpret, the matrix is convenient to convert vectors between frames, and the quaternion is the one the book favours. The three are different descriptions of the same orientation.

---

## 3. The attitude quaternion (3.2.2.1)

**The problem it solves:** store "how the drone is oriented" with a few numbers that can be updated as the drone turns, without the maths ever breaking down.

**Euler's idea:** any orientation can be reached with **a single rotation** of an angle ε about **a single axis** (a unit vector). The quaternion packs that (axis, angle) pair into 4 numbers.

**Definition (book's convention, scalar first):**

```
q  = (q0, qv)
q0 = cos(ε/2)
qv = sin(ε/2) · s        (s = rotation axis, in body coordinates)
```

- q₀ is one number carrying the angle.
- q_v = (q₁, q₂, q₃) are three numbers carrying the rotation axis **s**, expressed in **body** coordinates, scaled by the angle.
- ε is the angle by which the **body (b)** frame is rotated relative to the **geodetic (g)** frame.
- It always satisfies **q₀² + q₁² + q₂² + q₃² = 1** (unit norm, qᵀq = 1): the "health check".

**Example — right wing down, 90° about x (roll):**

> q = (cos 45°, sin 45°, 0, 0) = (0.707, 0.707, 0, 0), norm = 0.5 + 0.5 = 1 ✓

The sign of the vector part carries the direction: +90° about x gives +0.707, −90° gives −0.707.

**Perturbations do not add a second quaternion.** A single quaternion always describes the *whole* orientation. If wind nudges the drone off the clean 90° roll, the quaternion just stops being clean, e.g. q ≈ (0.70, 0.70, 0.04, 0.01), still norm 1. This follows from Euler's idea: the clean roll plus the small disturbance is still *one* rotation about some axis. In the simulator I never edit q by hand: disturbances enter as **moments → change ω → change q** through the kinematics.

**Why 4 numbers and not 3.** An orientation only has 3 degrees of freedom, so the quaternion carries one extra number, kept in line by the norm = 1 rule. That extra number is the price of never hitting a broken orientation. Analogy:

- Cardan angles are like **latitude/longitude**: few numbers, but they break at a special point (the poles ↔ pitch near ±90°, the *gimbal lock*).
- The quaternion is like **x, y, z with x²+y²+z²=1**: one number more, but it works everywhere with no special point.

So the 4th number is **not** a correction of a measurement error. The only norm-related "error" in practice: numerical integration slowly drifts the norm off 1, so the quaternion is periodically **renormalised**.

**Double cover (eq. 3.61):** rotating by ε or by ε + 2π leaves the drone identically oriented, but plugging ε + 2π into the formulas flips the sign of both cos and sin, giving **−q**. Therefore **q and −q represent the same attitude**. It is not a bug; just don't be alarmed if the quaternion sign flips between two runs.

---

## 4. Rotational kinematics (quaternion form, eq. 3.62)

**Rotational kinematics** says **how the attitude changes over time** as a function of the angular rate **ω** = (p, q, r)ᵀ (roll rate p, pitch rate q, yaw rate r), expressed in body coordinates. For the quaternion:

```
q̇(t) = 1/2 · Θ(q(t)) · ω_b(t)
```

where Θ(q) is a 4×3 matrix that depends on q (eq. 3.62b), and ω_b is ω expressed in body coordinates.

The book calls it a *purely geometric problem*: it only relates attitude and ω, with no forces or inertia yet (those are 3.2.3).

Intuition for the ½ and for Θ: with the drone at q = (1,0,0,0) and ω = (p,q,r), the equation gives q̇ = ½·(0, p, q, r) — the vector part grows at **half** of ω, matching the half-angle in q₀ = cos(ε/2). When q is no longer the identity, Θ(q) redistributes ω across the four components.

Notation warning: in the book, **p, q, r** are angular rates. In my code, `p` is the parameter struct. They are unrelated.

The chain so far (dynamics still to come in 1.3):

> torque → (dynamics, 3.2.3) → ω → (kinematics, 3.2.2) → attitude

---

## 5. Rotation matrix (3.2.2.2)

**Purpose:** a 3×3 matrix **R** that, multiplied by a vector, gives **that same vector written in another frame**. It does not move the vector, it only re-expresses its components.

**Direction (eq. 3.65).** The subscript order is "to, from":

```
v_g = R_gb · v_b      (body -> geodetic)
v_b = R_bg · v_g      (geodetic -> body)
```

Here v_g is the vector written in the geodetic frame and v_b the same vector written in the body frame.

Example I will use constantly: the rotor thrust is born in the body frame, but I want it in NED to add it to gravity, so I use **R**<sub>gb</sub>:

```
F_g = R_gb · F_b
```

**Two useful properties (eq. 3.66 and 3.67):**

1. **R** is orthonormal: **R**·**R**ᵀ = **I**, so **R**⁻¹ = **R**ᵀ. To undo a rotation I just transpose.
2. The two directions are one the transpose of the other: **R**<sub>gb</sub> = **R**<sub>bg</sub>⁻¹ = **R**<sub>bg</sub>ᵀ.

**How it changes in time (eq. 3.68):**

```
dR_gb/dt =  R_gb · [ω_b ×]
dR_bg/dt = -[ω_b ×] · R_bg
```

where [ω×] is the skew-symmetric cross-product matrix (eq. 3.63). Like the quaternion, the matrix also evolves from ω.

**Difference with the robotic arm:** there I use 4×4 homogeneous transforms (rotation **and** translation, because of the link lengths). Here only the orientation of a rigid body matters, so a 3×3 rotation is enough, and the position is carried separately in the state.

---

## 6. Cardan angles

Three numbers that describe the orientation as **three successive rotations**, each about one axis: **Φ** = (φ, θ, ψ).

- **φ (roll):** rotation about the longitudinal axis x of the drone.
- **θ (pitch):** rotation about the lateral axis y.
- **ψ (yaw / heading):** rotation about the vertical axis z (pointing down).

Positive senses follow the right-hand rule, as in the concept 1.1 table (positive roll lowers the right wing, positive pitch raises the nose, positive yaw turns the nose right).

**Typical ranges (validar in the book):** roll and yaw between −180° and 180°, pitch limited to ±90°.

**The order of the rotations matters.** 3D rotations do not commute (**R**<sub>z</sub>·**R**<sub>x</sub> ≠ **R**<sub>x</sub>·**R**<sub>z</sub>). Example with 90° turns about the fixed world axes, starting nose north: roll then yaw leaves the nose pointing **east** with the right wing down; yaw then roll leaves the nose pointing **down**. So a set of angles only defines an orientation if the sequence is stated. Aerospace usually uses yaw → pitch → roll (z-y-x) **(validar)** that the book uses this one, and write it in `docs/conventions.md`. With small angles (hover) the order barely matters; with large angles it matters a lot.

**Gimbal lock.** When the pitch reaches ±90°, the roll axis and the yaw axis become **aligned**, and the drone loses one degree of freedom: roll and yaw can no longer be told apart.

**ω is not the derivative of the angles.** The gyro gives (p, q, r) in body axes, which are **not** (φ̇, θ̇, ψ̇). They are related by a transformation that depends on the angles themselves. For the z-y-x sequence, the standard form is **(validar against the book)**:

```
phi_dot   = p + (q·sin φ + r·cos φ)·tan θ
theta_dot = q·cos φ − r·sin φ
psi_dot   = (q·sin φ + r·cos φ) / cos θ
```

The terms tan θ and 1/cos θ go to infinity at θ = ±90°, which is the gimbal lock showing up in the equations. That is why the angles are **not** used to integrate the attitude: I integrate the quaternion, and compute the angles only to display them.

Naming warning: the body pitch **θ** is not the motor **tilt angle** (0° cruise, 90° hover). Use different names in the code.

---

## 7. Which representation will the simulator use? **(decidir)**

**Proposal: integrate the quaternion q as the attitude state**, build **R**<sub>gb</sub> from q when I need to rotate vectors (e.g. thrust to NED), and convert to Cardan angles only for plotting or human-readable references. To be confirmed with my teammate.

Reasons for choosing the quaternion:

- **No singularity** (Cardan angles hit gimbal lock near pitch ±90°).
- **Compact:** 4 numbers with one constraint (norm = 1), versus 9 numbers in **R** with 6 orthonormality constraints (only 3 are independent).
- **Cheap to keep healthy:** if numerical integration drifts, renormalising q is trivial; re-orthonormalising a matrix is heavier.
- It is the book's preferred form for modelling, control design and state estimation.

What is **not** a reason: that sensors improve its accuracy. Sensors and calibration affect how well the attitude is *estimated*, and they do so equally for any of the three representations, since all carry the same information.

---

## 8. How the attitude is obtained from sensors

No sensor measures the angles or the quaternion **directly**. The IMU measures the raw material:

- **Gyroscope:** the angular rate ω.
- **Accelerometer:** the acceleration (which includes gravity).

The attitude (quaternion) is **estimated** by fusing these with the magnetometer and GPS in a filter (the EKF on the Pixhawk). This is the "ω → sensors" step of the control pipeline.

Sensor placement:

- **For attitude and ω, location does not matter**: the drone is a rigid body, so every point shares the same orientation and the same ω.
- **For the accelerometer, location does matter**: off the CG it also senses centripetal and tangential accelerations when the drone rotates. Best to place it near the CG or compensate the offset (firmware has parameters for this — **(validar)** the exact names in our firmware docs).
- **For the Vultur:** the IMU goes on the rigid fuselage, not on the tilting parts, and away from motor vibration.

---

## 9. Changes versus my first draft / corrections log

- "Three terms are needed" to express the attitude → they are **three alternative representations**, one is enough.
- Reference frame "attached to the body but with the world's axes" → its **origin** follows the CG, but it is **not attached to the body** and does not rotate with it.
- "ángulos cardenales" → **Cardan angles** (ángulos de Cardano).
- "Using 4 numbers gives latitude and longitude" → the opposite: Cardan angles are the lat/long that breaks; the quaternion is the x,y,z (norm 1) that never breaks. The 4th number is the extra DOF that avoids gimbal lock, not an error correction.
- "The IMU measures the quaternion angles" → the IMU measures **ω (gyro)** and **acceleration (accel)**; the attitude is **estimated** from them, not measured directly.
- "The rotation matrix converts vectors between frames" → correct.
- Thrust example written with `v_b = R_bg · v_g` → that equation goes g → b, the opposite of the example. Thrust (body → NED) uses `v_g = R_gb · v_b`.
- Cardan angles notes were correct. Added from discussion: the order of the rotations matters, and ω is not the derivative of the angles (the part that answers why the attitude is integrated from ω).
- "Sensors make the quaternion more accurate" → accuracy of the estimate does not depend on the representation. The reasons for the quaternion are no singularity, compactness and cheap integration.
