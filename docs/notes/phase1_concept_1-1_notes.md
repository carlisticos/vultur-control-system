# Phase 1 – Concept 1.1: Degrees of freedom and reference frames

> Draft transcribed from my handwritten notes, with conceptual corrections. The last section lists every change with respect to the handwritten version.

**Sources:** J. Stephan, *Multicopter Flight Control*, Springer, 2025: Sect. 3.2 (p. 85) and App. C.1.1–C.1.3 (pp. 487–488).

## 1. Starting the model: degrees of freedom

To build the model of the drone, the first step is to identify its mechanical degrees of freedom (DoF). A rigid body has six: three rotational and three translational. The equations of motion are a system of differential equations derived from Newtonian mechanics.

### 1.1 Rotational degrees of freedom

The three rotations change the orientation of the drone with respect to an inertial reference frame. Table 1 lists each rotation, the axis it turns about and its positive sense, using the team's body axes (x nose, y right, z down).

| Rotation | Axis (body frame) | Positive sense (right-hand rule) |
|---|---|---|
| Roll | Longitudinal axis, x_b | Right wing goes down |
| Pitch | Lateral axis, y_b | Nose goes up |
| Yaw | Vertical axis, z_b | Nose turns to the right |

*Table 1. Rotational degrees of freedom.*

Each rotation is defined about one body axis, so roll, pitch and yaw are tied to x_b, y_b and z_b.

### 1.2 Translational degrees of freedom

The three translations are the changes in position of the drone relative to an inertial reference frame. They are expressed in the world frame as north, east and down.

### 1.3 Position and rate parameters

The motion along each degree of freedom is described by a position-type parameter and a rate-type parameter. Table 2 pairs them.

| Group | Position-type parameter | Rate-type parameter |
|---|---|---|
| Rotation | Attitude (roll, pitch, yaw angles, or a quaternion) | Angular rate ω |
| Translation | Position (north, east, down) | Velocity v |

*Table 2. Position and rate parameters.*

These pairs are what the simulator integrates: the rate is integrated to obtain the position-type parameter.

## 2. State, inputs and solution

- **State:** attitude, angular rate, position and velocity. With three attitude angles the state has 12 numbers (3 + 3 + 3 + 3); with a quaternion, 13.
- **Inputs:** the forces and torques acting on the drone. In the book these come from the propulsion system, as a result of the PWM commands given by the flight control system (FCS). In the Vultur, the aerodynamic forces and moments of the wing and the control surfaces will also enter (Phase 6).
- **Initial state:** it is separate from the inputs. It is the state the integration starts from (for example, the drone at rest at 50 m).
- **Solution:** solving the equations gives trajectories, that is, the state vector along time.

## 3. Attitude and translation

- **Attitude** is how the drone is oriented in space (roll, pitch, yaw). It is not altitude (height above the ground) and it is not latitude.
- **Translation** is the motion of the drone from one place to another: how its position (north, east, down) and its velocity change.

The two groups are linked through these chains:

- Rotation: torques → angular rate ω (rotational dynamics, from the conservation of angular momentum) → attitude (rotational kinematics, which integrates ω; it is not a plain integral of the angles).
- Translation: forces → velocity → position (Newton, m·a = F).

## 4. Reference frames

A coordinate system establishes a reference for the location and the orientation of the drone. Table 3 compares the two frames used in Phase 1.

| Property | Body frame (b) | World frame (E, NED) |
|---|---|---|
| Origin | Center of gravity of the drone | Fixed point on the ground, often the takeoff point |
| x | Along the longitudinal axis, toward the nose | Tangent to the local surface, toward true north |
| y | Completes a right-handed system, toward the right | Completes a right-handed system, toward the east |
| z | Perpendicular to x_b, in the symmetry plane, down | Perpendicular to the surface, down toward the center of the Earth |
| Moves with the drone? | Yes | No, it is fixed to the ground |
| Used for | Attitude, inertia tensor, rotor positions | Position of the drone |

*Table 3. Body frame and world frame.*

Table 3 shows that the body frame describes the drone itself and the world frame describes where the drone is. Some consequences:

- In the body frame the mass distribution of a rigid body does not change in time, which is why the inertia tensor is written there.
- The world frame is treated as inertial: the Earth is considered locally flat and non-rotating because the range and the speed of the drone are small.
- Altitude above the origin is −z, because z points down.
- The position of the world origin does not change the dynamics, only the positions that are reported. The orientation of the axes does matter, because gravity points along +z.
- The book also defines a geodetic frame (g), with the same orientation as the world frame but with its origin at the center of gravity, and uses it for the attitude. In Phase 1, "world NED" is treated as a single frame.

Figure 1 shows both frames over a sketch of the Vultur in hover configuration (front motors up).

![Body frame (red) and world frame NED (green) over the Vultur sketch](phase1_frames_drawing.png)

*Figure 1. Body frame (red) moves with the drone; world frame NED (green) is fixed to the ground. O_b is provisional until the CAD gives the center of gravity.*

In the sketch the axes of both frames are parallel. That is the zero-attitude case: the drone is level and pointing north. When the attitude changes, the frames stop coinciding, and the rotation between them is the subject of the next concept.

## 5. Vultur-specific points to check

- **(validar)** The mass distribution is constant in the body frame only if the airframe is rigid. With the front motors tilting, the inertia tensor J changes with the tilt angle. Compute J at 90°, 45° and 0° when the CAD data arrives and decide whether to treat J as constant.
- Only the front motors rotate (about the tilt axis); the rear motor is fixed. The frames of the motors and their rotation matrices are for Phase 2.
- **(validar)** The CAD axes may not match the body axes (for example, the CAD x axis may run along the wing). Map the CAD frame to the body frame before using any number from it.
- The position of O_b (the center of gravity) comes from the CAD export.

## 6. Changes with respect to the handwritten notes

1. "Input (entrada / valor inicial)": the input is the forces and torques; the initial state is a separate thing (Section 2).
2. World frame origin: the notes say it is the initial point of the flight; the book says it is often chosen there, but any fixed point works (Table 3).
3. z_b: added that it also lies in the symmetry plane and completes the right-handed system.
4. Body frame mass distribution: added that this holds for a rigid airframe and that the tilting front motors break it in the Vultur (Section 5).
5. Added: positive sense of roll, pitch and yaw (Table 1); the 12 or 13 states; the chains torque → ω → attitude and force → velocity → position; the inertial-frame assumption; altitude = −z; the geodetic frame.
6. Reworded "angle of attitude / translational position" as the position and rate pairs of Table 2.
