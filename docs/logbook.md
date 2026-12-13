# Logbook

One short entry per work session. Newest at the top.

## Entry template

```
### YYYY-MM-DD – short title

**What I did:** ...
**What I learned:** ...
**What failed or confused me:** ...
**Next step:** ...
```

---

### 2026-12-07 – Phase 1, concept 1.1: degrees of freedom and reference frames

> DRAFT written from my handwritten notes. Edit it in your own words before treating it as final.

**What I did:** Read the introduction of Sect. 3.2 (p. 85) and Appendix C.1.1–C.1.3 (pp. 487–488) of Stephan, *Multicopter Flight Control*. Took notes on the six degrees of freedom and on the two reference frames, and drew both frames over a sketch of the Vultur in hover configuration.

- Notes (transcribed and corrected): [`notes/phase1_concept_1-1_notes.md`](notes/phase1_concept_1-1_notes.md)
- Frames drawing:

![Body frame and world frame over the Vultur sketch](notes/phase1_frames_drawing.png)

**What I learned:**

- There are six degrees of freedom: three rotational (roll about the longitudinal axis, pitch about the lateral axis, yaw about the vertical axis) and three translational (north, east, down).
- *Attitude* is how the drone is oriented in space (roll, pitch, yaw). It is not altitude. *Translation* is how the position (north, east, down) and the velocity change.
- The state of the system is attitude, angular rate, position and velocity. The inputs are the forces and torques produced by the propulsion system. The initial state is a separate thing: it is what the integration starts from.
- Body frame (b): origin at the center of gravity, x toward the nose, y toward the right wing, z down. It moves with the drone, and the mass distribution is constant when expressed in it.
- World frame (E, NED): origin at a fixed point on the ground (the takeoff point), x north, y east, z down. Altitude is −z.
- In my drawing both frames have parallel axes: that is the zero-attitude case.

**What failed or confused me:**

- I first opened Appendix B (system theory) instead of Appendix C (coordinate systems). Appendix B is about stability and Lyapunov, so I keep it for Phase 8.
- I mixed up *attitude*, *altitude* and *latitude* at the start.

**Open questions:**

- The mass distribution is constant in the body frame only if the airframe is rigid. With the front motors tilting, the inertia tensor J changes with the tilt angle. Check J at 90°, 45° and 0° when the CAD data arrives, and decide whether to treat J as constant (and state it as a simplification).
- The motor frames (front motors rotating about the tilt axis, rear motor fixed) and their rotation matrices are for Phase 2.

**Next step:** read Sect. 3.2.2 (rotational kinematics, rotation matrix from body to world) and do Task 1 of Phase 1 (free fall in `models/L1_analytical/`).

### 2026-12-13 – Phase 1: free fall, hover and tilt test

**What I did:**
I built three tests in MATLAB. First, free fall, to check how the drone falls and how long it takes to reach the ground (about 3.2 s, from the formula). Second, hover, to check that when the total thrust equals the weight the drone stays in equilibrium and does not lose altitude. Third, a fixed front tilt of 45° with the same thrusts, to see how the thrust splits between lifting and moving forward and to confirm my prediction. I also made the tilt an input of the model and documented the physics behind each line of code in the repo.

**What I learned:**
- The magnitude of a thrust is how much force the motor makes (it comes from the rpm), and the direction comes from the tilt angle.
- Testing a formula with a known case (hover, tilt 0° and 90°) catches errors before trusting it. It showed me a thrust pointing down at hover and an acceleration that gave g instead of 0.
- With the motors tilted and the same thrust, the altitude starts to drop. So in the transition from hover to cruise the drone loses altitude unless the thrust is increased or the wing takes the weight. This suggests that wing lift is key at high speed, but I have not tested it because the wing is not in the model yet.

**What failed or confused me:**
The most frequent mistakes were the signs of −z and +z (up is −z in the body frame, and I first wrote the thrust with +sin τ) and MATLAB syntax (commas instead of semicolons in column vectors, forgetting the `p.` prefix and the `*`, and running a function instead of the script that calls it).

**Next step:**
Read concept 1.3 (rotational dynamics) and get the mass, center of gravity, inertia and rotor positions from the CAD.
