# Conventions

Agreed with the team. If a convention changes, change it here first.

## Frames

- **World frame (NED):** x north, y east, z down. Gravity points along +z.
- **Body frame:** origin at the center of gravity (CG); x toward the nose, y toward the right, z down.

> TODO: add one sentence on which frame each quantity is expressed in (position, velocity, angular velocity, inertia tensor, rotor positions).

## Rotations

- Roll: rotation about the body x axis.
- Pitch: rotation about the body y axis.
- Yaw: rotation about the body z axis.

> TODO: write the positive sense of each rotation (right-hand rule) and the rotation order you use (for example yaw–pitch–roll).

## Tilt angle

- **90°** = hover (front motors pointing up).
- **0°** = cruise (front motors pointing forward).
- Servo range: **0° to 90°**.

> TODO: write the axis the front motors rotate about (in body axes) and the thrust direction vector in body axes as a function of the tilt angle.

## State vector

> TODO: write the order of your states (position, velocity, attitude, angular rate) and the dimension of each block.

## Units

> TODO: state the unit system (SI) and the angle unit used inside the code (rad or deg).

## Parameter status

All values in `params/initialize_project.m` are marked **PROVISIONAL** until they come from the CAD export. Each value also records its source.
