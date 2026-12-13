# vultur-control-system

Dynamic model and control system for the Vultur tri-rotor VTOL UAV (SUAS).

## Status

Current phase: **Phase 1 – rigid-body model (L1, analytical)**.

- Done: concepts 1.1 (degrees of freedom and reference frames) and 1.2 (attitude and rotational kinematics, notes).
- Done: Task 1 (free fall) and Task 2A (rotor thrust with tiltable front motors: hover and 45° tilt tests, translation only).
- Next: concept 1.3 (rotational dynamics) and concept 1.4 (translation and 6-DOF model), then Task 2B (moments and rotation).

<!-- Update this section as you advance through the phases. -->

## About

> TODO (write this yourself, 2–3 sentences): what the Vultur is (tri-rotor VTOL, two front motors that tilt, one fixed rear motor), what competition it is for (SUAS), and what this repository contains.

## Documentation

- [`docs/conventions.md`](docs/conventions.md): frames, rotations, tilt angle, state vector and units. Read this first.
- [`docs/logbook.md`](docs/logbook.md): one short entry per work session.
- [`docs/notes/`](docs/notes/): study notes in Markdown, one file per concept or task. Current notes:
  - [Phase 1, concept 1.1: degrees of freedom and reference frames](docs/notes/phase1_concept_1-1_notes.md)
  - [Phase 1, concept 1.2: attitude and rotational kinematics](docs/notes/phase1_concept_1-2_notes.md)
  - [Phase 1, Tasks 1 and 2A: from the physics to the MATLAB code](docs/notes/phase1_task1-2A_physics.md)

## Repository structure

```
vultur-control-system/
├── README.md
├── docs/
│   ├── conventions.md      frames, rotations, tilt angle, state vector, units
│   ├── logbook.md          one short entry per work session
│   └── notes/              study notes (Markdown) and figures
│       ├── phase1_concept_1-1_notes.md
│       ├── phase1_concept_1-2_notes.md
│       ├── phase1_task1-2A_physics.md
│       └── phase1_frames_drawing.png
├── params/
│   └── initialize_project.m   all model parameters (with status and source)
├── models/
│   └── L1_analytical/
│       ├── drone_dynamics.m          state derivative: weight and rotor thrust
│       ├── run_phase1_free_fall.m    Task 1: free fall vs analytical parabola
│       ├── run_phase1_hover.m        Task 2A: hover, altitude stays constant
│       └── run_phase1_tilt45.m       Task 2A: 45° front tilt vs analytical motion
└── plots/                  figures saved by the run scripts
    ├── phase1_free_fall.png
    ├── phase1_hover.png
    ├── phase1_tilt45_altitude.png
    └── phase1_tilt45_north.png
```

## How to run

> TODO: write here the exact steps to run the Phase 1 scripts (which file to open in MATLAB, from which folder, what you should see, how to check the result). Tip: each `run_phase1_*.m` script adds `params/` to the path by itself and plots the simulation against the analytical result.

## Roadmap

> TODO: one line per phase (see the study route). Mark each as done / in progress / pending.

## References

- J. Stephan, *Multicopter Flight Control*, Springer, 2025: Sect. 3.2 (p. 85), Sect. 3.2.2 (pp. 87–93) and App. C.1.1–C.1.3 (pp. 487–488).

> TODO: add each new source by section and page. Do not upload copyrighted books or the CAD files to this repository.
