# vultur-control-system

Dynamic model and control system for the Vultur tri-rotor VTOL UAV (SUAS).

## Status

Current phase: **Phase 1 – rigid-body model (L1, analytical)**.

- Done: concept 1.1 (degrees of freedom and reference frames).
- In progress: concepts 1.2–1.4 and the free-fall script.

<!-- Update this section as you advance through the phases. -->

## About

> TODO (write this yourself, 2–3 sentences): what the Vultur is (tri-rotor VTOL, two front motors that tilt, one fixed rear motor), what competition it is for (SUAS), and what this repository contains.

## Documentation

- [`docs/conventions.md`](docs/conventions.md): frames, rotations, tilt angle, state vector and units. Read this first.
- [`docs/logbook.md`](docs/logbook.md): one short entry per work session.
- [`docs/notes/`](docs/notes/): study notes in Markdown, one file per concept. Current notes:
  - [Phase 1, concept 1.1: degrees of freedom and reference frames](docs/notes/phase1_concept_1-1_notes.md)

## Repository structure

```
vultur-control-system/
├── README.md
├── docs/
│   ├── conventions.md      frames, rotations, tilt angle, state vector, units
│   ├── logbook.md          one short entry per work session
│   └── notes/              study notes (Markdown) and figures
│       ├── phase1_concept_1-1_notes.md
│       └── phase1_frames_drawing.png
├── params/
│   └── initialize_project.m   all model parameters (with status and source)
├── models/
│   └── L1_analytical/
│       ├── drone_dynamics.m
│       └── run_phase1_free_fall.m
└── plots/                  created when the first plot is saved
```

## How to run

> TODO: once the Phase 1 free-fall script works, write here the exact steps to run it (which file to open in MATLAB, what you should see, how to check the result).

## Roadmap

> TODO: one line per phase (see the study route). Mark each as done / in progress / pending.

## References

- J. Stephan, *Multicopter Flight Control*, Springer, 2025: Sect. 3.2 (p. 85) and App. C.1.1–C.1.3 (pp. 487–488).

> TODO: add each new source by section and page. Do not upload copyrighted books or the CAD files to this repository.
