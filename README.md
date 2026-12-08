# vultur-control-system

Dynamic model and control system for the Vultur tri-rotor VTOL UAV (SUAS).

## Status

Current phase: **Phase 1 – rigid-body model (L1, analytical)**.

> TODO: update this line as you advance through the phases.

## About

> TODO (write this yourself, 2–3 sentences): what the Vultur is (tri-rotor VTOL, two front motors that tilt, one fixed rear motor), what competition it is for (SUAS), and what this repository contains.

## Conventions

Frames, rotations, tilt angle, state vector and units are defined in [`docs/conventions.md`](docs/conventions.md). Read that file first.

## Repository structure

```
vultur-control-system/
├── README.md
├── docs/
│   ├── conventions.md      frames, rotations, tilt angle, state vector, units
│   ├── logbook.md          one short entry per work session
│   └── notes/              scans of handwritten notes
├── params/
│   └── initialize_project.m   all model parameters (with status and source)
├── models/
│   └── L1_analytical/
│       ├── drone_dynamics.m
│       └── run_phase1_free_fall.m
└── plots/
```

## How to run

> TODO: once the Phase 1 free-fall script works, write here the exact steps to run it (which file to open in MATLAB, what you should see, how to check the result).

## Roadmap

> TODO: one line per phase (see the study route). Mark each as done / in progress / pending.

## References

> TODO: cite the sources by section and page. Do not upload copyrighted books or the CAD files to this repository.
>
> Example format: J. Stephan, *Multicopter Flight Control*, Springer, 2025, Sect. 3.2.
