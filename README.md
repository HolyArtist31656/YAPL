# YAPL — Yet Another Pathing Library

A WPILib 2027 (Java 25) 3-layer composable pathfinding, path-following, and close-in alignment library built with the YASS split-artifact architecture:

* **`yapl-core`**: Zero-dependency pure state-machine motion engine (`YaplMotionController`), zero-alloc flat `BitSet` Theta\* global pathfinder, BLine-inspired geometric polyline follower with `t_ratio` projection handoff, 6328/4146-inspired polar close-in aligner, closed-form CBF dynamic obstacle filter, alliance flipper, and AdvantageScope NT4 telemetry.
* **`yapl-commands2`**: Thin WPILib Commands v2 wrapper (`YaplCommands2`).
* **`yapl-commands3`**: Thin WPILib Commands v3 wrapper (`YaplCommands3`) with safe `onCancel` motor-zero cleanup.

## Documentation

Docs live under `docs/` using the YASS-standard `docs/gitbook-docs.yaml` 4-space layout (`home`, `documentation`, `api-reference`, `changelog`).

## License

LGPL-3.0-or-later.
