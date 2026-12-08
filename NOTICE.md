# NOTICE

## Upstream project

`godot-motion-matching` — motion matching extension for Godot 4.

- Author: Guilherme Sousa
- Source: https://github.com/GuilhermeGSousa/godot-motion-matching
- Copyright (c) 2024 - Guilherme Sousa
- License: MIT, reproduced unchanged in `LICENSE.md`

## This fork

- Source: https://github.com/panfillich/godot-motion-matching
- Copyright (c) 2026 - panfillich
- License: MIT (a derivative of MIT code; the upstream copyright notice in
  `LICENSE.md` is retained verbatim and this notice adds to it, it does not
  replace it)

Modifications relative to upstream base
`96805e30d89df4e4556fc296508b93d486b43671` ("Support looping animations and add
end_margin (#115)"):

- capsule-authoritative character query: character-frame velocity, aim-local
  intent velocity, intent-change detection (0.05 m/s start/stop, 20 deg sector,
  15 % tier) and the last-query snapshot accessor;
- moving-selection state machine: intent-change bypass, same-clip phase
  continuity, same-class phase correction, transitional incumbent/challenger
  steering and class hysteresis with a dwell counter;
- selection visibility and parameter plumbing in the animation node and library.

Files added by this fork carry the fork's own copyright header where a header
applies; upstream source files keep their original headers.