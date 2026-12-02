# basalt-relocalization

Map persistence and online relocalization for [Basalt](https://gitlab.com/VladyslavUsenko/basalt) VIO.

**Status: design / RFC — not implemented.**

## Why

Basalt starts a fresh map every session. Its world origin is the pose of the first frame, so every
restart produces a different tracking universe. For VR this is visible: SteamVR's chaperone (play
area) is stored relative to the tracking universe, and a new origin makes SteamVR think the play
area moved, forcing a new Room Setup.

With map save/load and relocalization, a session can resume in the previous world frame. The
origin stays consistent across restarts, and the chaperone can be reused.

The primary target is [p3cExtended](https://github.com/DByte308/p3cExtended): Pimax Crystal
Light/Super on Linux, Monado + `pimax_p3c` + Basalt, 4 fisheye cameras + IMU.

## What this repo contains

- [`DESIGN.md`](DESIGN.md) — architecture, map format, relocalization pipeline, interfaces,
  milestones, risks.

## Scope

In scope (v1):

- Save a Basalt map (keyframes, landmarks, HashBow database) to disk.
- On startup, relocalize the first frames against the saved map.
- Publish poses in the map frame so the origin is stable across sessions.
- Work with 4 fisheye cameras + IMU at 90/120 Hz.

Out of scope (v1):

- Multi-room / multi-map switching.
- Real-time loop closure.
- Changing Basalt's optical-flow frontend.

## License

BSD-3-Clause, matching Basalt.
