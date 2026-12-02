# Basalt Relocalization — Design

> Status: RFC. This document describes a design that has not been implemented or validated yet.

## 1. Summary

Add two capabilities to Basalt:

1. **Map persistence** — serialize the map produced by Basalt (keyframes, 3D landmarks, HashBow
   database) to a file, and load it back.
2. **Online relocalization** — after a restart, match the first frames against the saved map, solve
   a 6-DoF pose, and continue VIO in the map's world frame.

The immediate use case is a stable tracking origin for PC VR on Linux: SteamVR's chaperone is
relative to the tracking universe, so a stable origin means the play area does not need to be
redrawn on every session.

## 2. Motivation

Basalt is a visual-inertial odometry system. It does not maintain a persistent map: every process
start creates a new world frame whose origin is the first camera pose. For VR this has a concrete
cost:

- SteamVR stores `chaperone_info.vrchap` relative to the tracking universe.
- A new origin makes SteamVR treat the play area as moved, so the user has to redo Room Setup.
- The same applies to any app-side playspace or boundary that assumes a stable world frame.

A relocalizing VIO fixes this at the source: the world frame is the saved map's frame, not the
first frame's frame.

The problem is general (any Basalt-based XR runtime), but the target hardware is Pimax Crystal
Light/Super through `p3cExtended` (Monado + Rust `pimax_p3c` driver + patched Basalt, 4 fisheye
cameras + IMU).

## 3. Current state of Basalt

Relevant pieces already in the codebase:

| Piece | Location | Notes |
|---|---|---|
| VIO estimator | `include/basalt/vi_estimator/`, `src/vi_estimator/` | Sliding-window visual-inertial BA. |
| Optical flow frontend | `src/optical_flow/`, `include/basalt/optical_flow/` | KLT-style tracking; no descriptors. |
| HashBow | `include/basalt/hash_bow/hash_bow.h` | Bag-of-binary-words; `add_to_database`, `querry_database`. |
| NFR mapper | `include/basalt/vi_estimator/nfr_mapper.h`, `src/mapper.cpp` | Offline mapping, global BA, loop closure. |
| Serialization | `include/basalt/serialization/headers_serialization.h` | Cereal-based archives. |

What is missing:

- No `save_map` / `load_map`.
- No online relocalization: HashBow is used by the offline mapper, not by a running VIO session.
- No descriptor extraction: the frontend tracks points with optical flow and stores patches, not
  repeatable descriptors.

Related upstream discussions:

- Basalt issue #69 — consistent map for single rooms in realtime, explicitly mentions Monado VR and
  drift: <https://gitlab.com/VladyslavUsenko/basalt/-/issues/69>
- Basalt issue #35 — loop closure implementation: <https://gitlab.com/VladyslavUsenko/basalt/-/issues/35>

## 4. Goals and non-goals

### Goals (v1)

- Save a map to disk at shutdown and periodically.
- Relocalize within a few seconds of VIO initialization.
- Publish all poses in the saved map's frame, so the origin is stable across sessions.
- Operate on 4 fisheye cameras + IMU at 90/120 Hz without blocking the VIO thread.
- Keep the change local: a new module plus minimal hooks in the VIO loop and the `pimax_p3c`
  driver.

### Non-goals (v1)

- Multi-map / multi-room switching.
- Real-time loop closure during normal operation.
- Map sharing or cloud sync.
- Replacing the optical-flow frontend.

## 5. Architecture

```
 cameras + IMU
       │
       ▼
 ┌──────────────┐   keyframes    ┌──────────────┐
 │  Basalt VIO  │───────────────▶│   MapStore   │◀── save/load ──▶ map.bin
 └──────┬───────┘                └──────┬───────┘
        │ poses                         │ keyframes + landmarks + HashBow
        ▼                               ▼
 ┌──────────────┐                ┌──────────────┐
 │ pose output  │◀── T_map_w ────│ Relocalizer  │
 └──────────────┘                └──────┬───────┘
                                       │ T_map_cam
                                       ▼
                                ┌──────────────┐
                                │ StateInjector│
                                └──────────────┘
```

Components:

1. **MapStore** — owns the in-memory map and its serialization.
2. **Relocalizer** — HashBow retrieval + 2D-3D matching + PnP.
3. **StateInjector** — converts the relocalized pose into a world-frame offset for VIO output.
4. **Driver integration** — environment variables and FFI in `pimax_p3c`.

The design keeps the VIO estimator untouched where possible. Relocalization produces a rigid
transform `T_map_world`; pose output is `T_map_world * T_world_i`. This avoids re-anchoring the
estimator's internal state and works with the existing sliding-window BA.

## 6. Map format

Binary, little-endian, versioned. Cereal is already a Basalt dependency, so use it for the archive.

```
Header
  magic       "BSLM"
  version     u32
  flags       u32
  num_cams    u32
  num_kfs     u64
  num_lms     u64
  gravity     f32[3]        // world-frame gravity, for floor alignment
  bias_gyro   f32[3]        // last session's gyro bias (initial guess)
  bias_accel  f32[3]        // last session's accel bias
Keyframes[num_kfs]
Landmarks[num_lms]
HashBow
  num_bits    u32
  permutation u16[32]       // word bit permutation used by HashBow
  entries     map<FeatureHash, [(TimeCamId, weight)]>
```

Keyframe:

```
id           u64          // packed TimeCamId: (time_ns << 8) | cam_id
T_wc         7 x f32      // quaternion (x,y,z,w) + translation
timestamp_ns i64
camera_id    u8
num_features u32
features[num_features]
  u, v       f32
  landmark   u64
  orb        32 x u8      // ORB descriptor, optional
  patch      8 x 8 u8     // photometric patch, optional
```

Landmark:

```
id           u64
p_w          3 x f32
num_obs      u32
obs[num_obs]
  keyframe   u64
  u, v       f32
```

Size estimate: 4 cameras × 500 keyframes × 200 features × (32 B ORB + 64 B patch + 8 B ids) ≈ 42 MB,
plus the HashBow index. Acceptable for a local file; pruning keeps it bounded.

## 7. Relocalization pipeline

### 7.1 Trigger

After VIO initialization (scale and IMU state valid), run relocalization on the next N frames
(default N = 10, configurable). Do not block the VIO thread: copy the frame/observations into a
worker queue.

### 7.2 Retrieval

1. Extract ORB descriptors on a fixed grid over each camera image (independent of the optical-flow
   tracks; the flow tracks are not repeatable across sessions).
2. Compute a HashBow vector per camera frame.
3. Query the database with `HashBow::querry_database`, take the top-K keyframes (K = 10–20).
4. Optionally filter by camera id and by rough gravity/roll consistency.

### 7.3 Matching and pose

For each candidate keyframe:

1. Collect the candidate's 3D landmarks visible in the current camera (frustum + distortion check).
2. Match ORB descriptors between the current frame and the candidate keyframe's features.
3. 2D-3D correspondences → PnP with RANSAC (EPnP + refinement).
4. Score by inlier count, reprojection error, and agreement with the VIO's relative motion over the
   last few frames.

Accept when:

- inliers ≥ 20 (per camera) or ≥ 40 across cameras,
- median reprojection error < 2 px,
- the recovered pose is consistent across at least 3 consecutive frames (translation < 5 cm,
  rotation < 2°).

### 7.4 Why ORB in addition to patches

Basalt's frontend stores patches for photometric tracking. Patches are good for refinement but poor
for retrieval and wide-baseline matching. ORB is cheap (1–2 ms per VGA image on CPU), repeatable,
and available in OpenCV (Apache-2.0). The plan is ORB for retrieval/matching and patches for
subpixel refinement.

For fisheye cameras, extract ORB on undistorted images (or on a rectified equirectangular
projection) so descriptors are comparable across viewpoints.

### 7.5 Fallback

If relocalization fails within the timeout (default 10 s):

- start a fresh map (current behavior),
- keep the old map file untouched,
- log the failure with the best candidate score for debugging.

Optional: after a successful fresh session, offer to merge the new map into the old one (phase 3).

## 8. State injection

Basalt's estimator state includes pose, velocity, gyro bias, accel bias, and (for monocular) scale.
The relocalizer returns `T_map_cam`. With the camera-IMU extrinsics `T_cam_imu`:

```
T_map_imu = T_map_cam * T_cam_imu
```

Two implementation options:

**Option A (recommended for v1): output offset.**

- Keep the estimator in its own world frame.
- Publish `T_map_world * T_world_imu`.
- Set `T_map_world = T_map_imu * T_world_imu⁻¹` from the relocalized frame.
- No estimator internals touched; the offset is a single SE3 applied at the output.

**Option B (phase 2): re-anchor.**

- Reset the estimator's world frame and recompute all state in the map frame.
- Better numerical behavior for long sessions, but invasive and fork-sensitive.

Bias handling:

- Store the last session's `bias_gyro` / `bias_accel` in the map header.
- On relocalization, use them as the initial bias guess; let VIO refine.
- If the bias difference is large, treat relocalization as failed (the map may be from a different
  device or a very different temperature).

## 9. Driver integration (`pimax_p3c`)

New environment variables:

| Variable | Meaning |
|---|---|
| `PIMAX_RELOCALIZE=1` | Enable map load + relocalization. |
| `PIMAX_MAP_PATH=...` | Map file path (default `~/.local/share/pimax-p3c/map.bin`). |
| `PIMAX_MAP_SAVE=1` | Save the map on shutdown and periodically. |
| `PIMAX_RELOC_TIMEOUT_MS=10000` | Give up after this many ms. |

FFI boundary: a small C++ shim (`libbasalt_reloc.so`) exposing a C API, called from the Rust driver:

```c
typedef struct RelocContext RelocContext;

RelocContext* reloc_create(const char* map_path);
int  reloc_load(RelocContext* ctx);
int  reloc_query(RelocContext* ctx,
                 const uint8_t* const* images, const int* widths, const int* heights,
                 const double* timestamps, int num_cameras,
                 double out_T_map_cam[7]);
void reloc_save(RelocContext* ctx, const char* map_path);
void reloc_destroy(RelocContext* ctx);
```

The driver applies the returned transform to its pose output. Monado sees a stable
`XR_REFERENCE_SPACE_TYPE_STAGE`; SteamVR's chaperone then stays valid.

Save strategy:

- Atomic write: `map.bin.tmp` → `fsync` → `rename`.
- Periodic save every 5 minutes (configurable), plus on clean shutdown.
- Keep one previous version (`map.bin.bak`) for recovery.

## 10. Milestones

### P0 — offline prototype (2–3 weeks)

- Record a dataset with the existing tools (4 cameras + IMU), two sessions in the same room.
- Run `NfrMapper` on session 1, export a map with the new `MapStore`.
- Offline script: for frames from session 2, run retrieval + PnP, compare against ground truth
  (or against a manually aligned reference).
- Success metric: ≥ 80% of frames within 5 cm / 2° after convergence.

### P1 — online relocalization (4–6 weeks)

- ORB extraction + HashBow database in the VIO loop (worker thread).
- Multi-frame validation and failure fallback.
- Latency: < 2 s from VIO init to first accepted pose (typical room).

### P2 — driver integration (3–4 weeks)

- `libbasalt_reloc.so` + Rust FFI in `pimax_p3c`.
- Env vars, save/load lifecycle, logging.
- End-to-end test: start SteamVR, run Room Setup once, restart everything, verify the chaperone is
  reused without redrawing.

### P3 — optional

- Map update / multi-session merge (pose graph over session keyframes).
- Multi-room map selection by HashBow score.
- Floor/gravity refinement.

## 11. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| ORB not repeatable on Basalt's flow tracks | Retrieval fails | Extract ORB independently on a grid; do not rely on flow tracks. |
| Fisheye distortion hurts ORB matching | Fewer inliers | Undistort or rectilinear resample before extraction. |
| IMU bias mismatch between sessions | Drift after reloc | Store bias in map; reject if difference is large; refine online. |
| Moving objects / lighting changes | False negatives | Multi-frame consistency; fallback to fresh map. |
| Map bloat | Slow load/save | Prune redundant keyframes; cap count; compress patches. |
| Basalt fork divergence (`ultradev/basalt` patches) | Merge conflicts | Keep the module separate; minimal hooks in core; rebase regularly. |
| License | — | Basalt BSD-3, OpenCV Apache-2.0/BSD; compatible. |

## 12. Open questions

1. **Descriptor choice** — ORB (CPU, simple) vs SuperPoint/LightGlue (GPU, better but heavier and
   license-sensitive). Start with ORB; measure.
2. **One map per room or automatic selection?** HashBow score can pick the best map; v1 keeps a
   single map file.
3. **Scale handling** — VIO is metric thanks to IMU, but bias drift can change scale slightly.
   Store scale in the map and compare.
4. **Floor height** — relocalization should also restore gravity/floor alignment; store the
   world-frame gravity vector and the floor plane in the map.
5. **When to save** — periodic saves can catch a crash, but writing 40 MB every 5 minutes may cause
   I/O jitter. Consider incremental saves or a background thread with low priority.

## 13. References

- Basalt: <https://gitlab.com/VladyslavUsenko/basalt>
- Basalt issue #69 (consistent map for VR): <https://gitlab.com/VladyslavUsenko/basalt/-/issues/69>
- Basalt issue #35 (loop closure): <https://gitlab.com/VladyslavUsenko/basalt/-/issues/35>
- HashBow: `include/basalt/hash_bow/hash_bow.h`
- NfrMapper: `include/basalt/vi_estimator/nfr_mapper.h`, `src/mapper.cpp`
- ORB-SLAM3 (relocalization reference): <https://github.com/UZ-SLAMLab/ORB_SLAM3>
- p3cExtended: <https://github.com/DByte308/p3cExtended>
- SteamVR chaperone: `chaperone_info.vrchap`
