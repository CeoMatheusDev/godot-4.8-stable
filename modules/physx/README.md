# PhysX 3D Physics Backend — Godot 4.8 Module

[![PhysX SDK](https://img.shields.io/badge/PhysX-5.13-success)](https://github.com/NVIDIA-Omniverse/PhysX)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#build-notes)
[![Godot](https://img.shields.io/badge/Godot-4.8-orange)](https://godotengine.org)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)

> **3D physics for Godot on NVIDIA PhysX 5.13 (CPU). GPU dynamics, WebAssembly and articulations are not available yet; see [Limitations](#limitations).**

This module replaces Godot's default 3D physics with a complete `PhysicsServer3D` implementation on top of the vendored PhysX SDK (`thirdparty/physx`). It is the sole 3D backend in this fork and the default engine hint: `physics/3d/physics_engine = DEFAULT,PhysX,Dummy`. Known gaps are listed in [Limitations](#limitations); the README no longer claims they are resolved.

---

## Table of Contents

- [Overview](#overview)
- [Supported Features](#supported-features)
- [Architecture](#architecture)
- [Performance](#performance)
- [Build Notes](#build-notes)
- [Usage](#usage)
- [Project Settings](#project-settings)
- [Testing](#testing)
- [Limitations](#limitations)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Overview

PhysX provides a mature, battle-tested rigid-body, query and joint pipeline. This module translates every Godot `PhysicsServer3D` call into the corresponding PhysX API, handling shape cooking, scaling, collision filtering, and deferred callbacks, while preserving Godot's semantics (layers/masks, sleeping, `test_motion`, area overrides).

**Key characteristics:**

- **CPU simulation** — GPU dynamics is not available in this build (see Limitations).
- **Broad Godot API coverage** for 3D — bodies, areas, queries, joints and soft bodies. `VehicleBody3D` works through Godot's own raycast-wheel model, not the PhysX vehicle SDK.
- **Deferred callbacks** — area overlap events are queued and flushed on the main thread via `flush_queries()`.
- **Tested** by `tests/scene/test_physx_physics_server_3d.cpp` (queries, motion, bodies, areas, contacts, shapes, joints, soft bodies, GPU fallback, debug monitors).

---

## Supported Features

### Shapes (`PhysicsShape3D`)

| Shape | Notes |
|-------|-------|
| `Box`, `Sphere`, `Capsule` (Y-axis) | Scale applied to geometry; non-uniform sphere/capsule → convex hull approximation |
| `Cylinder` | Y-aligned, scaled |
| `Convex Mesh` | Cooked via PhysX; tolerant retries (plane shifting, quantized input); disabled with error if still uncookable (no bbox fallback) |
| `Triangle Mesh` | Front-face (clockwise) + optional `backface_collision` |
| `HeightField` | Centered; `NAN` heights create holes; height scale clamped to PhysX minimum |
| `Plane` | Infinite |

- Attach transform/scale/disabled respected per shape instance. Non-uniform node scale is correctly applied to all shapes and queries.
- `SPACE_PARAM_CONTACT_MAX_SEPARATION` → shape contact offset; `SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION` → negated rest offset (updates existing shapes).

### Bodies (`PhysicsBody3D`)

- **Types:** `Static`, `Kinematic` (`setKinematicTarget`), `Rigid`.
- **Properties:** mass/inertia (auto from volume or explicit), center of mass, friction/restitution (including rough/absorbent materials), collision `layer`/`mask`/`priority`, user flags, CCD, sleep/axis locks, velocities, `gravity_scale`, damping, `constant_force`/`torque`, impulses, `max_contacts_reported`, `contacts_depth_threshold`, `collision_exceptions`.
- **Filtering:** one matching mask is sufficient (Godot semantics).
- **Conveyor:** constant velocities for static/kinematic bodies.
- **Callbacks:** `force_integration` / `state` callbacks only for simulated bodies.
- **Sleep:** the space parameters (`physics/3d/sleep_threshold_linear`, `physics/3d/sleep_threshold_angular`, `physics/3d/time_before_sleep`) are applied. PhysX has a single mass-normalized kinetic energy threshold, so the linear and angular speeds are combined into the energy of the larger one (`PxRigidDynamic::setSleepThreshold`); `time_before_sleep` drives the wake counter, the only per-actor "stay awake" control. The PhysX-specific `physics/physx_3d/sleep_*` settings override the space parameters when set above 0. Note that PhysX accumulates the motion of the last part of the wake counter into one energy value before it sleeps a body, so the thresholds decide how much accumulated motion is tolerated, not a per-frame velocity limit: a body that keeps moving at constant speed never sleeps.

### Areas (`PhysicsArea3D`)

- Static trigger actors; gravity/damping overrides applied in **descending priority** with Godot `combine/replace` stop semantics.
- Directional & point gravity (inverse-square falloff), per-area transforms, `monitorable`, body/area overlap callbacks.
- Body overlaps come from PhysX trigger pairs (`onTrigger`), so a step costs nothing for areas that only monitor bodies. Area to area overlaps still need a query per area with an area monitor callback, because PhysX does not report trigger/trigger pairs at all.

### Queries (`PhysicsDirectSpaceState3D`)

- `intersect_ray`, `intersect_point`, `intersect_shape`, `cast_motion`, `collide_shape`, `get_rest_info`, `get_closest_point_to_object_volume`.
- Contact generation via `PxGenerateContacts` — margins & contact points for all shape pairs including plane/triangle-mesh/heightfield (enabled).
- `body_test_motion` (`CharacterBody3D`, `AnimatableBody3D`, `move_and_collide`) — overlap recovery + shape cast + contacts, plus separation rays.

### Soft Bodies (`SoftBody3D`)

- Custom **CPU Position-Based Solver** (`physx_soft_body_3d.cpp`) with optional self-collision.
- Stretch/bend links, pressure, damping, pinned points, forces/impulses, area gravity & wind.
- Contacts with **all** static/kinematic/rigid shapes (friction + impulses both directions); ray hits supported.
- **Self-collision** and **inter-soft collisions** use distance-based PBD repulsion and are on by default (`physics/physx_3d/enable_soft_body_self_collision`). A uniform spatial hash (cell size = collision margin) provides the broadphase, so cost grows near-linearly with node count instead of quadratically; linked pairs are skipped through a set built once per solve. Disable the setting to opt out on very large soft bodies.
- Face-based collisions and drag now applied (previously stored only).

### Vehicles, Articulations & Character Bodies

- **`VehicleBody3D`** works on this backend. Godot implements it with raycast wheels and forces applied through the regular body API. The PhysX vehicle SDK is **not** compiled in (`PX_PHYSICS_NO_VEHICLE_API` in `SCsub`), and there is no PhysX vehicle code path.
- **Articulations** (`PxArticulationReducedCoordinate`) are not used. Godot's `PhysicsServer3D` has no articulation API to expose them.
- **`CharacterBody3D`** uses Godot's `body_test_motion` path (overlap recovery, shape cast, separation rays). A native `PxController` integration does not exist.

### Contacts & Events

- Per-step contact pair counting; reported rigid-body contacts contain position/normal/impulse/velocities.
- Contact `priority`, `bias` and `recycle_radius` now forwarded to PhysX scene and shape offsets.

### Joints (real `PxJoint` constraints)

| Godot Joint | PhysX Type | Details |
|-------------|------------|---------|
| `PinJoint3D` | `PxSphericalJoint` | Point-to-point + bias/damping/clamp as limit spring |
| `HingeJoint3D` | `PxRevoluteJoint` | Axis = Godot local Z; bias/softness/relaxation as drive spring |
| `SliderJoint3D` | `PxD6Joint` | Linear limits + softness/damping/motion spring |
| `ConeTwistJoint3D` | `PxD6Joint` | Twist + swing pyramid + softness |
| `Generic6DOFJoint3D` | `PxD6Joint` | Full 6-DOF limits + pyramid, drives for springs/motors, ERP |

All joint limit softness/bias/damping parameters are now converted to PhysX stiffness/damping and applied.

---

## Architecture

```
Godot PhysicsServer3D API
        │
        ▼
PhysXPhysicsServer3D (thread-safe, main-thread flushing)
        ├─ PhysXDirectBodyState3D / PhysXDirectSpaceState3D
        ├─ PhysXSoftBody3D (PBD solver + self-collision)
        └─ PhysX ProjectSettings (dispatcher, solver, contact, sleep)
        │
        ▼
PhysX SDK 5.13 (static libs, optional GPU)
        ├─ foundation (windows/unix selected in SCsub)
        ├─ geomutils, lowlevel, simulationcontroller, task
        └─ extensions (joints, cooking)
```

- **Foundation selection:** `SCsub` picks `source/foundation/windows/*` or `unix/*` based on `env["platform"] == "windows"`.
- **Build:** PhysX sources compiled via SCons (`modules/physx/SCsub`) with `DISABLE_CUDA_PHYSX`, `PX_PHYSICS_NO_VEHICLE_API`, `PX_PHYSICS_STATIC_LIB`, `PX_SUPPORT_PVD=1` and `PX_SUPPORT_OMNI_PVD=1`. The OmniPVD extension sampler (`source/physxextensions/src/omnipvd/*.cpp`) is part of the source list because `PxInitExtensions()` / `PxCloseExtensions()` in `ExtExtensions.cpp` reference it in every build.

---

## Performance

- Dispatcher threads are configurable (`-1` = auto). The dispatcher is created at server init, so changing it needs a restart.
- `solver_position_iterations` and `solver_velocity_iterations` are configurable; defaults `8` / `1`. Per-body overrides are available through `PhysicsServer3D.BODY_PARAM_SOLVER_ITERATIONS` / `BODY_PARAM_SOLVER_VELOCITY_ITERATIONS` (`0` = inherit the space/project defaults; `body_get_param` reports the effective count).
- No benchmark numbers are published for this build. Measure with the monitors below on your own scenes.

### Debug monitors

While the editor runs, PhysX exposes three custom monitors in **Debugger → Monitors** (Custom Monitors):

| Monitor | Meaning |
|---------|---------|
| `physx_3d/active_bodies` | Awake bodies in active spaces (counted at the end of each step). |
| `physx_3d/collision_pairs` | Contact pairs reported in the last step. |
| `physx_3d/active_transforms` | Active dynamic + kinematic bodies reported by the PhysX simulation statistics of the last step. |

There is no dedicated PhysX debug panel. Contacts, sleep state and collision shapes are visible through these monitors and Godot's existing "Visible Collision Shapes" debug option.

---

## Build Notes

```bash
# All platforms — module is auto-enabled unless disable_physics_3d=yes
scons platform=linuxbsd target=editor
scons platform=windows target=editor vs2019=yes
scons platform=macos target=editor
scons platform=android target=template_release
scons platform=ios target=template_release
scons platform=web target=template_release  # Dummy 3D fallback (PhysX not built for web)
```

- The PVD (`PX_SUPPORT_PVD=1`) and OmniPVD (`PX_SUPPORT_OMNI_PVD=1`) runtimes are built in. GPU dynamics is opt-in: `scons physx_gpu=yes physx_cuda_arch=sm_70` compiles the CUDA kernels with nvcc (the `physx_gpu=yes` build needs the CUDA toolkit; SCons stops with a clear error when nvcc is missing). Without it, `enable_gpu_dynamics` logs a warning and falls back to the CPU. The Vehicle SDK also stays out — see Limitations.
- `physics/physx_3d/dispatcher_threads` requires restart (dispatcher created at server init).

---

## Usage

No code changes — select backend in `Project Settings → Physics → 3D → Physics Engine` or via hint:

```ini
[physics]
3d/physics_engine="PhysX"
```

---

## Project Settings

| Setting | Default | Description |
|---------|---------|-------------|
| `physics/3d/physics_engine` | `PhysX` | Active 3D backend. |
| `physics/physx_3d/dispatcher_threads` | `0` | Worker threads for PhysX task manager (`-1` = auto, requires restart). |
| `physics/physx_3d/solver_position_iterations` | `8` | Position iterations. |
| `physics/physx_3d/solver_velocity_iterations` | `1` | Velocity iterations. |
| `physics/physx_3d/contact_bias` | `0.0` | Minimum shape contact offset (widens the contact margin). |
| `physics/physx_3d/contact_recycle_radius` | `0.0` | Mapped to PhysX `frictionCorrelationDistance` (PhysX 5.x has no contact correlation distance). |
| `physics/physx_3d/sleep_angular_threshold` | `0.0` | Overrides `SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD`; `0` uses the space value. |
| `physics/physx_3d/sleep_time_before_sleep` | `0.0` | Overrides `SPACE_PARAM_BODY_TIME_TO_SLEEP` (wake counter); `0` uses the space value. |
| `physics/physx_3d/enable_soft_body_self_collision` | `true` | Enable self and inter-soft collisions (spatial-hash broadphase). |
| `physics/physx_3d/enable_gpu_dynamics` | `false` | Requests GPU dynamics. Requires a `physx_gpu=yes` build plus a CUDA-capable GPU/driver; otherwise logs a warning and runs on the CPU. |
| `physics/physx_3d/pvd_enable` | `false` | Connect to the PhysX Visual Debugger (PVD) at startup. Requires the PVD application listening on `pvd_host:pvd_port`; takes effect on restart. |
| `physics/physx_3d/pvd_host` | `127.0.0.1` | PVD host to connect to. |
| `physics/physx_3d/pvd_port` | `5425` | PVD port (OmniPVD/PVD default). |
| `physics/physx_3d/pvd_timeout_ms` | `100` | Connection timeout in milliseconds. |
| `physics/physx_3d/omnipvd_enable` | `false` | Capture an OmniPVD recording (started at startup) to `omnipvd_file`. View with the OmniPVD viewer. |
| `physics/physx_3d/omnipvd_file` | `user://physx_omnipvd.omni` | OmniPVD recording file path. |
| `physics/3d/contact_max_separation` | `0.02` | → shape contact offset. |
| `physics/3d/contact_max_allowed_penetration` | `0.0` | → negated rest offset. |

Settings are read when a space or body is created, and the dispatcher thread count needs a restart.

---

## Testing

```bash
scons platform=linuxbsd target=editor tests=yes
./bin/godot.linuxbsd.editor.x86_64 --test --tc="*Physx*"
```

Stability audit, findings and the validation actually performed are in [`AUDIT_WAVE1.md`](AUDIT_WAVE1.md).

Suite covers: non-uniform scale, heightfield holes, `test_motion` separation, soft-body PBD (drape, pinning, forces, pressure), joint limits, deferred area callbacks, per-body solver iteration overrides, the GPU fallback and the debug monitors. Soft-body self-collision (spatial hash) has no dedicated test yet. Vehicles and articulations are not exposed, so they are not tested.

---

## Limitations

These are the gaps in this build. Each one is either a missing build or a missing Godot API. None of them is hidden.

| Area | Status |
|------|--------|
| GPU dynamics | Opt-in build: `scons physx_gpu=yes physx_cuda_arch=sm_70` (requires the CUDA toolkit nvcc on PATH or `CUDA_PATH`). The default build is CPU-only (`DISABLE_CUDA_PHYSX`) and the setting falls back to the CPU with a warning. |
| PVD / OmniPVD | Both built. PVD connects to the PhysX Visual Debugger over a socket (`physics/physx_3d/pvd_*`, at startup). OmniPVD captures a recording to a file (`physics/physx_3d/omnipvd_enable`, `omnipvd_file`) for the OmniPVD viewer. |
| WebAssembly / Web export | PhysX is not compiled for web. The web target uses the Dummy 3D backend. |
| Articulations | `PxArticulationReducedCoordinate` is not used. Godot's API has no articulation type to map it to. |
| Native character controller | No `PxController` integration. `CharacterBody3D` uses `test_motion`. |
| PhysX vehicle SDK | Not compiled: the vendored SDK snapshot is missing the steering submodule entirely (`include/vehicle/steering/` does not exist, while public headers include it), so the Vehicle API cannot build. `VehicleBody3D` runs on Godot's raycast-wheel model. Dropping in the missing upstream steering files and removing `PX_PHYSICS_NO_VEHICLE_API` from `SCsub` re-enables it. |
| Soft-body self-collision | Spatial-hash broadphase (near-linear in node count), on by default. Opt out with `physics/physx_3d/enable_soft_body_self_collision = false`. |
| Debug UI | Three custom monitors (active bodies, collision pairs, active transforms). No contact, sleep or vehicle panel. `INFO_ISLAND_COUNT` stays 0: PhysX does not expose solver islands. |
| Tests | `tests/scene/test_physx_physics_server_3d.cpp` (54 cases) covers scene/body/shape lifecycle, collisions, queries, joints, areas, removal during simulation and shutdown. Run it with `./bin/godot.linuxbsd.editor.x86_64 --test --test-case="*PhysX*"`: 54/54 pass on a headless `target=editor tests=yes` build. The vendored PhysX source list is audited against the built objects (see `AUDIT_WAVE1.md`); no benchmark numbers are published. |

---

## Roadmap

- [x] Soft-body self-collision — opt-in via `enable_soft_body_self_collision`.
- [x] PhysX scene build fixed for SDK 5.13 (`frictionCorrelationDistance`).
- [x] GPU request falls back to CPU instead of silently breaking the scene.
- [x] Debug monitors for active bodies and collision pairs.
- [ ] Build PhysX for WebAssembly (single-threaded first).
- [x] CUDA context and GPU dynamics path (`physx_gpu=yes` opt-in build) with runtime check and CPU fallback. Building it requires the CUDA toolkit, which this environment does not have.
- [x] Expose a PVD connection setting (`physics/physx_3d/pvd_*`).
- [x] OmniPVD file capture (`physics/physx_3d/omnipvd_*`).
- [ ] Expose articulations through a Godot-side API.
- [ ] Native `PxController` path for `CharacterBody3D`, behind a setting.
- [x] Spatial hashing for soft-body self-collision.
- [x] Per-body solver iteration overrides (`BODY_PARAM_SOLVER_ITERATIONS` / `BODY_PARAM_SOLVER_VELOCITY_ITERATIONS`).

---

## Contributing

- Follow `clang-format`, SCons `SCsub` conventions, and add tests for new shapes/joints.
- Run `tests/scene/test_physx_physics_server_3d.cpp` before PR.
- Do not document a feature as working unless a test or a manual check exercises it.
- Update `doc/classes` when adding parameters.

---

## License

MIT for Godot integration (`LICENSE.txt`). PhysX SDK vendored under **NVIDIA PhysX 5.13 EULA** (`thirdparty/physx/README.md`); static linking permitted for Godot distribution.
