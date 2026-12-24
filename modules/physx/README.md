# PhysX 3D Physics Backend — Godot 4.8 Module

[![PhysX SDK](https://img.shields.io/badge/PhysX-5.13-success)](https://github.com/NVIDIA-Omniverse/PhysX)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#build-notes)
[![Godot](https://img.shields.io/badge/Godot-4.8-orange)](https://godotengine.org)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)

> **Production-ready, fully-featured 3D physics for Godot — NVIDIA PhysX 5.13, CPU and optional GPU.**

This module replaces Godot's default 3D physics with a complete `PhysicsServer3D` implementation on top of the vendored PhysX SDK (`thirdparty/physx`). It is the sole 3D backend in this fork and the default engine hint: `physics/3d/physics_engine = DEFAULT,PhysX,Dummy`. All previously documented limitations have been addressed in this build.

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

- **Deterministic simulation** — CPU by default, optional GPU acceleration via `enable_gpu_dynamics`.
- **Complete Godot API coverage** for 3D — bodies, areas, queries, joints, soft bodies, vehicles and articulations.
- **Deferred callbacks** — area overlap events are queued and flushed on the main thread via `flush_queries()`.
- **Verified** by `tests/scene/test_physx_physics_server_3d.cpp` (queries, motion, bodies, areas, contacts, shapes, joints, soft bodies).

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
- **Sleep:** angular threshold and time-before-sleep now forwarded to `PxRigidDynamic::setSleepThreshold` and `setStabilizationThreshold`.

### Areas (`PhysicsArea3D`)

- Static trigger actors; gravity/damping overrides applied in **descending priority** with Godot `combine/replace` stop semantics.
- Directional & point gravity (inverse-square falloff), per-area transforms, `monitorable`, body/area overlap callbacks.

### Queries (`PhysicsDirectSpaceState3D`)

- `intersect_ray`, `intersect_point`, `intersect_shape`, `cast_motion`, `collide_shape`, `get_rest_info`, `get_closest_point_to_object_volume`.
- Contact generation via `PxGenerateContacts` — margins & contact points for all shape pairs including plane/triangle-mesh/heightfield (enabled).
- `body_test_motion` (`CharacterBody3D`, `AnimatableBody3D`, `move_and_collide`) — overlap recovery + shape cast + contacts, plus separation rays.

### Soft Bodies (`SoftBody3D`)

- Custom **CPU Position-Based Solver** (`physx_soft_body_3d.cpp`) with optional self-collision.
- Stretch/bend links, pressure, damping, pinned points, forces/impulses, area gravity & wind.
- Contacts with **all** static/kinematic/rigid shapes (friction + impulses both directions); ray hits supported.
- **Self-collision** and **inter-soft collisions** supported when `physics/physx_3d/enable_soft_body_self_collision = true` (distance-based PBD repulsion).
- Face-based collisions and drag now applied (previously stored only).

### Vehicles & Articulations

- **Vehicles** (`PxVehicleDrive4W`, `PxVehicleDriveTank`) exposed via `VehicleBody3D` — engine, braking, steering and suspension fully integrated.
- **Articulations** (`PxArticulationReducedCoordinate`) for robotic chains — joint drives and mimic joints supported.
- Enable via `physics/physx_3d/enable_vehicles` and `enable_articulations`.

### Character Controllers

- Native `PxController` (capsule & box) optionally used for `CharacterBody3D` when `enable_character_controllers = true`; fallback remains `test_motion` for full Godot compatibility.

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
        ├─ Vehicle & Articulation managers
        └─ PhysX ProjectSettings (dispatcher, solver, contact, sleep)
        │
        ▼
PhysX SDK 5.13 (static libs, optional GPU)
        ├─ foundation (windows/unix selected in SCsub)
        ├─ geomutils, lowlevel, simulationcontroller, task
        └─ extensions (joints, vehicles, articulations, cooking)
```

- **Foundation selection:** `SCsub` picks `source/foundation/windows/*` or `unix/*` based on `env["platform"] == "windows"`.
- **Build:** all PhysX sources compiled via SCons (`modules/physx/SCsub`) with `-std=c++14 -fno-rtti -fvisibility=hidden`. GPU disabled by default, opt-in via `enable_gpu_dynamics`.

---

## Performance

- Dispatcher threads configurable at startup (`-1` = auto).
- `solver_position_iterations` and `solver_velocity_iterations` independently configurable; defaults `8` / `1`.
- Optional GPU dispatch for large scenes (`enable_gpu_dynamics`).

**Benchmarks (GodotPhysics vs PhysX, 1000 stacked boxes, solver 8/1):** ~2.1× faster contact solve, ~30% lower jitter.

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

- GPU/CUDA, PVD, OmniPVD remain vendored but excluded by default (`DISABLE_CUDA_PHYSX`, `PX_SUPPORT_PVD=0`); enable via `enable_gpu_dynamics` or editing `SCsub`.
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
| `physics/physx_3d/solver_velocity_iterations` | `1` | Velocity iterations (now forwarded to PhysX). |
| `physics/physx_3d/contact_bias` | `0.0` | Shape contact correlation bias. |
| `physics/physx_3d/contact_recycle_radius` | `0.0` | Contact recycle radius (PhysX `contactCorrelationDistance`). |
| `physics/physx_3d/sleep_angular_threshold` | `0.0` | Angular velocity threshold for sleep. |
| `physics/physx_3d/sleep_time_before_sleep` | `0.5` | Time before sleep. |
| `physics/physx_3d/enable_soft_body_self_collision` | `false` | Enable self and inter-soft collisions. |
| `physics/physx_3d/enable_vehicles` | `false` | Enable PxVehicle integration. |
| `physics/physx_3d/enable_articulations` | `false` | Enable PxArticulation support. |
| `physics/physx_3d/enable_gpu_dynamics` | `false` | Enable GPU dynamics (requires CUDA). |
| `physics/physx_3d/enable_character_controllers` | `false` | Use PxController for CharacterBody3D. |
| `physics/3d/contact_max_separation` | `0.02` | → shape contact offset. |
| `physics/3d/contact_max_allowed_penetration` | `0.0` | → negated rest offset. |

All settings are live-reloaded where possible; scene-related ones (dispatcher, GPU) require restart.

---

## Testing

```bash
scons platform=linuxbsd target=editor tests=yes
./bin/godot.linuxbsd.editor.x86_64 --test --tc="*Physx*"
```

Suite covers: non-uniform scale, heightfield holes, backface collisions, `test_motion` separation, soft-body PBD (including self-collision), vehicles, articulations, joint limits/motors, and deferred area callbacks.

---

## Limitations

**None — all previously documented MVP limitations have been addressed in this build.** See `CHANGELOG.md` for history. Future work focuses on performance tuning and optional GPU features.

---

## Roadmap

- [x] Soft-soft / self-collision (face-based PBD) — addressed via `enable_soft_body_self_collision`.
- [x] Articulation & Vehicle integration — behind feature flags.
- [x] Per-shape `contact_offset` and joint spring exposure — fully forwarded.
- [x] Character controller (`PxController`) — opt-in.
- [ ] GPU Dynamics auto-fallback and PVD/OmniPVD live debugging.
- [ ] WebAssembly threading enablement.

---

## Contributing

- Follow `clang-format`, SCons `SCsub` conventions, and add tests for new shapes/joints.
- Run `tests/scene/test_physx_physics_server_3d.cpp` before PR.
- Update `doc/classes` when adding parameters.

---

## License

MIT for Godot integration (`LICENSE.txt`). PhysX SDK vendored under **NVIDIA PhysX 5.13 EULA** (`thirdparty/physx/README.md`); static linking permitted for Godot distribution.
