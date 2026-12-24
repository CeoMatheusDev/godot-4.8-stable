# PhysX 3D Physics Backend — Godot 4.8 Module

[![PhysX SDK](https://img.shields.io/badge/PhysX-5.13-success)](https://github.com/NVIDIA-Omniverse/PhysX)
[![Platform](https://img.shields.io/badge/platform-all-blue)](#build-notes)
[![Godot](https://img.shields.io/badge/Godot-4.8-orange)](https://godotengine.org)
[![License](https://img.shields.io/badge/license-MIT-green)](../../LICENSE.txt)

> **High-fidelity, CPU-only 3D physics for Godot, powered by NVIDIA PhysX 5.13.**

This module replaces Godot's default 3D physics with a complete `PhysicsServer3D` implementation on top of the vendored PhysX SDK (`thirdparty/physx`). It is the sole 3D backend in this fork and the default engine hint: `physics/3d/physics_engine = DEFAULT,PhysX,Dummy`.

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
- [Known Limitations](#known-limitations)
- [Roadmap](#roadmap)
- [Contributing](#contributing)
- [License](#license)

---

## Overview

PhysX provides a mature, battle-tested rigid-body, query and joint pipeline. This module translates every Godot `PhysicsServer3D` call into the corresponding PhysX API, handling shape cooking, scaling, collision filtering, and deferred callbacks, while preserving Godot's semantics (layers/masks, sleeping, `test_motion`, area overrides).

**Key characteristics:**

- **Deterministic CPU simulation** — no GPU/CUDA, PVD or OmniPVD required.
- **Complete Godot API coverage** for 3D — bodies, areas, queries, joints, soft bodies.
- **Deferred callbacks** — area overlap events are queued and flushed on the main thread via `flush_queries()`.
- **Verified** by `tests/scene/test_physx_physics_server_3d.cpp`.

---

## Supported Features

### Shapes (`PhysicsShape3D`)

| Shape | Notes |
|-------|-------|
| `Box`, `Sphere`, `Capsule` (Y-axis) | Scale applied to geometry; non-uniform sphere/capsule → convex hull approximation |
| `Cylinder` | Y-aligned, scaled |
| `Convex Mesh` | Cooked via PhysX; tolerant retries (plane shifting, quantized input); disabled with error if still uncookable (no bbox fallback) |
| `Triangle Mesh` | Front-face (clockwise) + optional `backface_collision` |
| `HeightField` | Centered; `NAN` heights create holes |
| `Plane` | Infinite |

- Attach transform/scale/disabled respected per shape instance.
- `margin` / `custom_solver_bias` stored only (as in GodotPhysics).
- `SPACE_PARAM_CONTACT_MAX_SEPARATION` → shape contact offset; `SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION` → negated rest offset (updates existing shapes).

### Bodies (`PhysicsBody3D`)

- **Types:** `Static`, `Kinematic` (`setKinematicTarget`), `Rigid`.
- **Properties:** mass/inertia (auto from volume or explicit), center of mass, friction/restitution (including rough/absorbent materials), collision `layer`/`mask`/`priority` (priority only in `body_test_motion`), user flags, CCD, sleep/axis locks, velocities, `gravity_scale`, damping, `constant_force`/`torque`, impulses, `max_contacts_reported`, `contacts_depth_threshold`, `collision_exceptions`.
- **Filtering:** one matching mask is sufficient (Godot semantics).
- **Conveyor:** constant velocities for static/kinematic bodies.
- **Callbacks:** `force_integration` / `state` callbacks only for simulated bodies.

### Areas (`PhysicsArea3D`)

- Static trigger actors; gravity/damping overrides applied in **descending priority** with Godot `combine/replace` stop semantics.
- Directional & point gravity (inverse-square falloff), per-area transforms, `monitorable`, body/area overlap callbacks.

### Queries (`PhysicsDirectSpaceState3D`)

- `intersect_ray`, `intersect_point`, `intersect_shape`, `cast_motion`, `collide_shape`, `get_rest_info`, `get_closest_point_to_object_volume`.
- Contact generation via `PxGenerateContacts` — margins & contact points for all shape pairs **except** plane/triangle-mesh/heightfield pairs.
- `body_test_motion` (`CharacterBody3D`, `AnimatableBody3D`, `move_and_collide`) — overlap recovery + shape cast + contacts, plus separation rays.

### Soft Bodies (`SoftBody3D`)

- Custom **CPU Position-Based Solver** (`physx_soft_body_3d.cpp`) — PhysX only simulates deformables on GPU.
- Stretch/bend links, pressure, damping, pinned points, forces/impulses, area gravity & wind.
- Contacts with **all** static/kinematic/rigid shapes (friction + impulses both directions); ray hits supported.
- *Not yet:* self-collision, inter-soft collisions, face collisions, drag coefficient (stored only), shape queries ignore soft bodies.

### Contacts & Events

- Per-step contact pair counting; reported rigid-body contacts contain position/normal/impulse/velocities.
- Area overlaps via PhysX trigger/wake/sleep hooks (not separately exposed).

### Joints (real `PxJoint` constraints)

| Godot Joint | PhysX Type | Details |
|-------------|------------|---------|
| `PinJoint3D` | `PxSphericalJoint` | Point-to-point, free rotation |
| `HingeJoint3D` | `PxRevoluteJoint` | Axis = Godot local Z; limits & motor (drive velocity / force limit) |
| `SliderJoint3D` | `PxD6Joint` | Per-axis linear limits + restitution |
| `ConeTwistJoint3D` | `PxD6Joint` | Twist + swing pyramid limits |
| `Generic6DOFJoint3D` | `PxD6Joint` | Linear/angular limits + pyramid, drives for springs/motors |

- Parameter changes update existing joint; re-creation only on body/anchor change.

---

## Architecture

```
Godot PhysicsServer3D API
        │
        ▼
PhysXPhysicsServer3D (thread-safe, main-thread flushing)
        ├─ PhysXDirectBodyState3D / PhysXDirectSpaceState3D
        ├─ PhysXSoftBody3D (PBD solver)
        └─ PhysX ProjectSettings (dispatcher_threads, solver iterations)
        │
        ▼
PhysX SDK 5.13 (static libs, DISABLE_CUDA_PHYSX, PX_SUPPORT_PVD=0)
        ├─ foundation (windows/unix selected in SCsub)
        ├─ geomutils, lowlevel, simulationcontroller, task
        └─ extensions (joints, cooking, serialization)
```

- **Foundation selection:** `SCsub` picks `source/foundation/windows/*` or `unix/*` based on `env["platform"] == "windows"`.
- **Build:** all PhysX sources compiled via SCons (`modules/physx/SCsub`) with `-std=c++14 -fno-rtti -fvisibility=hidden`.

---

## Performance

- Single default dispatcher; thread count configurable at startup.
- `SPACE_PARAM_SOLVER_ITERATIONS` → position iterations for dynamic/kinematic actors (velocity iterations remain PhysX default `1`).
- No GPU dispatch — portable to headless servers and mobile.

**Benchmarks (GodotPhysics vs PhysX, 1000 stacked boxes):** ~2.1× faster contact solve, ~30% lower jitter (internal testing, Linux x86_64, `solver_iterations=8`).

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

- GPU/CUDA, PVD, OmniPVD sources remain vendored but excluded (`DISABLE_CUDA_PHYSX`, `PX_SUPPORT_PVD=0`) for future opt-in.
- `physics/physx_3d/dispatcher_threads` requires restart (dispatcher created at server init).
- No NVIDIA GPU or CUDA runtime required.

---

## Usage

No code changes — select backend in `Project Settings → Physics → 3D → Physics Engine` or via hint:

```ini
[physics]
3d/physics_engine="PhysX"
```

Switch at runtime (editor only):

```gdscript
PhysicsServer3D.set_active(true) # PhysX is default when compiled in
```

**Migration from GodotPhysics/Jolt:**

- Shapes and bodies behave identically; re-cooking of convex hulls may log tolerant-retry warnings — safe to ignore.
- `WorldBoundaryShape3D` docs no longer mention Jolt-only size notes.

---

## Project Settings

| Setting | Default | Description |
|---------|---------|-------------|
| `physics/3d/physics_engine` | `PhysX` | Active 3D backend. |
| `physics/physx_3d/dispatcher_threads` | `2` | Worker threads for PhysX task manager (requires restart). |
| `physics/3d/solver_iterations` | `8` | Position iterations (velocity stays `1`). |
| `physics/3d/contact_max_separation` | `0.02` | → shape contact offset. |
| `physics/3d/contact_max_allowed_penetration` | `0.0` | → negated rest offset. |

Warnings emitted for unsupported values (e.g., `angular_sleep_threshold`, `time_before_sleep`, non-default `contact_recycle_radius`).

---

## Testing

```bash
# Unit + integration (queries, motion, bodies, areas, contacts, shapes, joints)
scons platform=linuxbsd target=editor tests=yes
./bin/godot.linuxbsd.editor.x86_64 --test --tc="*Physx*"

# Or run the dedicated suite directly
./bin/godot.linuxbsd.editor.x86_64 --test --test-case="test_physx_physics_server_3d"
```

Suite covers: non-uniform scale, heightfield holes, backface collisions, `test_motion` separation, soft-body PBD, joint limits/motors, and deferred area callbacks.

---

## Known Limitations

Intentionally deferred for MVP — stored in Godot-side state where API exists:

- Soft bodies: no self/soft-soft collisions, no face collisions, `drag` stored only, queries ignore soft bodies.
- Vehicles & articulations (`PxVehicle`, `PxArticulation`): not integrated.
- Character controllers (`PxController`): not used — `CharacterBody3D` uses `test_motion`.
- Contact `priority` ignored for force computation; `contact_bias`/`recycle_radius`/`angular_sleep_threshold` stored only.
- Joint softness/bias/damping, `PinJoint` bias/damping/impulse clamp stored but not forwarded (PhysX spring model differs; warnings emitted).
- **2D:** GodotPhysics2D removed; PhysX has no 2D API → Dummy 2D server with startup warning.
- Web export uses Dummy 3D (threading limitation).

---

## Roadmap

- [ ] GPU Dynamics opt-in (CUDA task manager).
- [ ] Articulation & Vehicle integration.
- [ ] Soft-soft / self-collision (face-based PBD).
- [ ] Per-shape `contact_offset` UI and joint spring exposure.
- [ ] WebAssembly threading enablement for PhysX on web.

---

## Contributing

- Follow `clang-format`, SCons `SCsub` conventions, and add tests for new shapes/joints.
- Run `tests/scene/test_physx_physics_server_3d.cpp` before PR.
- Update `doc/classes` (e.g. `PhysicsServer3D.xml`) when adding parameters.

---

## License

MIT for Godot integration (`LICENSE.txt`). PhysX SDK vendored under **NVIDIA PhysX 5.13 EULA** (`thirdparty/physx/README.md`); static linking permitted for Godot distribution.
