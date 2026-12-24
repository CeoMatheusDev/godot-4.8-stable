# PhysX 3D backend — audit report, Wave 1 (stability)

Scope: `modules/physx/` (≈8.4k lines of module code + 815-line `SCsub`) and the vendored PhysX SDK 5.13
snapshot in `thirdparty/physx/physx/`, as wired into this fork. Wave 1 covers memory ownership,
lifecycle/teardown, concurrency and build integrity. Completeness (Wave 2) and performance (Wave 3)
findings are listed at the end so they are not lost; they are not fixed here.

Method: full read of every module translation unit, the multi-threaded server wrapper
(`servers/physics_3d/physics_physics_server_3d_wrap_mt.*`), `main/main.cpp` server finalize order, and the
PhysX sources that the module calls into (`NpShape`, `ExtExtensions`, `NpScene`). Findings were reproduced
as compile/link evidence where possible (see *Validation*).

Severity: **Critical** = crash / silent wrong simulation / build failure; **High** = resource leak or
data race with realistic triggers; **Medium** = correctness or maintenance defect with a narrow trigger;
**Low** = style/robustness.

---

## 1. Problems found

| # | Severity | Location | Problem | Root cause |
|---|----------|----------|---------|------------|
| 1 | Critical | `modules/physx/SCsub` | The vendored SDK could not link: `ExtExtensions.cpp` (always compiled, `PX_SUPPORT_OMNI_PVD=1`) calls `OmniPvdPxExtensionsSampler::{createInstance,getInstance,destroyInstance,get/setOmniPvdInstance}` and `physx::Ext::OmniPvd*` helpers, but `source/physxextensions/src/omnipvd/*.cpp` was not in the source list. | The file list was transcribed by hand from PhysX's CMake project and the `omnipvd/` subdirectory of `physxextensions` was dropped. |
| 2 | Critical | `PhysXContactModifyCallback::onContactModify` | `pair.actor[i]->userData` was `static_cast` to `PhysXBody3D *`. Areas (`PhysXArea3D`) also store themselves in the actor user data, so any contact-modify pair involving an area shape read a wrong-typed object. | Two different object types share one `userData` slot; the callback assumed "always a body". |
| 3 | Critical | `PhysXPhysicsServer3D::free_body` / `update_joint` | Freeing one body of a joint left `joint->body_a`/`body_b` holding the freed RID. `RID_PtrOwner` recycles RIDs, so the next `body_create()` could silently re-bind the joint to an unrelated body (constraint explosion, or a joint that "works" but pulls the wrong object). | The joint only stored RIDs and treated "body look-up failed" as temporary instead of terminal. |
| 4 | Critical | `~PhysXPhysicsServer3D` | The destructor released nothing: `PxScene`, actors, shapes, joints, the dispatcher and the three callbacks leaked whenever the server was destroyed without an explicit `finish()` (hosts, unit tests, error paths). `finish()` also left `actor_to_body`, `actor_to_area`, `scene_to_space`, `dirty_joints`, `dirty_shapes`, `active_spaces` and `all_spaces` populated. | Teardown lived only in `finish()`; the destructor assumed the engine always calls it and only cleared the singleton. |
| 5 | High | `PhysXPhysicsServer3D::stepping`, `flushing_queries` | Plain `bool`s written by the physics thread inside `step()`/`flush_queries()` and read from the main thread through `is_stepping()`/`is_flushing_queries()`. A data race (UB); a stale `false` makes `prepare_scene()` skip its "not while stepping" guard, so a raycast could query a scene that is being stepped. | Flags were never made atomic. |
| 6 | High | `PhysXPhysicsServer3D::get_process_info` | Walked `active_spaces` and every space's `active_bodies` from the main thread. `PhysicsServer3DWrapMT::get_process_info()` is an unmarshalled passthrough, so with `physics/3d/run_on_separate_thread` this iterated containers the physics thread was mutating. | The query was implemented as a live traversal instead of reading the counters `step()` already maintains. |
| 7 | High | `PhysXSpace3D::debug_contacts` | Written by the stepping thread (`clear()` + `push_back`), read by `space_get_contacts()`/`space_get_contact_count()` from the main thread (unmarshalled). Reallocation mid-read is a use-after-free. | Same missing ownership split as #6. |
| 8 | High | `step_kinematic_body`, `body_set_state(TRANSFORM)` | `pending_kinematics` can outlive the actor (a body that leaves its space keeps its queued entry), and `step_kinematic_body` dereferenced `body->actor` unconditionally → null dereference. `body_set_state(TRANSFORM)` on a kinematic body without a space dereferenced `body->space` → null dereference. | Queues and branches assumed "actor exists" / "space exists" invariants that `body_set_space()` breaks. |
| 9 | High | `physx_globals.cpp` | `PxInitExtensions()` was called only when PVD was connected, while `PxCloseExtensions()` was gated on the same (mutable) pointer. With PVD disabled the extension OmniPVD sampler was never registered (joints never appear in an OmniPVD capture) and the foundation reference count taken by the pair was unbalanced. | Init/teardown condition chosen for PVD only, but `PxInitExtensions()` is required for the OmniPVD extension path as well. |
| 10 | Medium | `PhysXSoftBody3D::find_contacts` | `space->scene->overlap(...)` was dereferenced without checking `server`, `space` or `space->scene`. | Implicit "a stepped soft body is always in an initialised scene" assumption, not enforced in the function. |
| 11 | Medium | `PhysXSimulationFilterCallback::pairFound` | No null-`server` guard, unlike `onContact`/`onContactModify`. A pair found before `init()` (or after `finish()` while a scene is still alive) dereferenced a null pointer. | Inconsistent guard coverage across callbacks. |
| 12 | Medium | `PhysXPhysicsServer3D::free_body` | Joints were detached only through `remove_body_actor()`, which returns early when the body has no actor. A body that was never added to a space kept its joints pointing at a freed body. | Detach call placed inside a function with a narrower precondition. |

Verified and **not** a defect (recorded to avoid re-investigating):

- `contact_events` / `body->contacts` are written from `PxSimulationEventCallback::onContact`, which PhysX
  invokes inside `PxScene::fetchResults()` — i.e. on the stepping thread — and consumed by `step_space()`
  immediately afterwards on the same thread. No cross-thread access exists; no lock is needed.
- `PhysXCompiledLibrary`-style shared ownership does not apply here: `PhysXShape3D`/`PhysXBody3D` are
  `RID`-owned, and every `PxShape`/`PxMaterial` reference taken from user data is released in the same
  function that took it.

---

## 2. Fixes applied

1. **SCsub (build integrity).** Added `source/physxextensions/src/omnipvd/ExtOmniPvdRegistrationData.cpp` and
   `source/physxextensions/src/omnipvd/OmniPvdPxExtensionsSampler.cpp` to `thirdparty_sources`, with a
   comment explaining why they are unconditional. Without them the link has 23 unresolved PhysX symbols;
   with them, zero.
2. **Contact-modify resolution.** `PhysXContactModifyCallback` now owns a `PhysXPhysicsServer3D *server`
   (assigned in the server constructor) and resolves both actors through `body_from_actor()`; null actors and
   null server are skipped. Same guard added to `PhysXSimulationFilterCallback::pairFound`.
3. **Joint lifetime.** `PhysXJoint3D` gained `body_a_missing` / `body_b_missing`.
   `release_joints_for_body()` snapshots the joint set, marks the side whose body died, releases the
   `PxJoint`, drops the joint from `dirty_joints`, and `update_joint()` refuses to build anything for a joint
   with a missing side; `set_joint_bodies()` clears both flags, so re-configuring the joint with a valid body
   works again. `free_body()` now calls `release_joints_for_body()` directly (covers actorless bodies).
4. **Destructor / `finish()`.** `~PhysXPhysicsServer3D()` calls the (now idempotent) `finish()`.
   `finish()` clears every registration container, resets `stepping`/`flushing_queries`/`doing_sync`, and
   prints `ERR_PRINT` if `space_owner.get_rid_count() > 0` after teardown instead of hiding a leak.
5. **Atomic step flags.** `stepping` and `flushing_queries` are `SafeFlag`; `is_stepping()`/`is_flushing_queries()`
   use `is_set()`, `step()`/`flush_queries()` use `set()`/`clear()`.
6. **Process info.** `get_process_info()` returns `monitor_active_bodies` / `monitor_collision_pairs`, which
   `step()` fills from the new `_count_active_objects()` / `_count_collision_pairs()` helpers. No container is
   traversed off the physics thread any more.
7. **Debug contacts.** `step_space()` collects contact positions into a local `Vector<Vector3>` and publishes
   them with one `MutexLock`-guarded assignment at the end of the step; `space_get_contacts()` /
   `space_get_contact_count()` take the same `PhysXSpace3D::debug_contacts_mutex`.
8. **Kinematic transforms.** `step_kinematic_body()` returns early when the actor is gone or the transform is
   no longer dirty (and clears the flags); `body_set_state(TRANSFORM)` applies the pose directly for a
   kinematic body that is not in a space instead of dereferencing `body->space`.
9. **Extension init.** `physx_initialize()` always calls `PxInitExtensions(*physics, pvd)` and records the
   result in `physx_extensions_initialized`; `physx_deinitialize()` calls `PxCloseExtensions()` exactly when
   that flag is set, before `physics->release()` and before the OmniPVD object is released.
10. **Soft-body query guards.** `PhysXSoftBody3D::find_contacts()` returns early when the server, the space or
    the space's scene is missing.

Files changed: `modules/physx/SCsub`, `physx_globals.cpp`, `physx_physics_server_3d.{h,cpp}`,
`physx_soft_body_3d.cpp`, `tests/scene/test_physx_physics_server_3d.cpp`, `README.md`.

### Behaviour that intentionally did not change

- A joint whose body is freed still exists as a RID and reads back its stored parameters; it simply never
  produces a constraint again until its bodies are set again. This matches Godot's "freeing a body does not
  free joints" contract but removes the silent re-binding.
- `get_process_info()` now reports values from the last completed step. Before the first step it reports 0,
  which is what the engine's stats display shows anyway.
- `info` for `INFO_ISLAND_COUNT` remains 0 (PhysX does not expose solver islands).

---

## 3. Tests

Added to `tests/scene/test_physx_physics_server_3d.cpp` (now 50 cases):

- `A joint never rebinds to a body that recycles a freed RID` — pins a dynamic body with a static anchor,
  frees the anchor, creates a replacement (the RID owner recycles the freed RID), asserts the body falls,
  then re-creates the joint against the replacement and asserts it holds again.
- `Process info reports the counters of the last completed step` — two falling bodies in an active space,
  one step, then asserts `INFO_ACTIVE_OBJECTS >= 2` and that `INFO_COLLISION_PAIRS` is readable.

Both compile cleanly (`-fsyntax-only`, full engine include set). They were **not executed**: this sandbox has
no `scons`, no prebuilt `bin/`, 2 cores and 3 GB RAM, which is far below what a Godot 4.8 + vendored PhysX
build needs. Commands to run them on a real machine:

```bash
scons platform=linuxbsd target=editor tests=yes -j"$(nproc)"
./bin/godot.linuxbsd.editor.x86_64 --test --test-case="*PhysX*"
```

---

## 4. Validation performed

Environment: `g++ 13` only (no SCons, no clang, no prebuilt engine, no CUDA). Validation therefore targeted
the parts that do not need a full engine build.

1. **Every module TU compiles** (`-std=c++17 -Wall -Wextra -fsyntax-only`, full engine include set plus the
   generated headers): `physx_physics_server_3d`, `physx_direct_space_state_3d`, `physx_direct_body_state_3d`,
   `physx_soft_body_3d`, `physx_globals`, `physx_project_settings`, `register_types` — 7/7 clean, no warnings.
2. **Every vendored CPU TU compiles**: the 454 non-GPU, non-Windows entries of `thirdparty_sources` were
   compiled with `-O0 -std=c++14 -fno-exceptions -fno-rtti` and the module's defines — 454/454 succeeded.
   The 61 entries that did not compile are exactly the ones the `SCsub` only adds for `physx_gpu=yes`
   (`Pxg*`, `cudamanager`) or `platform == "windows"` (`FdWindows*`), which is correct for a Linux CPU build.
3. **Source-list audit (symbol level).** Defined and undefined symbols of all 454 objects were collected with
   `nm` and cross-checked. Before the fix: 23 unresolved PhysX-internal symbols, all `OmniPvdPxExtensionsSampler`
   / `physx::Ext::OmniPvd*` (i.e. the module could not link). After the fix: 0 unresolved PhysX-internal
   symbols; the only unresolved names left are libc/libm/libstdc++/pthread symbols.
4. **Module → SDK boundary.** The 7 module objects were added to the same symbol audit: 0 unresolved
   `physx::*` symbols.

Not validated here (needs the real build environment): runtime behaviour of the two new tests, TSan/ASan runs,
Windows/macOS/Android/iOS builds, and the GPU (`physx_gpu=yes`) configuration.

---

## 5. Open findings for the next waves (not fixed)

Wave 2 — completeness / correctness:

- Area and trigger pairs are removed by the simulation filter shader, so `onTrigger` never fires; area
  monitoring relies on polling `PxScene::overlap` after each step (`compute_area_overlaps`). This works but
  costs a query per area per step.
- `space_set_param()` ignores most `PhysicsServer3D::SpaceParameter` values (only gravity/damping/solver
  settings are honoured); the rest silently no-op.
- `body_set_state(TRANSFORM)` with a scaled basis rebuilds every joint, shape and mass property instead of
  applying the scale incrementally — correct but O(shapes + joints) per call.
- `PhysXDirectBodyState3D` applies impulses/forces immediately instead of buffering them for the next step,
  so the order of `apply_impulse` vs. `integrate_forces` callbacks is observable.
- Ray results keep the raw `PxTriangleMesh` triangle indices (`getTrianglesRemap()` is not applied), and
  `intersect_point` is emulated with a 0.001-radius sphere.
- `PhysXSoftBody3D` is a custom PBD solver, not PhysX FEM soft bodies: no aerodynamic drag model, no
  `SoftBody3D` `pinned_points` pressure model parity, and self-collision is spatial-hash based.

Wave 3 — performance:

- `step_space()` recomputes gravity/wind area overlaps for every body every step (`apply_area_override` per
  area) instead of caching per-area membership between steps.
- No cooked-geometry cache: identical `ConcavePolygonShape3D` data is cooked again per resource load
  (`PxCookTriangleMesh` is not memoised on the shape data).
- `refresh_dirty_shapes()` detaches and re-releases every shape of a body when one attachment changes.
- Dispatcher configuration is fixed at init (`dispatcher_threads`, restart required); there is no adaptive
  worker count and no `PxPvdSceneClient` gating for release builds.

Wave 4 — tooling/documentation:

- No PhysX-specific debug panel (contacts, sleep state, joint frames); the three custom monitors are the only
  introspection.
- The `README` feature tables are manual; they should be generated from the metadata the module already
  exports.

---

# Wave 2 — completeness

Wave 2 asks whether every feature Godot's `PhysicsServer3D` exposes behaves the way the engine expects, not
whether the entry point exists. Two checks were run first:

- **API surface:** all 133 virtual functions of `PhysicsServer3D` are implemented (0 pure virtuals missing,
  0 empty or placeholder bodies across the 253 definitions in `physx_physics_server_3d.cpp` and the direct
  body/space state and soft-body classes). The only "missing" name is the base class helper
  `_body_test_motion`, which the module satisfies through `body_test_motion`.
- **Parameter coverage:** all 12 `BodyParameter` and 14 `AreaParameter` values are handled; all 8
  `SpaceParameter` values are stored, 6 of them reach PhysX.

## 1. Problems found and fixed

| # | Severity | Location | Problem | Root cause |
|---|----------|----------|---------|------------|
| 1 | High | `PhysXPhysicsServer3D::apply_body_sleep_threshold` | `SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD` was never read: only the module setting `physics/physx_3d/sleep_angular_threshold` was, so `physics/3d/sleep_threshold_angular` (and a script calling `space_set_param`) had no effect on bodies. | The sleep code was written against the module's own settings and never consulted the space parameters that `space_create()` had already filled in. |
| 2 | High | same | `SPACE_PARAM_BODY_TIME_TO_SLEEP` (`physics/3d/time_before_sleep`) was mapped to `PxRigidDynamic::setStabilizationThreshold()`, which is a *kinetic energy* threshold and only has an effect when `PxSceneFlag::eENABLE_STABILIZATION` is set — this backend never sets it. The parameter therefore did nothing at all. | A time in seconds was passed to a parameter that takes an energy, and the scene flag that would have made that parameter meaningful was not enabled. |
| 3 | Medium | `PhysXPhysicsServer3D::space_set_param` | Changing the angular threshold or the time before sleep did not re-apply anything to the bodies of the space (only the linear threshold did). | The re-apply branch listed one of the three sleep parameters. |
| 4 | Medium | `docs` (`modules/physx/README.md`) | The README claimed both sleep parameters were "forwarded to `setSleepThreshold` and `setStabilizationThreshold`", which described behaviour that did not exist. | Documentation written ahead of the code. |

### Fixes

1. `apply_body_sleep_threshold()` now reads the three space parameters and combines them the only way PhysX
   allows: since one mass-normalized kinetic energy threshold has to cover both Godot thresholds, the larger
   of the linear and angular speeds decides the energy (`0.5 * v²`). `can_sleep == false` keeps
   `setSleepThreshold(0)` — no kinetic energy can be below zero, which is PhysX's way of saying "never sleep".
2. "Time before sleep" drives `PxRigidDynamic::setWakeCounter()`: the actor stays awake for that long after
   its last interaction, then the energy test above can put it to sleep. This is the closest per-actor
   control PhysX offers and is documented as an approximation. The meaningless `setStabilizationThreshold()`
   call is gone.
3. The module settings `physics/physx_3d/sleep_angular_threshold` and `physics/physx_3d/sleep_time_before_sleep`
   are now explicit overrides: `0` (their new default) means "use the space parameter". Previously
   `sleep_time_before_sleep` defaulted to `0.5` and took precedence over `physics/3d/time_before_sleep` while
   having no runtime effect, so nothing depended on the old default.
4. `space_set_param()` re-applies the sleep thresholds for all three parameters, and the README now describes
   what the code actually does.

New test: `Angular and time-before-sleep space parameters reach PhysX` — four spaces in zero gravity check
that (a) a body translating at 3 m/s sleeps once the angular threshold is raised to 10, (b) the same body with
the default thresholds stays awake, (c) a motionless body stays awake when the time before sleep is 5 s, and
(d) sleeps when it is 0.05 s.

## 2. Re-audited and found correct (Wave 1 backlog entries that were wrong)

These were listed as open findings in the first pass. Reading the code again showed the implementation is
already correct; they are recorded here so nobody "fixes" working code later.

- `space_set_param()` is **not** a no-op stub: it stores every parameter, applies contact offsets
  (`setContactOffset`/`setRestOffset`) to all shapes of the space, re-applies solver iterations and sleep
  thresholds to all bodies, and documents the two parameters PhysX cannot express
  (`SPACE_PARAM_CONTACT_RECYCLE_RADIUS`, `SPACE_PARAM_CONTACT_DEFAULT_BIAS`).
- Ray results **do** map the triangle index through `PxTriangleMesh::getTrianglesRemap()` (and divide by two
  for double-sided meshes, matching the doubled index list built during cooking). Cooking keeps the remap
  (`suppressTriangleMeshRemapIndex` is left at its default of `false`).
- `intersect_point()` emulates a point query with a 0.001-radius sphere. PhysX has no point query; the
  epsilon is smaller than any Godot shape tolerance, so the result set matches the engine's expectations.
- `PhysXDirectBodyState3D` applying impulses and forces immediately matches what Godot's own backends do
  (`apply_impulse` on a body state is immediate there as well), so the ordering versus `_integrate_forces`
  is the same as the reference implementation.

## 3. Open gaps (Wave 2 remainder, documented not implemented)

- **Area/trigger detection** works by polling `PxScene::overlap()` after every step
  (`compute_area_overlaps()`), because `PhysXSimulationFilterCallback::pairFound()` suppresses any pair that
  does not have a body on both sides — so PhysX never reports trigger pairs and
  `PhysXSimulationEventCallback::onTrigger()` can never fire (now documented in the header instead of looking
  like an oversight). Moving to native trigger pairs requires: emitting `PxPairFlag::eTRIGGER_DEFAULT` for
  area pairs in the filter shader, translating `PxTriggerPair` events into `pending_area_events`, and
  rebuilding the per-body gravity/wind override sets from those events instead of from overlap sets. That is
  a focused, testable change but it rewrites the area monitoring path, so it needs a test round first
  (`tests/scene/test_physx_physics_server_3d.cpp` covers deferred area callbacks today).
- `PxController` for `CharacterBody3D`: `body_test_motion()` is implemented with sweeps; there is no
  `PxControllerManager`. Behind a project setting this would be a separate motion path, not a bug fix.
- Vehicle SDK (`VehicleBody3D` uses the raycast model), articulations (`PxArticulationReducedCoordinate` has
  no Godot counterpart) and `INFO_ISLAND_COUNT` (PhysX does not expose solver islands) stay as documented
  limitations.

### Validation (Wave 2)

- All 7 module TUs plus the extended test file compile cleanly with `-fsyntax-only -Wall -Wextra` (full engine
  include set). The vendored SDK was not touched in Wave 2.
- The new test was **not executed** (no SCons/engine binary in this sandbox); the commands are the same as in
  §4 of the Wave 1 report.
