# PhysX physics backend (Godot 4.8 module)

This module implements the Godot 3D physics server interface
(`PhysicsServer3D`) on top of the NVIDIA PhysX SDK 5.13 (vendored in
`thirdparty/physx`). It is the only 3D physics engine in this build and is
the default (`physics/3d/physics_engine` hint: `DEFAULT,PhysX,Dummy`).

## What is implemented

### Shapes (PhysicsShape3D / direct space state queries)
- Box, sphere, capsule (axis aligned with Godot's Y), cylinder, convex mesh
  (cooked via PhysX convex cooking), triangle mesh, heightfield, plane.
- Margins, custom solver bias (stored; PhysX has no direct equivalent),
  shapes attached to bodies and areas with transforms/disabled flags.
- Convex hulls are cooked with tolerant retries (plane shifting, quantized
  input). A hull that still cannot be cooked is reported with an error and the
  shape is disabled; no bounding-box substitute is used.

### Bodies (PhysicsBody3D)
- Static, kinematic (driven via `setKinematicTarget`) and rigid bodies.
- Mass/inertia (from shape volume or explicit values), center of mass,
  friction/restitution, collision layer/mask, collision priority (stored),
  user flags, CCD, sleep flags, axis locks, linear/angular velocity, gravity
  scale, damping, constant forces/torques, impulse/force application,
  max contacts reported and contacts depth threshold, collision exceptions.
- Body states (transform, velocities, sleeping) and force/state integration
  callbacks.

### Areas (PhysicsArea3D, triggers)
- Static actors with trigger shapes; gravity and damping overrides are applied
  in descending priority order with Godot's combine/replace stop semantics.
- Directional and point gravity (including inverse-square point falloff),
  per-area transforms, monitorability, and body/area overlap callbacks. Callback
  delivery is deferred to `flush_queries()` so it runs on the main thread.

### Queries (PhysicsDirectSpaceState3D)
- Ray, point, shape overlap queries and `cast_motion` (used by
  `CharacterBody3D.test_motion`).
- `collide_shape` inflates box, sphere and capsule query shapes by the query
  margin and reports every overlapping pair without a fixed hit cap. Convex and
  mesh query shapes ignore the query margin (PhysX cannot inflate them).
  Each pair's normal and depth come from PhysX `computePenetration`. The points
  are approximations of the surface points along that normal, not an exact
  contact manifold. If PhysX cannot provide a penetration vector, the points
  fall back to alternating closest-point projections.
- `body_test_motion` via shape casts.
- Collision exception support.

### Contacts and events
- Contact data for reported rigid-body contacts (position, normal, impulse,
  velocities) and per-step contact-pair counting.
- Area overlap callbacks for bodies and monitorable areas; PhysX trigger and
  wake/sleep callback hooks are not exposed separately.

### Joints
Real PhysX constraints are created and simulated:
- `PinJoint3D` → `PxSphericalJoint` (point-to-point, free rotation).
- `HingeJoint3D` → `PxRevoluteJoint` (hinge axis = Godot's local Z; limits
  and motor via drive velocity/force limit).
- `SliderJoint3D`, `ConeTwistJoint3D` and `Generic6DOFJoint3D` → `PxD6Joint`
  (linear limits per axis, angular twist/swing limits, pyramid swing limits,
  drives for springs and motors).
- Joints are rebuilt when configured or when a body actor is (re)created;
  joints referencing a freed body are released with it.

### Tests
- `tests/scene/test_physx_physics_server_3d.cpp` covers joint parameter
  storage for pin/hinge/slider/cone-twist/6DOF, gravity-driven motion, shared
  shape rebinding, main-thread area callbacks, area override priority/totals,
  point-gravity falloff, and character-style motion against an obstacle.

## Known limitations (loose ends)

These are intentionally not implemented in this MVP; they remain stored in
Godot-side state where the corresponding Godot API exists:

- **Soft bodies** (`SoftBody3D`): only state storage (mass, stiffness,
  drag, pressure, damping coefficients, transform, collision layer/mask).
  No deformable volume/surface simulation, no bounds computation, no point
  manipulation (move/pin/impulse/force) or pinning.
- **Vehicles** and **articulations** of the PhysX SDK: no integration.
- **Character controllers** (`PxController`): not used; CharacterBody3D
  uses `test_motion` instead.
- **Solver iterations** (`SPACE_PARAM_SOLVER_ITERATIONS`) set the position
  iterations of every dynamic and kinematic actor. Velocity iterations keep the
  PhysX default of 1.
- **Contact offsets** map `SPACE_PARAM_CONTACT_MAX_SEPARATION` to the shape
  contact offset and `SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION` to the
  negated shape rest offset. Changing these parameters updates existing shapes.
- **Wind** is stored only. Godot's API applies wind only to `SoftBody3D`, and
  soft bodies are not simulated by this module.
- **Collision priority**, the contact recycle radius and the default contact
  bias are stored only: PhysX has no direct equivalents, and PhysX's bounce
  threshold is not exposed to Godot's API.
- Joint limit softness/bias/damping and PinJoint bias/damping/impulse clamp
  are stored but not forwarded to PhysX limit springs. Godot's softness values
  are dimensionless factors without a direct conversion to PhysX stiffness and
  damping; a physical model is needed first.
- Sweep tests for triangle mesh / heightfield shapes are approximate
  (no full triangle/heightfield sweep implementation).
- Transforms with non-uniform scale are orthonormalized.
- **2D**: there is no 2D engine anymore (GodotPhysics2D removed). PhysX has
  no 2D API, so projects without a 2D engine fall back to the Dummy 2D
  physics server (with a warning at startup).

## Build notes

- The PhysX sources are compiled through SCons (`modules/physx/SCsub`).
- GPU/CUDA, PVD and OmniPVD sources are not built; this is a CPU-only
  backend and runs without an NVIDIA GPU or CUDA runtime. GPU Dynamics is not
  wired up as an optional accelerator yet; the corresponding PhysX sources
  remain in `thirdparty/physx` for future opt-in.
- Windows: the SCsub selects the Windows foundation sources
  (`source/foundation/windows/*`), so the module can target Windows when
  building with MSVC/MinGW. This was not verified on this machine.
