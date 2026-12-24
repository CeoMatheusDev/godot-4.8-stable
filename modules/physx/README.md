# PhysX physics backend (Godot 4.8 module)

This module implements the Godot 3D physics server interface
(`PhysicsServer3D`) on top of the NVIDIA PhysX SDK 5.13 (vendored in
`thirdparty/physx`). It is the only 3D physics engine in this build and is
the default (`physics/3d/physics_engine` hint: `DEFAULT,PhysX,Dummy`).

## What is implemented

### Shapes (PhysicsShape3D / direct space state queries)
- Box, sphere, capsule (axis aligned with Godot's Y), cylinder, convex mesh
  (cooked via PhysX convex cooking), triangle mesh, heightfield, plane.
- Shapes attached to bodies and areas with transforms, scale and disabled
  flags. Scale is applied to the geometry; non-uniformly scaled spheres and
  capsules are approximated by a convex hull.
- The shape margin and custom solver bias are stored only. As in the other
  Godot backends, the margin does not change the size of a shape.
- Triangle meshes collide on the front of their faces (clockwise winding), and
  also on the back with `backface_collision`.
- Heightfields are centered on the shape. Heights that are not a number (`NAN`)
  make holes.
- Convex hulls are cooked with tolerant retries (plane shifting, quantized
  input). A hull that still cannot be cooked is reported with an error and the
  shape is disabled; no bounding-box substitute is used.

### Bodies (PhysicsBody3D)
- Static, kinematic (driven via `setKinematicTarget`) and rigid bodies.
- Mass/inertia (from shape volume or explicit values), center of mass,
  friction/restitution (including rough and absorbent materials), collision
  layer/mask, collision priority (only used by `body_test_motion`),
  user flags, CCD, sleep flags, axis locks, linear/angular velocity, gravity
  scale, damping, constant forces/torques, impulse/force application,
  max contacts reported and contacts depth threshold, collision exceptions.
- One matching mask is enough for two bodies to collide. A body whose mask does
  not include the layer of the other one is not affected by the collision.
- Constant velocities of static and kinematic bodies (conveyor belts).
- Body states (transform, velocities, sleeping) and force/state integration
  callbacks. The callbacks only run for bodies that were simulated.

### Areas (PhysicsArea3D, triggers)
- Static actors with trigger shapes; gravity and damping overrides are applied
  in descending priority order with Godot's combine/replace stop semantics.
- Directional and point gravity (including inverse-square point falloff),
  per-area transforms, monitorability, and body/area overlap callbacks. Callback
  delivery is deferred to `flush_queries()` so it runs on the main thread.

### Queries (PhysicsDirectSpaceState3D)
- Ray, point and shape overlap queries, `cast_motion`, `collide_shape`,
  `rest_info` and `get_closest_point_to_object_volume`.
- Margins and contact points come from the PhysX contact generation
  (`PxGenerateContacts`), so they work for every combination of shapes except
  for pairs of planes, triangle meshes and heightfields.
- `body_test_motion` (`CharacterBody3D`, `AnimatableBody3D` and
  `move_and_collide`) recovers from overlaps, casts the shapes and reports the
  contacts, following the other Godot backends. Separation rays are supported.

### Soft bodies (SoftBody3D)
- PhysX only simulates deformable bodies on the GPU, so
  `physx_soft_body_3d.cpp` has a position based solver that runs on the CPU.
- Links (stretching and bending), pressure, damping, pinned points, forces and
  impulses, area gravity and wind.
- Contacts with every shape of static, kinematic and rigid bodies, with friction
  and impulses in both directions. Rays can hit soft bodies.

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
- Changing the parameters of a joint updates the existing PhysX joint. It is only
  created again when its bodies or its position change.

### Tests
- `tests/scene/test_physx_physics_server_3d.cpp` covers queries, body motion,
  bodies, areas, contacts, shapes and joints.

## Known limitations (loose ends)

These are intentionally not implemented in this MVP; they remain stored in
Godot-side state where the corresponding Godot API exists:

- **Soft bodies** do not collide with themselves or with other soft bodies. Only
  their points collide, not the faces between them. The drag coefficient is
  stored only, as in the other Godot backends, and shape queries ignore them.
- **Vehicles** and **articulations** of the PhysX SDK: no integration.
- **Character controllers** (`PxController`): not used; CharacterBody3D
  uses `test_motion` instead.
- **Solver iterations** (`SPACE_PARAM_SOLVER_ITERATIONS`) set the position
  iterations of every dynamic and kinematic actor. Velocity iterations keep the
  PhysX default of 1.
- **Contact offsets** map `SPACE_PARAM_CONTACT_MAX_SEPARATION` to the shape
  contact offset and `SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION` to the
  negated shape rest offset. Changing these parameters updates existing shapes.
- The contact recycle radius and the default contact bias are stored only:
  PhysX has no direct equivalents. The angular sleep threshold and the time
  before sleep are stored only, too. Non-default values produce a warning.
  Impacts slower than 1 m/s do not bounce.
- Contact forces between bodies ignore the **collision priority**.
- Joint limit softness/bias/damping and PinJoint bias/damping/impulse clamp
  are stored but not forwarded to PhysX limit springs. Godot's softness values
  are dimensionless factors without a direct conversion to PhysX stiffness and
  damping; a physical model is needed first. Unsupported values now produce a
  warning when set.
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
- `physics/physx_3d/dispatcher_threads` is listed in the basic Project Settings
  and marked as requiring a restart because the dispatcher is created during
  physics server initialization.
