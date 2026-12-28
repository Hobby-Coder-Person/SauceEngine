# vphysics_jolt

A drop-in replacement for the IVP-based `vphysics` module built on
[Jolt Physics](https://github.com/jrouwe/JoltPhysics) (MIT, vendored in `../jolt`).

## Building

```
./waf configure --physics=jolt ...   # default stays --physics=ivp
./waf build
```

With `--physics=jolt` the top-level wscript replaces `vphysics` and the
`ivp/...` projects with `jolt` (static library, `../jolt/wscript`) and
`vphysics_jolt` (this folder). The module's waf target is still named
`vphysics`, so the output is `vphysics.dll` / `vphysics.so` in the same install
directory: the launcher and dedicated server load it by that file name.

Both targets are compiled as C++17 (`jolt_cxx17` task-generator feature: drops
the engine's `-std=c++11` and win32 `/arch:SSE`, adds `-std=c++17` /
`/std:c++17` and `/arch:SSE2` on MSVC x86). `memoverride.cpp` and
`filesystem_helpers.cpp` are compiled separately with the engine flags.

Shared Jolt defines (exported by the `jolt` target): `JPH_OBJECT_LAYER_BITS=16`;
`JPH_DEBUG` + `JPH_ENABLE_ASSERTS` in debug builds only. Not defined:
`JPH_DOUBLE_PRECISION`, `JPH_PROFILE_ENABLED`, `JPH_DEBUG_RENDERER`,
`JPH_DISABLE_CUSTOM_ALLOCATOR`. `Jolt/Physics/Hair`, `Jolt/Compute` and
`Jolt/Shaders` are not compiled (GPU-only, unreferenced).

## Exported interfaces

| Interface | Version string | Class | File |
|---|---|---|---|
| IPhysics | `VPhysics031` | `CPhysicsJolt` | main.cpp |
| IPhysicsCollision | `VPhysicsCollision007` | `CJoltCollision` | physics_collide.cpp |
| IPhysicsSurfaceProps | `VPhysicsSurfaceProps001` | `CJoltSurfaceProps` | physics_surfaceprops.cpp |

## Headers (shared contract)

* `jolt_pch.h`: all Jolt includes, then Source includes, then macro cleanup.
  **Every .cpp includes `jolt_internal.h` (or `jolt_pch.h`) first. Never
  include `tier0/memdbgon.h`.**
* `convert.h`: unit, axis and rotation conversions, IVP-space helpers, and the
  body user data to `CJoltObject*` mapping.
* `jolt_layers.h`: object and broad-phase layers, the filters, and the
  query layer filters.
* `jolt_internal.h`: every class declaration, the global accessors, the
  file-ownership table and the global design rules (threading, simulate
  pipeline, deferred deletion).

## Units and conventions

* Jolt runs in **meters with Source axes** (Z-up, x forward, y left). There is
  no axis swap. The Jolt body position is the Source object origin, not the
  center of mass.
* Lengths, positions, velocities and linear impulses are multiplied by 0.0254.
  Angles and angular velocity convert between degrees and radians. Inertia is
  already kg·m² in the Source API (IVP never scaled it). Mass is in kg.
* The angular velocity in `Get/Set/AddVelocity` is in **local** space (an IVP
  quirk that we keep). The torque in `ApplyTorqueCenter` is in world space.
* `.phy` data is in IVP space: `jolt = (ivp.x, ivp.z, -ivp.y)` in meters.

## Architecture

* `CJoltEnvironment` owns one `JPH::PhysicsSystem` and a per-environment
  temp allocator. All environments share one `JPH::JobSystemThreadPool`.
* Each `Simulate(dt)` call runs a fixed number of steps of `GetSimulationTimestep()`:
  `PreStep` (all controllers on the main thread), then
  `PhysicsSystem::Update` (worker threads), then `PostStep` (game events
  dispatched on the main thread).
* During `Update`, only Jolt listeners run. They queue events under a mutex.
  `IPhysicsCollisionSolver::ShouldCollide` is called from
  `OnContactValidate` under `m_SolverMutex`.
* Deleting an object removes the Jolt body right away. The `CJoltObject`
  memory is freed in `CleanupDeleteList()`, and queued events skip objects
  marked `CALLBACK_MARKED_FOR_DELETE`.
* Wheeled vehicles use `JPH::VehicleConstraint`. Each wheel gets a proxy
  no-collide `CJoltObject` because the game expects `IPhysicsObject` wheels.
  Airboats and jetskis use a raycast controller.

## File ownership

| Group | Files |
|---|---|
| core | main.cpp, jolt_layers.cpp, object_pair_hash.cpp, collision_set.cpp |
| collision | physics_collide.cpp, ivp_compact_reader.cpp/.h, physics_trace.cpp, virtual_mesh.cpp, vcollide_parse.cpp |
| environment | physics_environment.cpp, contact_listener.cpp, physics_saverestore.cpp |
| objects | physics_object.cpp, physics_surfaceprops.cpp, physics_friction.cpp |
| constraints/controllers | physics_constraint.cpp, physics_spring.cpp, physics_motioncontroller.cpp, physics_fluid.cpp |
| game-feel | physics_shadow.cpp, physics_player_controller.cpp, physics_vehicle.cpp, physics_airboat.cpp |

The IVP implementation in `../vphysics` is the reference for behavior.
