//=============================================================================
// vphysics_jolt - precompiled-style common header.
//
// INCLUDE-ORDER RULE (mandatory for every .cpp in vphysics_jolt):
//
//   1. The FIRST include of every .cpp is "jolt_pch.h" (directly, or through
//      "jolt_internal.h", which includes it first). No system, Source or Jolt
//      header may come before it.
//   2. Jolt headers are only ever included from this file (add new ones here,
//      inside the Jolt block) - never after a Source header. Source defines
//      min/max (valve_minmax_on.h on Windows), Assert, offsetof and, on
//      non-glibc Linux, `nullptr` as macros; Jolt / STL headers parsed after
//      those break.
//   3. NEVER include "tier0/memdbgon.h" in vphysics_jolt. It #defines
//      new/malloc/realloc and breaks Jolt's allocator and placement-new
//      overloads (JPH_OVERRIDE_NEW_DELETE). Memory still goes through the
//      Source allocator: memoverride.cpp is linked into the module and Jolt's
//      default allocator calls malloc/_aligned_malloc.
//   4. Never write `using namespace JPH;` in a header. Source has global
//      Vector, Quaternion, matrix3x4_t, Plane-like names; JPH ones stay
//      qualified (JPH::Vec3, JPH::Quat, ...). Inside a .cpp, after all includes,
//      a using-declaration of individual JPH names is fine.
//   5. min/max: after this header the min/max MACROS are undefined. Use
//      JPH::min/JPH::max, the Source templates Min/Max/Clamp (from
//      tier0/basetypes.h templates) or std::min/std::max with matching types.
//   6. Assert/DevMsg etc. are Source's (tier0/dbg.h). Jolt uses JPH_ASSERT.
//=============================================================================

#ifndef VPHYSICS_JOLT_PCH_H
#define VPHYSICS_JOLT_PCH_H
#ifdef _WIN32
#pragma once
#endif

//-----------------------------------------------------------------------------
// 1) Standard library first (so Source macros never see these headers)
//-----------------------------------------------------------------------------
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <cfloat>
#include <new>
#include <atomic>
#include <mutex>
#include <thread>
#include <vector>
#include <algorithm>
#include <utility>
#include <functional>
#include <unordered_map>
#include <unordered_set>

//-----------------------------------------------------------------------------
// 2) Jolt
//-----------------------------------------------------------------------------
#include <Jolt/Jolt.h>

#include <Jolt/RegisterTypes.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/IssueReporting.h>
#include <Jolt/Core/Memory.h>
#include <Jolt/Core/Reference.h>
#include <Jolt/Core/Mutex.h>
#include <Jolt/Core/StreamWrapper.h>

#include <Jolt/Geometry/AABox.h>
#include <Jolt/Geometry/Plane.h>
#include <Jolt/Geometry/ConvexHullBuilder.h>

#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/PhysicsStepListener.h>
#include <Jolt/Physics/EActivation.h>

#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyID.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyActivationListener.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Body/MassProperties.h>
#include <Jolt/Physics/Body/MotionProperties.h>
#include <Jolt/Physics/Body/MotionType.h>
#include <Jolt/Physics/Body/AllowedDOFs.h>

#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/CollisionGroup.h>
#include <Jolt/Physics/Collision/ShapeFilter.h>
#include <Jolt/Physics/Collision/PhysicsMaterial.h>
#include <Jolt/Physics/Collision/PhysicsMaterialSimple.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollidePointResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#include <Jolt/Physics/Collision/EstimateCollisionResponse.h>

#include <Jolt/Physics/Collision/Shape/Shape.h>
#include <Jolt/Physics/Collision/Shape/SubShapeID.h>
#include <Jolt/Physics/Collision/Shape/ConvexShape.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/TriangleShape.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/DecoratedShape.h>
#include <Jolt/Physics/Collision/Shape/ScaledShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/EmptyShape.h>

#include <Jolt/Physics/Constraints/Constraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/Constraints/MotorSettings.h>
#include <Jolt/Physics/Constraints/SpringSettings.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/PulleyConstraint.h>
#include <Jolt/Physics/Constraints/ConeConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/Physics/Constraints/SixDOFConstraint.h>

#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleController.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>

#include <Jolt/Physics/Character/CharacterVirtual.h>

//-----------------------------------------------------------------------------
// 3) Source headers
//-----------------------------------------------------------------------------
#include <stdio.h>
#include <ctype.h>
#include "tier0/platform.h"
#include "tier0/basetypes.h"
#include "tier0/dbg.h"
#include "tier0/threadtools.h"
#include "tier0/vprof.h"
#include "tier1/interface.h"
#include "tier1/tier1.h"
#include "tier1/utlvector.h"
#include "tier1/utlmap.h"
#include "tier1/utlhash.h"
#include "tier1/utlsymbol.h"
#include "tier1/utlbuffer.h"
#include "tier1/strtools.h"
#include "tier1/KeyValues.h"
#include "mathlib/mathlib.h"
#include "mathlib/vector.h"
#include "mathlib/vector4d.h"
#include "mathlib/polyhedron.h"
#include "datamap.h"
#include "tier0/commonmacros.h"
#include "bspflags.h"
#include "cmodel.h"
#include "gametrace.h"
#include "vcollide.h"
#include "vcollide_parse.h"
#include "vphysics_interface.h"
#include "vphysics/constraints.h"
#include "vphysics/vehicles.h"
#include "vphysics/player_controller.h"
#include "vphysics/friction.h"
#include "vphysics/object_hash.h"
#include "vphysics/collision_set.h"
#include "vphysics/virtualmesh.h"
#include "vphysics/stats.h"
#include "vphysics/performance.h"

//-----------------------------------------------------------------------------
// 4) Macro hygiene after Source headers
//-----------------------------------------------------------------------------
#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif
// basetypes.h turns nullptr into 0 on non-glibc Linux (musl/bionic).
#if defined(nullptr)
#undef nullptr
#endif

// Some tier1 headers (utlmemory.h, utlstring.h, ...) include memdbgon.h and
// memdbgoff.h internally in debug builds. Force the allocation macros off so
// no Source new/malloc remapping leaks into our code (see rule 3 above).
#include "tier0/memdbgoff.h"

#endif // VPHYSICS_JOLT_PCH_H
