//=============================================================================
// vphysics_jolt - Jolt object / broad-phase layer scheme.
//
// OBJECT LAYER (JPH::ObjectLayer, JPH_OBJECT_LAYER_BITS=16 -> uint16)
//   bits  0..3  EJoltLayer category (below)
//   bits  4..15 reserved, must be 0 (future: per-environment collision groups)
//   Use MakeObjectLayer()/GetLayerCategory(); never compare raw values.
//
//   LAYER_STATIC     IsStatic() objects (world, CreatePolyObjectStatic, static spheres)
//   LAYER_MOVING     all dynamic objects. EnableMotion(false) does NOT change
//                    the layer: it switches the body to EMotionType::Static
//                    (bodies are created with mAllowDynamicOrKinematic = true).
//                    Shadow-controlled / player objects are MOVING too.
//   LAYER_DEBRIS     dynamic, collides with STATIC/MOVING/TRIGGER but not
//                    with other DEBRIS. Not reachable from the public API
//                    today; reserved for internal cheap bodies.
//   LAYER_TRIGGER    BecomeTrigger() and fluid volumes. Jolt sensors
//                    (Body::SetIsSensor(true)); overlap only with MOVING/DEBRIS.
//   LAYER_NO_COLLIDE EnableCollisions(false). Pairs with nothing, but stays in
//                    the broad phase so environment traces can still find it
//                    when the caller's filter wants it.
//
// BROAD-PHASE LAYERS
//   BP_NON_MOVING <- STATIC
//   BP_MOVING     <- MOVING, DEBRIS
//   BP_TRIGGER    <- TRIGGER
//   BP_NO_COLLIDE <- NO_COLLIDE
//
// HOW SOURCE FILTERING IS CONSULTED (layers are only the coarse first pass):
//   1. ObjectLayerPairFilterImpl / ObjectVsBroadPhaseLayerFilterImpl (here).
//   2. CJoltContactListener::OnContactValidate (contact_listener.cpp), called
//      by Jolt on WORKER THREADS for each new/uncached body pair:
//        a. reject if either CJoltObject is CALLBACK_MARKED_FOR_DELETE, or
//           CALLBACK_ENABLING_COLLISION vs MARKED_FOR_DELETE (IVP rule),
//        b. reject if the pair is in the environment's disabled-pair set
//           (CJoltEnvironment::m_pDisabledPairs; constraints with
//           "no collide between linked bodies" add pairs here),
//        c. call IPhysicsCollisionSolver::ShouldCollide(obj0, obj1, game0, game1)
//           while holding CJoltEnvironment::m_SolverMutex (game code is not
//           thread safe; the main thread is blocked inside
//           PhysicsSystem::Update so game state cannot change concurrently).
//           Returning RejectAllContactsForThisBodyPair lets Jolt cache it.
//      Collision sets (IPhysics::FindOrCreateCollisionSet) are never read by
//      vphysics itself; the game's ShouldCollide consults them.
//      IPhysicsObject::RecheckCollisionFilter() ->
//      BodyInterface::InvalidateContactCache(bodyID) so step 2 re-runs.
//   3. Environment queries (TraceRay/SweepCollideable) use
//      CJoltTraceLayerFilter (PhysicsTraceType_t) + a JPH::BodyFilter that
//      calls IPhysicsTraceFilter::ShouldHitObject (main thread only).
//=============================================================================

#ifndef VPHYSICS_JOLT_LAYERS_H
#define VPHYSICS_JOLT_LAYERS_H
#ifdef _WIN32
#pragma once
#endif

#include "jolt_pch.h"

//-----------------------------------------------------------------------------
// Object layer categories
//-----------------------------------------------------------------------------
enum EJoltLayer : JPH::ObjectLayer
{
	LAYER_STATIC = 0,
	LAYER_MOVING,
	LAYER_DEBRIS,
	LAYER_TRIGGER,
	LAYER_NO_COLLIDE,

	LAYER_COUNT
};

constexpr JPH::ObjectLayer kJoltLayerCategoryMask = 0x000F;

inline JPH::ObjectLayer MakeObjectLayer( EJoltLayer category )
{
	return JPH::ObjectLayer( category & kJoltLayerCategoryMask );
}

inline EJoltLayer GetLayerCategory( JPH::ObjectLayer layer )
{
	return EJoltLayer( layer & kJoltLayerCategoryMask );
}

//-----------------------------------------------------------------------------
// Broad-phase layers
//-----------------------------------------------------------------------------
namespace JoltBroadPhaseLayers
{
	static constexpr JPH::BroadPhaseLayer BP_NON_MOVING( 0 );
	static constexpr JPH::BroadPhaseLayer BP_MOVING( 1 );
	static constexpr JPH::BroadPhaseLayer BP_TRIGGER( 2 );
	static constexpr JPH::BroadPhaseLayer BP_NO_COLLIDE( 3 );
	static constexpr JPH::uint BP_COUNT = 4;
}

//-----------------------------------------------------------------------------
// Static pair table (used by both filters and by query filters).
//-----------------------------------------------------------------------------
inline bool JoltLayerCategoriesCollide( EJoltLayer a, EJoltLayer b )
{
	switch ( a )
	{
	case LAYER_STATIC:		return b == LAYER_MOVING || b == LAYER_DEBRIS;
	case LAYER_MOVING:		return b == LAYER_STATIC || b == LAYER_MOVING || b == LAYER_DEBRIS || b == LAYER_TRIGGER;
	case LAYER_DEBRIS:		return b == LAYER_STATIC || b == LAYER_MOVING || b == LAYER_TRIGGER;
	case LAYER_TRIGGER:		return b == LAYER_MOVING || b == LAYER_DEBRIS;
	case LAYER_NO_COLLIDE:	return false;
	default:				return false;
	}
}

//-----------------------------------------------------------------------------
// ObjectLayer -> BroadPhaseLayer mapping. One global instance (jolt_layers.cpp)
// shared by every environment: g_JoltBPLayerInterface.
//-----------------------------------------------------------------------------
class BPLayerInterfaceImpl final : public JPH::BroadPhaseLayerInterface
{
public:
	BPLayerInterfaceImpl() = default;

	JPH::uint GetNumBroadPhaseLayers() const override { return JoltBroadPhaseLayers::BP_COUNT; }

	JPH::BroadPhaseLayer GetBroadPhaseLayer( JPH::ObjectLayer inLayer ) const override
	{
		switch ( GetLayerCategory( inLayer ) )
		{
		case LAYER_STATIC:		return JoltBroadPhaseLayers::BP_NON_MOVING;
		case LAYER_MOVING:
		case LAYER_DEBRIS:		return JoltBroadPhaseLayers::BP_MOVING;
		case LAYER_TRIGGER:		return JoltBroadPhaseLayers::BP_TRIGGER;
		case LAYER_NO_COLLIDE:
		default:				return JoltBroadPhaseLayers::BP_NO_COLLIDE;
		}
	}

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char *GetBroadPhaseLayerName( JPH::BroadPhaseLayer inLayer ) const override;	// jolt_layers.cpp
#endif
};

//-----------------------------------------------------------------------------
// ObjectLayer vs BroadPhaseLayer filter (global g_JoltObjectVsBPFilter)
//-----------------------------------------------------------------------------
class ObjectVsBroadPhaseLayerFilterImpl final : public JPH::ObjectVsBroadPhaseLayerFilter
{
public:
	bool ShouldCollide( JPH::ObjectLayer inLayer1, JPH::BroadPhaseLayer inLayer2 ) const override
	{
		using namespace JoltBroadPhaseLayers;
		switch ( GetLayerCategory( inLayer1 ) )
		{
		case LAYER_STATIC:		return inLayer2 == BP_MOVING;
		case LAYER_MOVING:		return inLayer2 == BP_NON_MOVING || inLayer2 == BP_MOVING || inLayer2 == BP_TRIGGER;
		case LAYER_DEBRIS:		return inLayer2 == BP_NON_MOVING || inLayer2 == BP_MOVING || inLayer2 == BP_TRIGGER;
		case LAYER_TRIGGER:		return inLayer2 == BP_MOVING;
		case LAYER_NO_COLLIDE:
		default:				return false;
		}
	}
};

//-----------------------------------------------------------------------------
// ObjectLayer vs ObjectLayer filter (global g_JoltObjectLayerPairFilter)
//-----------------------------------------------------------------------------
class ObjectLayerPairFilterImpl final : public JPH::ObjectLayerPairFilter
{
public:
	bool ShouldCollide( JPH::ObjectLayer inObject1, JPH::ObjectLayer inObject2 ) const override
	{
		return JoltLayerCategoriesCollide( GetLayerCategory( inObject1 ), GetLayerCategory( inObject2 ) );
	}
};

//-----------------------------------------------------------------------------
// Query layer filter for IPhysicsEnvironment::TraceRay / SweepCollideable.
// NO_COLLIDE objects are included for EVERYTHING (IVP traced them too only
// if the game filter accepts; the BodyFilter makes the final decision).
//-----------------------------------------------------------------------------
class CJoltTraceLayerFilter final : public JPH::ObjectLayerFilter
{
public:
	explicit CJoltTraceLayerFilter( PhysicsTraceType_t type ) : m_type( type ) {}

	bool ShouldCollide( JPH::ObjectLayer inLayer ) const override
	{
		const EJoltLayer c = GetLayerCategory( inLayer );
		switch ( m_type )
		{
		case VPHYSICS_TRACE_STATIC_ONLY:		return c == LAYER_STATIC;
		case VPHYSICS_TRACE_MOVING_ONLY:		return c == LAYER_MOVING || c == LAYER_DEBRIS;
		case VPHYSICS_TRACE_TRIGGERS_ONLY:		return c == LAYER_TRIGGER;
		case VPHYSICS_TRACE_STATIC_AND_MOVING:	return c == LAYER_STATIC || c == LAYER_MOVING || c == LAYER_DEBRIS;
		case VPHYSICS_TRACE_EVERYTHING:
		default:								return true;
		}
	}

private:
	PhysicsTraceType_t m_type;
};

// Broad-phase counterpart of CJoltTraceLayerFilter.
class CJoltTraceBroadPhaseFilter final : public JPH::BroadPhaseLayerFilter
{
public:
	explicit CJoltTraceBroadPhaseFilter( PhysicsTraceType_t type ) : m_type( type ) {}

	bool ShouldCollide( JPH::BroadPhaseLayer inLayer ) const override
	{
		using namespace JoltBroadPhaseLayers;
		switch ( m_type )
		{
		case VPHYSICS_TRACE_STATIC_ONLY:		return inLayer == BP_NON_MOVING;
		case VPHYSICS_TRACE_MOVING_ONLY:		return inLayer == BP_MOVING;
		case VPHYSICS_TRACE_TRIGGERS_ONLY:		return inLayer == BP_TRIGGER;
		case VPHYSICS_TRACE_STATIC_AND_MOVING:	return inLayer == BP_NON_MOVING || inLayer == BP_MOVING;
		case VPHYSICS_TRACE_EVERYTHING:
		default:								return true;
		}
	}

private:
	PhysicsTraceType_t m_type;
};

//-----------------------------------------------------------------------------
// Globals (defined in jolt_layers.cpp). Stateless, shared by all environments.
//-----------------------------------------------------------------------------
extern BPLayerInterfaceImpl					g_JoltBPLayerInterface;
extern ObjectVsBroadPhaseLayerFilterImpl	g_JoltObjectVsBPFilter;
extern ObjectLayerPairFilterImpl			g_JoltObjectLayerPairFilter;

#endif // VPHYSICS_JOLT_LAYERS_H
