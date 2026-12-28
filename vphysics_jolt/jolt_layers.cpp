//=============================================================================
// vphysics_jolt - layer globals (see jolt_layers.h for the scheme).
// The classes are stateless and header-only; this file only provides the
// shared instances used by every CJoltEnvironment's PhysicsSystem::Init.
//=============================================================================

#include "jolt_internal.h"

BPLayerInterfaceImpl				g_JoltBPLayerInterface;
ObjectVsBroadPhaseLayerFilterImpl	g_JoltObjectVsBPFilter;
ObjectLayerPairFilterImpl			g_JoltObjectLayerPairFilter;

#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
const char *BPLayerInterfaceImpl::GetBroadPhaseLayerName( JPH::BroadPhaseLayer inLayer ) const
{
	switch ( (JPH::BroadPhaseLayer::Type)inLayer )
	{
	case (JPH::BroadPhaseLayer::Type)JoltBroadPhaseLayers::BP_NON_MOVING:	return "NON_MOVING";
	case (JPH::BroadPhaseLayer::Type)JoltBroadPhaseLayers::BP_MOVING:		return "MOVING";
	case (JPH::BroadPhaseLayer::Type)JoltBroadPhaseLayers::BP_TRIGGER:		return "TRIGGER";
	case (JPH::BroadPhaseLayer::Type)JoltBroadPhaseLayers::BP_NO_COLLIDE:	return "NO_COLLIDE";
	default:																return "INVALID";
	}
}
#endif
