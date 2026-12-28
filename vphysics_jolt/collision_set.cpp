//=============================================================================
// vphysics_jolt - CJoltCollisionSet: simple 32x32 bit matrix (same as IVP's
// CPhysicsCollisionSet in vphysics/main.cpp).
//
// Never read by vphysics itself: the game's IPhysicsCollisionSolver::
// ShouldCollide consults these sets. Instances are owned by CPhysicsJolt
// (FindOrCreateCollisionSet / DestroyAllCollisionSets in main.cpp).
//=============================================================================

#include "jolt_internal.h"

namespace
{
	constexpr int kCollisionSetSize = 32;

	inline bool IsValidSetIndex( int index )
	{
		return index >= 0 && index < kCollisionSetSize;
	}
}

CJoltCollisionSet::CJoltCollisionSet()
{
	memset( m_bits, 0, sizeof( m_bits ) );
}

void CJoltCollisionSet::EnableCollisions( int index0, int index1 )
{
	Assert( IsValidSetIndex( index0 ) && IsValidSetIndex( index1 ) );
	if ( !IsValidSetIndex( index0 ) || !IsValidSetIndex( index1 ) )
		return;

	m_bits[index0] |= 1u << index1;
	m_bits[index1] |= 1u << index0;
}

void CJoltCollisionSet::DisableCollisions( int index0, int index1 )
{
	Assert( IsValidSetIndex( index0 ) && IsValidSetIndex( index1 ) );
	if ( !IsValidSetIndex( index0 ) || !IsValidSetIndex( index1 ) )
		return;

	m_bits[index0] &= ~( 1u << index1 );
	m_bits[index1] &= ~( 1u << index0 );
}

bool CJoltCollisionSet::ShouldCollide( int index0, int index1 )
{
	Assert( IsValidSetIndex( index0 ) && IsValidSetIndex( index1 ) );
	if ( !IsValidSetIndex( index0 ) || !IsValidSetIndex( index1 ) )
		return false;

	return ( m_bits[index0] & ( 1u << index1 ) ) != 0;
}
