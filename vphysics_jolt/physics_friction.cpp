//=============================================================================
// vphysics_jolt - CJoltFrictionSnapshot (IPhysicsFrictionSnapshot).
//
// Iterates the main-thread contact cache that CJoltContactListener builds in
// PostStep (JoltContactPoint_t). Reference: vphysics/physics_friction.cpp.
//
// Differences from IVP (no persistent friction system in Jolt):
//   * RecomputeFriction / ClearFrictionForce are no-ops: Jolt re-solves
//     friction every step from the current contact manifold.
//   * DeleteAllMarkedContacts flags the cached contacts and invalidates the
//     Jolt contact cache of the bodies so the pair is re-validated
//     (OnContactValidate -> ShouldCollide) on the next step.
//=============================================================================

#include "jolt_internal.h"

CJoltFrictionSnapshot::CJoltFrictionSnapshot( CJoltObject *pObject )
	: m_pObject( pObject ), m_iCurrent( 0 ), m_bSwapped( false )
{
	if ( m_pObject && m_pObject->GetEnvironment() )
	{
		CUtlVector<JoltContactPoint_t *> all;
		m_pObject->GetEnvironment()->GetContactListener().GetContactsForObject( m_pObject, all );
		m_contacts.EnsureCapacity( all.Count() );
		for ( int i = 0; i < all.Count(); ++i )
		{
			JoltContactPoint_t *pContact = all[i];
			if ( !pContact || pContact->bMarkedForDelete )
				continue;
			CJoltObject *pOther = ( pContact->pObject0 == m_pObject ) ? pContact->pObject1 : pContact->pObject0;
			if ( !pOther || pOther->IsMarkedForDelete() )
				continue;
			m_contacts.AddToTail( pContact );
		}
	}
	m_bSwapped = IsValid() && ( m_contacts[0]->pObject0 != m_pObject );
}

CJoltFrictionSnapshot::~CJoltFrictionSnapshot()
{
}

bool CJoltFrictionSnapshot::IsValid()
{
	return m_iCurrent < m_contacts.Count();
}

IPhysicsObject *CJoltFrictionSnapshot::GetObject( int index )
{
	if ( !IsValid() )
		return nullptr;
	if ( index == 0 )
		return m_pObject;
	const JoltContactPoint_t *pContact = m_contacts[m_iCurrent];
	return m_bSwapped ? pContact->pObject0 : pContact->pObject1;
}

int CJoltFrictionSnapshot::GetMaterial( int index )
{
	if ( !IsValid() )
		return 0;
	// index 1 is the other one
	index = ( index ? 1 : 0 ) ^ ( m_bSwapped ? 1 : 0 );
	return m_contacts[m_iCurrent]->surfaceProps[index];
}

void CJoltFrictionSnapshot::GetContactPoint( Vector &out )
{
	if ( !IsValid() )
	{
		out.Init();
		return;
	}
	out = m_contacts[m_iCurrent]->point;
}

void CJoltFrictionSnapshot::GetSurfaceNormal( Vector &out )
{
	if ( !IsValid() )
	{
		out.Init( 0, 0, 1 );
		return;
	}
	// Cached normal points from object0 toward object1, i.e. away from object0.
	out = m_contacts[m_iCurrent]->normal;
	if ( m_bSwapped )
		out = -out;
	VectorNormalize( out );
}

float CJoltFrictionSnapshot::GetNormalForce()
{
	if ( !IsValid() )
		return 0.0f;
	// IVP returned the contact force (now_friction_pressure, inch-scaled);
	// the cache stores the last step's impulse, so divide by the step.
	const float dt = m_pObject->GetEnvironment() ? m_pObject->GetEnvironment()->GetTimestep() : kJoltDefaultTimestep;
	const float impulse = fabsf( m_contacts[m_iCurrent]->normalImpulse );
	return ( dt > 0.0f ) ? impulse / dt : impulse;
}

float CJoltFrictionSnapshot::GetEnergyAbsorbed()
{
	if ( !IsValid() )
		return 0.0f;
	return m_contacts[m_iCurrent]->energyAbsorbed;
}

void CJoltFrictionSnapshot::RecomputeFriction()
{
	// Jolt recomputes friction every step; nothing cached to rebuild.
}

void CJoltFrictionSnapshot::ClearFrictionForce()
{
	// No accumulated friction state to neutralize (see RecomputeFriction).
}

void CJoltFrictionSnapshot::MarkContactForDelete()
{
	if ( !IsValid() )
		return;
	JoltContactPoint_t *pContact = m_contacts[m_iCurrent];
	CJoltObject *pOther = m_bSwapped ? pContact->pObject0 : pContact->pObject1;
	Assert( pOther != m_pObject );
	if ( pOther != m_pObject )
		pContact->bMarkedForDelete = true;
}

void CJoltFrictionSnapshot::DeleteAllMarkedContacts( bool wakeObjects )
{
	CJoltEnvironment *pEnv = m_pObject ? m_pObject->GetEnvironment() : nullptr;
	bool bAny = false;

	for ( int i = 0; i < m_contacts.Count(); ++i )
	{
		JoltContactPoint_t *pContact = m_contacts[i];
		if ( !pContact->bMarkedForDelete )
			continue;
		bAny = true;

		CJoltObject *pOther = ( pContact->pObject0 == m_pObject ) ? pContact->pObject1 : pContact->pObject0;
		if ( pOther && !pOther->IsMarkedForDelete() )
		{
			if ( wakeObjects )
				pOther->Wake();
			if ( pEnv && pOther->GetBody() )
				pEnv->GetBodyInterface().InvalidateContactCache( pOther->GetBodyID() );
		}
	}

	if ( bAny && pEnv && m_pObject->GetBody() && !m_pObject->IsMarkedForDelete() )
		pEnv->GetBodyInterface().InvalidateContactCache( m_pObject->GetBodyID() );

	// IVP: the snapshot is invalid after deleting contacts.
	m_iCurrent = m_contacts.Count();
}

void CJoltFrictionSnapshot::NextFrictionData()
{
	if ( m_iCurrent < m_contacts.Count() )
		++m_iCurrent;
	m_bSwapped = IsValid() && ( m_contacts[m_iCurrent]->pObject0 != m_pObject );
}

float CJoltFrictionSnapshot::GetFrictionCoefficient()
{
	if ( !IsValid() )
		return 0.0f;
	return m_contacts[m_iCurrent]->frictionCoefficient;
}
