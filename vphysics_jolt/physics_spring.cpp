//=============================================================================
// vphysics_jolt - IPhysicsSpring.
//
// Force-based spring evaluated on the main thread in CJoltEnvironment::PreStep
// (Simulate(dt)), a straight port of IVP_Actuator_Spring::do_simulation_controller
// in meters (IVP ran in meters too, so constant / damping need no scaling):
//
//   dir     = normalize( p_start - p_end ),  len = |p_start - p_end|
//   if ( !onlyStretch || len > naturalLength )
//     relVel  = v_end(p_end) - v_start(p_start)
//     force   = (len - naturalLength) * constant - damping * dot(dir, relVel)
//     impulse = dir * force * dt - relVel * relativeDamping * dt
//     end    += impulse at p_end,  start -= impulse at p_start
//
// IVP only simulated springs whose objects were awake; we do the same (a
// spring never wakes a sleeping pair on its own, except to push a sleeping
// end when the other end is awake and the impulse is significant).
//=============================================================================

#include "jolt_internal.h"

namespace
{
	// Below this velocity change (m/s) a sleeping end is not woken up.
	constexpr float kSpringWakeDeltaV = 0.01f;

	inline bool BodyIsSimulated( const JPH::Body *pBody )
	{
		return pBody && pBody->IsDynamic();
	}

	// Source local point (inches) -> world point (meters) via the body origin transform.
	inline JPH::RVec3 SpringLocalToWorld( const JPH::Body *pBody, const Vector &localInches )
	{
		return pBody->GetWorldTransform() * SourceToJoltPosition( localInches );
	}

	void ApplySpringImpulse( CJoltEnvironment *pEnv, CJoltObject *pObject, JPH::Body *pBody, JPH::Vec3Arg impulse, JPH::RVec3Arg point )
	{
		if ( !BodyIsSimulated( pBody ) || !pObject->IsMoveable() )
			return;

		if ( !pBody->IsActive() )
		{
			const float dv = impulse.Length() * pObject->GetInvMass();
			if ( dv < kSpringWakeDeltaV )
				return;
			pEnv->GetBodyInterface().ActivateBody( pBody->GetID() );
		}
		pBody->AddImpulse( impulse, point );
	}
}

CJoltSpring::CJoltSpring( CJoltEnvironment *pEnv, CJoltObject *pObjectStart, CJoltObject *pObjectEnd, const springparams_t &params )
	: m_pEnv( pEnv ), m_pStart( pObjectStart ), m_pEnd( pObjectEnd )
{
	m_flConstant = params.constant;
	m_flNaturalLength = params.naturalLength;
	m_flDamping = params.damping;
	m_flRelativeDamping = params.relativeDamping;
	m_bOnlyStretch = params.onlyStretch;

	if ( params.useLocalPositions )
	{
		m_localStart = params.startPosition;
		m_localEnd = params.endPosition;
	}
	else
	{
		m_localStart = params.startPosition;
		m_localEnd = params.endPosition;
		if ( m_pStart )
			m_pStart->WorldToLocal( &m_localStart, params.startPosition );
		if ( m_pEnd )
			m_pEnd->WorldToLocal( &m_localEnd, params.endPosition );
	}
}

CJoltSpring::~CJoltSpring()
{
	m_pStart = nullptr;
	m_pEnd = nullptr;
}

void CJoltSpring::GetEndpoints( Vector *worldPositionStart, Vector *worldPositionEnd )
{
	// IVP leaves the outputs untouched once the spring is inert.
	if ( !m_pStart || !m_pEnd )
		return;
	if ( worldPositionStart )
		m_pStart->LocalToWorld( worldPositionStart, m_localStart );
	if ( worldPositionEnd )
		m_pEnd->LocalToWorld( worldPositionEnd, m_localEnd );
}

void CJoltSpring::SetSpringConstant( float flSpringContant )
{
	if ( !m_pStart || !m_pEnd )
		return;
	m_flConstant = flSpringContant;
}

void CJoltSpring::SetSpringDamping( float flSpringDamping )
{
	if ( !m_pStart || !m_pEnd )
		return;
	m_flDamping = flSpringDamping;
}

void CJoltSpring::SetSpringLength( float flSpringLenght )
{
	if ( !m_pStart || !m_pEnd )
		return;
	// must change enough, or skip to keep objects sleeping (IVP)
	const float SPRING_LENGTH_EPSILON = 1e-3f;
	if ( fabsf( flSpringLenght - m_flNaturalLength ) < SPRING_LENGTH_EPSILON )
		return;
	m_flNaturalLength = flSpringLenght;
}

IPhysicsObject *CJoltSpring::GetStartObject( void )
{
	return m_pStart;
}

IPhysicsObject *CJoltSpring::GetEndObject( void )
{
	return m_pEnd;
}

void CJoltSpring::Simulate( float dt )
{
	if ( !m_pStart || !m_pEnd || dt <= 0.0f )
		return;
	if ( m_pStart->IsMarkedForDelete() || m_pEnd->IsMarkedForDelete() )
		return;

	JPH::Body *pBody0 = m_pStart->GetBody();
	JPH::Body *pBody1 = m_pEnd->GetBody();
	if ( !pBody0 || !pBody1 )
		return;

	// Only simulate when at least one moveable end is awake.
	const bool bActive0 = BodyIsSimulated( pBody0 ) && pBody0->IsActive();
	const bool bActive1 = BodyIsSimulated( pBody1 ) && pBody1->IsActive();
	if ( !bActive0 && !bActive1 )
		return;

	const JPH::RVec3 pos0 = SpringLocalToWorld( pBody0, m_localStart );
	const JPH::RVec3 pos1 = SpringLocalToWorld( pBody1, m_localEnd );

	JPH::Vec3 dir = JPH::Vec3( pos0 - pos1 );
	const float len = dir.Length();
	if ( len < FLT_EPSILON )
		return;
	dir /= len;

	const float naturalLength = SourceToJoltDistance( m_flNaturalLength );
	if ( m_bOnlyStretch && len <= naturalLength )
		return;

	// relative surface speed of end vs start ("positive means closing")
	const JPH::Vec3 relVel = pBody1->GetPointVelocity( pos1 ) - pBody0->GetPointVelocity( pos0 );
	const float dampSpeed = dir.Dot( relVel );

	float force = ( len - naturalLength ) * m_flConstant;
	force -= m_flDamping * dampSpeed;

	JPH::Vec3 impulse = dir * ( force * dt );
	impulse -= relVel * ( dt * m_flRelativeDamping );	// manhattan damping

	ApplySpringImpulse( m_pEnv, m_pEnd, pBody1, impulse, pos1 );
	ApplySpringImpulse( m_pEnv, m_pStart, pBody0, -impulse, pos0 );
}

void CJoltSpring::OnObjectDestroyed( CJoltObject *pObject )
{
	// IVP: the spring becomes inert when either object goes away.
	if ( pObject && ( pObject == m_pStart || pObject == m_pEnd ) )
	{
		m_pStart = nullptr;
		m_pEnd = nullptr;
	}
}
