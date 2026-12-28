//=============================================================================
// vphysics_jolt - IPhysicsMotionController.
//
// Run on the main thread from CJoltEnvironment::PreStep (sorted by priority).
// Port of CPhysicsMotionController::do_simulation_controller (IVP), including
// its quirks:
//   * only awake, moveable objects are simulated (IVP passed active cores);
//   * the LINEAR result is local space for SIM_LOCAL_* and world space for
//     SIM_GLOBAL_*;
//   * the ANGULAR result is ALWAYS local (object) space - IVP added it to the
//     core-space rot_speed / rot_push_core_multiple_cs for both LOCAL and
//     GLOBAL results (game code relies on it, e.g. CalculateForceOffset
//     outputs local angular values and returns SIM_GLOBAL_ACCELERATION);
//   * *_ACCELERATION: dv = linear * dt, dw = angular * dt (mass ignored);
//   * *_FORCE:        dv = linear * dt / mass, dw = invInertia * angular * dt.
//=============================================================================

#include "jolt_internal.h"

namespace
{
	// Applies a velocity change. dvWorld in m/s (world), dwLocal in rad/s (object space).
	void ApplyVelocityDelta( JPH::Body *pBody, JPH::Vec3Arg dvWorld, JPH::Vec3Arg dwLocal )
	{
		const JPH::Quat rot = pBody->GetRotation();
		pBody->SetLinearVelocityClamped( pBody->GetLinearVelocity() + dvWorld );
		pBody->SetAngularVelocityClamped( pBody->GetAngularVelocity() + rot * dwLocal );
	}
}

CJoltMotionController::CJoltMotionController( CJoltEnvironment *pEnv, IMotionEvent *pHandler )
	: m_pEnv( pEnv ), m_pHandler( pHandler )
{
	SetPriority( MEDIUM_PRIORITY );
}

CJoltMotionController::~CJoltMotionController()
{
	Assert( !m_pEnv || !m_pEnv->IsInJoltUpdate() );
	for ( int i = 0; i < m_objects.Count(); ++i )
	{
		m_objects[i]->RemoveMotionController( this );
	}
	m_objects.Purge();
}

void CJoltMotionController::SetEventHandler( IMotionEvent *handler )
{
	m_pHandler = handler;
}

void CJoltMotionController::AttachObject( IPhysicsObject *pObject, bool checkIfAlreadyAttached )
{
	// BUGBUG (IVP): restore sometimes passes NULL
	if ( !pObject || pObject->IsStatic() )
		return;

	CJoltObject *pJolt = ToJoltObject( pObject );
	if ( checkIfAlreadyAttached && m_objects.Find( pJolt ) != m_objects.InvalidIndex() )
	{
		DevMsg( 1, "Attached core twice!!!\n" );
		return;
	}

	m_objects.AddToTail( pJolt );
	pJolt->AddMotionController( this );
}

void CJoltMotionController::DetachObject( IPhysicsObject *pObject )
{
	if ( !pObject )
		return;

	CJoltObject *pJolt = ToJoltObject( pObject );
	const int index = m_objects.Find( pJolt );
	if ( !m_objects.IsValidIndex( index ) )
		return;

	m_objects.Remove( index );
	// Duplicate attachments (checkIfAlreadyAttached == false) keep the
	// object's back-reference until the last one goes.
	if ( m_objects.Find( pJolt ) == m_objects.InvalidIndex() )
		pJolt->RemoveMotionController( this );
}

int CJoltMotionController::CountObjects( void )
{
	return m_objects.Count();
}

void CJoltMotionController::GetObjects( IPhysicsObject **pObjectList )
{
	if ( !pObjectList )
		return;
	for ( int i = 0; i < m_objects.Count(); ++i )
		pObjectList[i] = m_objects[i];
}

void CJoltMotionController::ClearObjects( void )
{
	while ( m_objects.Count() )
	{
		DetachObject( m_objects[m_objects.Count() - 1] );
	}
}

void CJoltMotionController::WakeObjects( void )
{
	for ( int i = 0; i < m_objects.Count(); ++i )
	{
		m_objects[i]->Wake();
	}
}

void CJoltMotionController::SetPriority( priority_t priority )
{
	switch ( priority )
	{
	case LOW_PRIORITY:
	case MEDIUM_PRIORITY:
	case HIGH_PRIORITY:
		m_priority = priority;
		break;
	default:
		m_priority = MEDIUM_PRIORITY;
		break;
	}
}

void CJoltMotionController::Simulate( float dt )
{
	if ( !m_pHandler || dt <= 0.0f )
		return;

	// The handler may attach/detach objects while we iterate: walk backwards
	// and re-validate the index every iteration.
	for ( int i = m_objects.Count() - 1; i >= 0; --i )
	{
		if ( i >= m_objects.Count() )
			continue;

		CJoltObject *pObject = m_objects[i];
		if ( !pObject || pObject->IsMarkedForDelete() || !pObject->IsMoveable() )
			continue;

		JPH::Body *pBody = pObject->GetBody();
		if ( !pBody || !pBody->IsDynamic() || !pBody->IsActive() )
			continue;

		Vector speed;
		AngularImpulse rot;
		speed.Init();
		rot.Init();

		const IMotionEvent::simresult_e ret = m_pHandler->Simulate( this, pObject, dt, speed, rot );

		// The callback may have destroyed / detached / frozen the object.
		if ( i >= m_objects.Count() || m_objects[i] != pObject )
			continue;
		pBody = pObject->GetBody();
		if ( !pBody || !pBody->IsDynamic() || pObject->IsMarkedForDelete() )
			continue;

		const JPH::Vec3 linear = SourceToJoltVelocity( speed );		// m/s^2 or N
		const JPH::Vec3 angular = SourceToJoltAngular( rot );		// rad/s^2 or N*m, local space

		switch ( ret )
		{
		case IMotionEvent::SIM_NOTHING:
			break;

		case IMotionEvent::SIM_LOCAL_ACCELERATION:
			ApplyVelocityDelta( pBody, pBody->GetRotation() * ( linear * dt ), angular * dt );
			break;

		case IMotionEvent::SIM_LOCAL_FORCE:
		{
			const float invMass = pObject->GetInvMass();
			const Vector invI = pObject->GetInvInertia();
			const JPH::Vec3 dw = JPH::Vec3( invI.x, invI.y, invI.z ) * angular * dt;
			ApplyVelocityDelta( pBody, pBody->GetRotation() * ( linear * ( dt * invMass ) ), dw );
			break;
		}

		case IMotionEvent::SIM_GLOBAL_ACCELERATION:
			ApplyVelocityDelta( pBody, linear * dt, angular * dt );
			break;

		case IMotionEvent::SIM_GLOBAL_FORCE:
		{
			const float invMass = pObject->GetInvMass();
			const Vector invI = pObject->GetInvInertia();
			const JPH::Vec3 dw = JPH::Vec3( invI.x, invI.y, invI.z ) * angular * dt;
			ApplyVelocityDelta( pBody, linear * ( dt * invMass ), dw );
			break;
		}

		default:
			break;
		}
	}
}

void CJoltMotionController::OnObjectDestroyed( CJoltObject *pObject )
{
	// Called by CJoltObject::PrepareForDestroy, which clears its own list:
	// do not call back into the object.
	while ( m_objects.FindAndRemove( pObject ) )
	{
	}
}
