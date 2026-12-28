//=============================================================================
// vphysics_jolt - shadow controller (IPhysicsShadowController) and the shared
// shadow-control math (IPhysicsObject::ComputeShadowControl).
//
// Reference: vphysics/physics_shadow.cpp (CShadowController,
// ComputeShadowControllerIVP, ComputeController).
//
// HOW THE IVP CONTROLLER ORDER IS REPRODUCED
//   IVP ran, for every PSI: damping (rot_speed_damp_factor) -> gravity ->
//   motion/shadow controllers (which overwrite the velocity) -> integration.
//   Jolt adds gravity and applies damping INSIDE PhysicsSystem::Update, after
//   our PreStep. So every controller here works on an "IVP-equivalent"
//   velocity (JoltShadowReadVelocity):
//       v_ivp = ( v_body + g * gravityFactor * dt ) * ( 1 - linearDamping * dt )
//       w_ivp = w_body * ( 1 - angularDamping * dt )      (body-local, like IVP)
//   i.e. what Jolt would integrate with if nobody touched the body, and
//   JoltShadowWriteVelocity applies the exact inverse, so the body ends the
//   step with precisely the velocity the controller computed (no gravity sag
//   while carried, no double damping). Read/Write are inverse of each other,
//   so several controllers on one body in one step compose correctly.
//
// UNITS: Jolt meters / radians. The body position is the Source origin, so
// IVP's GetObjectPosition_IVP (core position + shift_core_f_object) is just
// Body::GetPosition() here.
//=============================================================================
#include "jolt_internal.h"

//-----------------------------------------------------------------------------
// IVP CShadowController/CPlayerController set rot_speed_damp_factor = 100 on
// the core (strong angular damping, new_rot = rot * e^(-100 dt)).
//-----------------------------------------------------------------------------
static constexpr float kShadowRotDampFactor = 100.0f;

//=============================================================================
// Shared helpers (also used by physics_player_controller.cpp, which declares
// the prototypes itself - they are not part of the shared header).
//=============================================================================
static inline float JoltDampKeep( float damping, float dt )
{
	return JPH::max( 0.0f, 1.0f - damping * dt );
}

// IVP IVP_Core::damp_object rotation factor.
static inline float IVPRotDampFactor( float factor, float dt )
{
	const float rot = factor * dt;
	const float qlen = 3.0f * rot * rot;	// all three axes use the same factor
	return ( qlen < 0.5f ) ? ( 1.0f - rot ) : expf( -rot );
}

bool JoltShadowReadVelocity( CJoltObject *pObject, float dt, float rotDampFactor, JPH::Vec3 &linear, JPH::Vec3 &angularLocal, JPH::Vec3 &gravityDt )
{
	JPH::Body *pBody = pObject ? pObject->GetBody() : nullptr;
	if ( !pBody || !pBody->IsDynamic() || !pObject->GetEnvironment() )
		return false;

	const JPH::MotionProperties *pMP = pBody->GetMotionProperties();
	gravityDt = pObject->GetEnvironment()->GetPhysicsSystem().GetGravity() * ( pMP->GetGravityFactor() * dt );

	linear = ( pBody->GetLinearVelocity() + gravityDt ) * JoltDampKeep( pMP->GetLinearDamping(), dt );

	angularLocal = pBody->GetRotation().InverseRotate( pBody->GetAngularVelocity() ) * JoltDampKeep( pMP->GetAngularDamping(), dt );
	if ( rotDampFactor > 0.0f )
		angularLocal *= IVPRotDampFactor( rotDampFactor, dt );
	return true;
}

void JoltShadowWriteVelocity( CJoltObject *pObject, float dt, JPH::Vec3Arg linear, JPH::Vec3Arg angularLocal, JPH::Vec3Arg gravityDt )
{
	JPH::Body *pBody = pObject ? pObject->GetBody() : nullptr;
	if ( !pBody || !pBody->IsDynamic() )
		return;

	const JPH::MotionProperties *pMP = pBody->GetMotionProperties();

	JPH::Vec3 v = linear;
	const float linKeep = JoltDampKeep( pMP->GetLinearDamping(), dt );
	if ( linKeep > 1e-4f )
		v /= linKeep;
	v -= gravityDt;

	JPH::Vec3 w = pBody->GetRotation() * angularLocal;
	const float angKeep = JoltDampKeep( pMP->GetAngularDamping(), dt );
	if ( angKeep > 1e-4f )
		w /= angKeep;

	pBody->SetLinearVelocityClamped( v );
	pBody->SetAngularVelocityClamped( w );
}

// IVP beam_object_to_new_position with collision detection toggled off/on:
// move without sweeping and drop the cached contacts.
void JoltShadowTeleport( CJoltObject *pObject, JPH::RVec3Arg position, JPH::QuatArg rotation )
{
	if ( !pObject || !pObject->GetBody() || !pObject->GetEnvironment() )
		return;
	JPH::BodyInterface &bi = pObject->GetEnvironment()->GetBodyInterface();
	bi.SetPositionAndRotation( pObject->GetBodyID(), position, rotation.Normalized(), JPH::EActivation::DontActivate );
	if ( pObject->IsCollisionEnabled() )
		bi.InvalidateContactCache( pObject->GetBodyID() );
}

//-----------------------------------------------------------------------------
// IVP ComputeController (scalar limits). currentSpeed is modified in place.
//-----------------------------------------------------------------------------
static void ComputeController( JPH::Vec3 &currentSpeed, JPH::Vec3Arg delta, float maxSpeed, float maxDampSpeed, float scaleDelta, float damping, JPH::Vec3 *pOutImpulse )
{
	if ( currentSpeed.LengthSq() < 1e-6f )
		currentSpeed = JPH::Vec3::sZero();

	// scale by timestep
	JPH::Vec3 acceleration = JPH::Vec3::sZero();
	if ( maxSpeed > 0.0f )
	{
		acceleration = delta * scaleDelta;
		const float speed = acceleration.Length();
		if ( speed > maxSpeed )
			acceleration *= maxSpeed / speed;
	}

	JPH::Vec3 dampAccel = JPH::Vec3::sZero();
	if ( maxDampSpeed > 0.0f )
	{
		dampAccel = currentSpeed * -damping;
		const float speed = dampAccel.Length();
		if ( speed > maxDampSpeed )
			dampAccel *= maxDampSpeed / speed;
	}

	currentSpeed += dampAccel;
	currentSpeed += acceleration;
	if ( pOutImpulse )
		*pOutImpulse = acceleration;
}

// IVP QuaternionAxisAngle (radians, wrapped to (-pi, pi]).
static void JoltQuatAxisAngle( JPH::QuatArg q, JPH::Vec3 &axis, float &angle )
{
	const float w = JPH::Clamp( q.GetW(), -1.0f, 1.0f );
	angle = 2.0f * acosf( w );
	if ( angle > JPH::JPH_PI )
		angle -= 2.0f * JPH::JPH_PI;

	axis = q.GetXYZ();
	const float lenSq = axis.LengthSq();
	axis = ( lenSq > 1e-20f ) ? axis / sqrtf( lenSq ) : JPH::Vec3::sZero();
}

//-----------------------------------------------------------------------------
// ComputeShadowControllerIVP on IVP-equivalent velocities.
//-----------------------------------------------------------------------------
static float ComputeShadowControlInternal( CJoltObject *pObject, JoltShadowControlParams_t &params, float secondsToArrival, float dt, JPH::Vec3 &linear, JPH::Vec3 &angularLocal )
{
	// resample fraction: this allows us to arrive at the target at the requested time
	float fraction = 1.0f;
	if ( secondsToArrival > 0.0f )
	{
		fraction = dt / secondsToArrival;
		if ( fraction > 1.0f )
			fraction = 1.0f;
	}

	secondsToArrival -= dt;
	if ( secondsToArrival < 0.0f )
		secondsToArrival = 0.0f;

	if ( fraction <= 0.0f || dt <= 0.0f )
		return secondsToArrival;

	JPH::Body *pBody = pObject->GetBody();

	// ---------------------------------------------------------
	// Translation
	// ---------------------------------------------------------
	JPH::RVec3 position = pBody->GetPosition();
	JPH::Vec3 deltaPosition = JPH::Vec3( params.targetPosition - position );

	if ( params.teleportDistance > 0.0f )
	{
		float qdist;
		if ( params.lastPosition != JPH::RVec3::sZero() )
			qdist = JPH::Vec3( position - params.lastPosition ).LengthSq();
		else
			qdist = deltaPosition.LengthSq();	// IVP: "totally bogus", kept

		if ( qdist > params.teleportDistance * params.teleportDistance )
		{
			JoltShadowTeleport( pObject, params.targetPosition, params.targetRotation );
			deltaPosition = JPH::Vec3::sZero();
			// IVP kept the pre-teleport position for lastPosition, which made the
			// next step teleport again; use where the object really is now.
			position = pBody->GetPosition();
		}
	}

	const float invDt = 1.0f / dt;
	ComputeController( linear, deltaPosition, params.maxSpeed, params.maxDampSpeed, fraction * invDt, params.dampFactor, &params.lastImpulse );

	params.lastPosition = position + JPH::RVec3( linear * dt );

	// ---------------------------------------------------------
	// Rotation (body-local, like IVP's core-space rot_speed). IVP compared to
	// q_world_f_core_next_psi because its rotation integration was staggered
	// by one PSI; Jolt integrates the velocity we set right away, so the
	// matching reference is the current rotation.
	// ---------------------------------------------------------
	const JPH::Quat deltaRotation = ( pBody->GetRotation().Conjugated() * params.targetRotation ).Normalized();
	JPH::Vec3 axis;
	float angle;
	JoltQuatAxisAngle( deltaRotation, axis, angle );
	const JPH::Vec3 deltaAngles = axis * angle;

	ComputeController( angularLocal, deltaAngles, params.maxAngular, params.maxDampAngular, fraction * invDt, params.dampFactor, nullptr );

	return secondsToArrival;
}

//=============================================================================
// Public shared entry points (jolt_internal.h)
//=============================================================================
float ComputeShadowControllerJolt( CJoltObject *pObject, JoltShadowControlParams_t &params, float secondsToArrival, float dt )
{
	JPH::Vec3 linear, angularLocal, gravityDt;
	if ( !JoltShadowReadVelocity( pObject, dt, 0.0f, linear, angularLocal, gravityDt ) )
	{
		secondsToArrival -= dt;
		return secondsToArrival < 0.0f ? 0.0f : secondsToArrival;
	}

	const float remaining = ComputeShadowControlInternal( pObject, params, secondsToArrival, dt, linear, angularLocal );
	JoltShadowWriteVelocity( pObject, dt, linear, angularLocal, gravityDt );

	// IVP only ran this on simulated cores; make sure Jolt integrates it.
	JPH::Body *pBody = pObject->GetBody();
	if ( pBody && !pBody->IsActive() && ( !linear.IsNearZero() || !angularLocal.IsNearZero() ) )
		pObject->GetEnvironment()->GetBodyInterface().ActivateBody( pObject->GetBodyID() );

	return remaining;
}

void ConvertShadowParamsToJolt( const hlshadowcontrol_params_t &in, JoltShadowControlParams_t &out )
{
	out.targetPosition		= SourceToJoltRPosition( in.targetPosition );
	out.targetRotation		= SourceToJoltRotation( in.targetRotation );
	out.teleportDistance	= SourceToJoltDistance( in.teleportDistance );
	out.maxSpeed			= SourceToJoltDistance( in.maxSpeed );
	out.maxDampSpeed		= SourceToJoltDistance( in.maxDampSpeed );
	out.maxAngular			= SourceToJoltAngle( in.maxAngular );
	out.maxDampAngular		= SourceToJoltAngle( in.maxDampAngular );
	out.dampFactor			= in.dampFactor;
	out.lastPosition		= JPH::RVec3::sZero();
	out.lastImpulse			= JPH::Vec3::sZero();
}

//-----------------------------------------------------------------------------
// IVP IsOnGround: any contact whose normal (pointing away from us) points down.
//-----------------------------------------------------------------------------
static bool JoltShadowIsOnGround( CJoltObject *pObject )
{
	IPhysicsFrictionSnapshot *pSnapshot = pObject->CreateFrictionSnapshot();
	if ( !pSnapshot )
		return false;
	bool bGround = false;
	while ( pSnapshot->IsValid() )
	{
		Vector normal;
		pSnapshot->GetSurfaceNormal( normal );
		if ( normal.z < -0.7f )
		{
			bGround = true;
			break;
		}
		pSnapshot->NextFrictionData();
	}
	pObject->DestroyFrictionSnapshot( pSnapshot );
	return bGround;
}

//=============================================================================
// CJoltShadowController
//=============================================================================
CJoltShadowController::CJoltShadowController( CJoltObject *pObject, bool allowTranslation, bool allowRotation )
	: m_pObject( pObject ), m_bAllowTranslation( allowTranslation ), m_bAllowRotation( allowRotation )
{
	m_shadow.dampFactor = 1.0f;
	m_shadow.teleportDistance = 0.0f;
	m_shadow.maxDampSpeed = 0.0f;
	m_shadow.maxDampAngular = 0.0f;
	m_shadow.targetPosition = JPH::RVec3::sZero();
	m_shadow.targetRotation = JPH::Quat::sIdentity();
	m_bPhysicallyControlled = false;
	m_bEnabled = false;

	if ( !m_pObject )
		return;

	// --- IVP CShadowController::AttachObject ---
	const Vector inertia = m_pObject->GetInertia();
	m_savedInertia = JPH::Vec3( inertia.x, inertia.y, inertia.z );
	m_savedMass = m_pObject->GetMass();
	m_savedMaterialIndex = m_pObject->GetMaterialIndexInternal();

	Vector position;
	QAngle angles;
	m_pObject->GetPosition( &position, &angles );
	m_shadow.targetPosition = SourceToJoltRPosition( position );
	m_shadow.targetRotation = SourceToJoltRotation( angles );

	UseShadowMaterial( true );

	// rot_speed_damp_factor = 100 is emulated in Simulate().
	if ( !m_bAllowRotation )
		m_pObject->SetInertia( Vector( 1e14f, 1e14f, 1e14f ) );
	if ( !m_bAllowTranslation )
	{
		m_pObject->SetMass( VPHYSICS_MAX_MASS );
		m_pObject->EnableGravity( false );
	}

	m_savedCallbacks = m_pObject->GetCallbackFlags();
	unsigned short flags = m_savedCallbacks | CALLBACK_SHADOW_COLLISION;
	flags &= ~CALLBACK_GLOBAL_FRICTION;
	flags &= ~CALLBACK_GLOBAL_COLLIDE_STATIC;
	m_pObject->SetCallbackFlags( flags );
	m_pObject->EnableDrag( false );

	m_shadow.lastPosition = JPH::RVec3::sZero();
}

CJoltShadowController::~CJoltShadowController()
{
	if ( !m_pObject )
		return;

	// Destroyed directly through IPhysicsEnvironment::DestroyShadowController:
	// make sure the object does not keep a dangling pointer.
	if ( m_pObject->GetShadowController() == this )
		m_pObject->SetShadowControllerInternal( nullptr );

	// --- IVP CShadowController::DetachObject ---
	// don't bother if we're just doing this to delete the object
	if ( !( m_pObject->GetCallbackFlags() & CALLBACK_MARKED_FOR_DELETE ) )
	{
		m_pObject->SetMass( m_savedMass );
		m_pObject->SetCallbackFlags( m_savedCallbacks );
		m_pObject->EnableDrag( true );
		m_pObject->EnableGravity( true );
		UseShadowMaterial( false );
		m_pObject->SetInertia( Vector( m_savedInertia.GetX(), m_savedInertia.GetY(), m_savedInertia.GetZ() ) );
	}
	m_pObject = nullptr;
}

void CJoltShadowController::Enable( bool bEnable )
{
	m_bEnabled = bEnable;
}

void CJoltShadowController::OnObjectDestroyed()
{
	m_pObject = nullptr;
	m_bEnabled = false;
}

// PreStep, main thread (IVP do_simulation_controller, priority IVP_CP_MOTION).
void CJoltShadowController::Simulate( float dt )
{
	if ( !m_pObject )
		return;

	JPH::Body *pBody = m_pObject->GetBody();
	// IVP: controllers only run on simulated, non-pinned cores.
	if ( !pBody || !pBody->IsDynamic() || !pBody->IsActive() )
	{
		if ( !m_bEnabled )
			m_shadow.lastPosition = JPH::RVec3::sZero();
		return;
	}

	JPH::Vec3 linear, angularLocal, gravityDt;
	if ( !JoltShadowReadVelocity( m_pObject, dt, kShadowRotDampFactor, linear, angularLocal, gravityDt ) )
		return;

	if ( m_bEnabled )
	{
		// IVP passes secondsToArrival by value and decrements it below itself.
		ComputeShadowControlInternal( m_pObject, m_shadow, m_flSecondsToArrival, dt, linear, angularLocal );

		if ( m_bAllowTranslation )
		{
			// UNDONE (IVP): assumes gravity points down. Downward is -z here.
			const float gravDt = -m_pObject->GetEnvironment()->GetPhysicsSystem().GetGravity().GetZ() * dt;
			const float downImpulse = -m_shadow.lastImpulse.GetZ();
			if ( downImpulse > gravDt && JoltShadowIsOnGround( m_pObject ) )
			{
				// Press down with full gravity and no more.
				const float delta = gravDt - downImpulse;
				linear.SetZ( linear.GetZ() - delta );
				m_shadow.lastImpulse.SetZ( m_shadow.lastImpulse.GetZ() - delta );
			}
		}

		// if we have time left, subtract it off
		m_flSecondsToArrival -= dt;
		if ( m_flSecondsToArrival < 0.0f )
			m_flSecondsToArrival = 0.0f;
	}
	else
	{
		m_shadow.lastPosition = JPH::RVec3::sZero();
	}

	JoltShadowWriteVelocity( m_pObject, dt, linear, angularLocal, gravityDt );
}

// NOTE: not a test for equivalent orientations, a test for calling Update
// with EXACTLY the same data repeatedly (IVP IsEqual).
static bool ShadowIsEqual( JPH::RVec3Arg a, JPH::RVec3Arg b )
{
	return JPH::Vec3( a - b ).LengthSq() < 1e-8f;
}
static bool ShadowIsEqual( JPH::QuatArg a, JPH::QuatArg b )
{
	const float delta = fabsf( a.GetX() - b.GetX() ) + fabsf( a.GetY() - b.GetY() ) + fabsf( a.GetZ() - b.GetZ() ) + fabsf( a.GetW() - b.GetW() );
	return delta < 1e-8f;
}

void CJoltShadowController::Update( const Vector &position, const QAngle &angles, float timeOffset )
{
	const JPH::RVec3 oldPosition = m_shadow.targetPosition;
	const JPH::Quat oldRotation = m_shadow.targetRotation;

	m_shadow.targetPosition = SourceToJoltRPosition( position );
	m_flSecondsToArrival = timeOffset < 0.0f ? 0.0f : timeOffset;
	m_shadow.targetRotation = SourceToJoltRotation( angles );

	Enable( true );

	if ( ShadowIsEqual( oldPosition, m_shadow.targetPosition ) && ShadowIsEqual( oldRotation, m_shadow.targetRotation ) )
		return;

	if ( m_pObject )
		m_pObject->Wake();
}

void CJoltShadowController::MaxSpeed( float maxSpeed, float maxAngularSpeed )
{
	// IVP stored these values WITHOUT unit conversion (inches/degrees used
	// directly as m/s and rad/s limits). Kept: game tuning depends on it.
	m_shadow.maxSpeed = maxSpeed;
	m_shadow.maxDampSpeed = maxSpeed;
	m_shadow.maxAngular = maxAngularSpeed;
	m_shadow.maxDampAngular = maxAngularSpeed;
}

void CJoltShadowController::GetMaxSpeed( float *pMaxSpeedOut, float *pMaxAngularSpeedOut )
{
	if ( pMaxSpeedOut )
		*pMaxSpeedOut = m_shadow.maxSpeed;
	if ( pMaxAngularSpeedOut )
		*pMaxAngularSpeedOut = m_shadow.maxAngular;
}

void CJoltShadowController::StepUp( float height )
{
	if ( !m_pObject || !m_pObject->GetBody() )
		return;
	JPH::Body *pBody = m_pObject->GetBody();
	const JPH::RVec3 position = pBody->GetPosition() + JPH::RVec3( 0.0f, 0.0f, SourceToJoltDistance( height ) );
	m_pObject->GetEnvironment()->GetBodyInterface().SetPositionAndRotation( m_pObject->GetBodyID(), position, pBody->GetRotation(), JPH::EActivation::DontActivate );
}

void CJoltShadowController::SetTeleportDistance( float teleportDistance )
{
	m_shadow.teleportDistance = SourceToJoltDistance( teleportDistance );
}

float CJoltShadowController::GetTeleportDistance( void )
{
	return JoltToSourceDistance( m_shadow.teleportDistance );
}

bool CJoltShadowController::AllowsTranslation()		{ return m_bAllowTranslation; }
bool CJoltShadowController::AllowsRotation()		{ return m_bAllowRotation; }

void CJoltShadowController::SetPhysicallyControlled( bool isPhysicallyControlled )	{ m_bPhysicallyControlled = isPhysicallyControlled; }
bool CJoltShadowController::IsPhysicallyControlled()	{ return m_bPhysicallyControlled; }

void CJoltShadowController::GetLastImpulse( Vector *pOut )
{
	if ( pOut )
		*pOut = JoltToSourceImpulse( m_shadow.lastImpulse );
}

void CJoltShadowController::UseShadowMaterial( bool bUseShadowMaterial )
{
	if ( !m_pObject )
		return;

	m_bUseShadowMaterial = bUseShadowMaterial;
	const int current = m_pObject->GetMaterialIndexInternal();
	const int target = bUseShadowMaterial ? MATERIAL_INDEX_SHADOW : m_savedMaterialIndex;
	if ( target != current )
	{
		// SetMaterialIndex calls ObjectMaterialChanged() back; switching to/from
		// the shadow material must not overwrite the saved real material.
		const int saved = m_savedMaterialIndex;
		m_pObject->SetMaterialIndex( target );
		m_savedMaterialIndex = saved;
	}
}

void CJoltShadowController::ObjectMaterialChanged( int materialIndex )
{
	if ( !m_pObject )
		return;
	m_savedMaterialIndex = materialIndex;
}

float CJoltShadowController::GetTargetPosition( Vector *pPositionOut, QAngle *pAnglesOut )
{
	if ( pPositionOut )
		*pPositionOut = JoltToSourcePosition( JPH::Vec3( m_shadow.targetPosition ) );
	if ( pAnglesOut )
		*pAnglesOut = JoltToSourceRotation( m_shadow.targetRotation );
	return m_flSecondsToArrival;
}
