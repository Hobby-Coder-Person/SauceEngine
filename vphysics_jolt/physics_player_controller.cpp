//=============================================================================
// vphysics_jolt - player controller (IPhysicsPlayerController).
//
// Reference: vphysics/physics_shadow.cpp (CPlayerController).
//
// DESIGN: like IVP, the player's physics shadow is an ordinary DYNAMIC Jolt
// body that a shadow-style velocity controller drives toward the position the
// game's movement code computed (game/shared movement stays authoritative).
// JPH::CharacterVirtual was not used: it is not a body (other bodies only see
// it through an inner proxy), it resolves its own movement/stepping (which
// would fight CGameMovement) and it has no notion of IVP's push limits or
// IPhysicsPlayerControllerEvent::ShouldMoveTo. A dynamic body keeps the
// existing contact/friction-snapshot/collision-event pipeline working for the
// player exactly like every other object, which the game relies on
// (VPhysicsShadowCollision, push of props, physics ground entity).
//
// Runs on the main thread from CJoltEnvironment::PreStep (IVP priority
// IVP_CP_MOTION + 1, i.e. after the shadow controllers).
//=============================================================================
#include "jolt_internal.h"

// Defined in physics_shadow.cpp (IVP-equivalent velocity read/write, teleport).
bool JoltShadowReadVelocity( CJoltObject *pObject, float dt, float rotDampFactor, JPH::Vec3 &linear, JPH::Vec3 &angularLocal, JPH::Vec3 &gravityDt );
void JoltShadowWriteVelocity( CJoltObject *pObject, float dt, JPH::Vec3Arg linear, JPH::Vec3Arg angularLocal, JPH::Vec3Arg gravityDt );
void JoltShadowTeleport( CJoltObject *pObject, JPH::RVec3Arg position, JPH::QuatArg rotation );

// IVP: rot_speed_damp_factor = 100 while attached (see physics_shadow.cpp).
static constexpr float kPlayerRotDampFactor = 100.0f;
// IVP m_maxDeltaPosition = ConvertDistanceToIVP( 24 )
static constexpr float kPlayerMaxDeltaPositionInches = 24.0f;

//-----------------------------------------------------------------------------
// IVP ComputeController (per-axis limits on the combined correction).
//-----------------------------------------------------------------------------
static void ComputeControllerPerAxis( JPH::Vec3 &currentSpeed, JPH::Vec3Arg delta, JPH::Vec3Arg maxSpeed, float scaleDelta, float damping, JPH::Vec3 *pOutImpulse )
{
	// scale by timestep
	JPH::Vec3 acceleration = delta * scaleDelta;

	if ( currentSpeed.LengthSq() < 1e-6f )
		currentSpeed = JPH::Vec3::sZero();

	acceleration -= currentSpeed * damping;

	for ( int i = 2; i >= 0; i-- )
	{
		const float limit = maxSpeed[i];
		if ( fabsf( acceleration[i] ) < limit )
			continue;
		// clip force
		acceleration.SetComponent( i, acceleration[i] < 0.0f ? -limit : limit );
	}

	currentSpeed += acceleration;
	if ( pOutImpulse )
		*pOutImpulse = acceleration;
}

//-----------------------------------------------------------------------------
// IVP CNormalList: contact planes the player may not push through.
//-----------------------------------------------------------------------------
namespace
{
	const int MAX_LIST_NORMALS = 8;

	class CNormalList
	{
	public:
		bool IsFull() const { return m_Normals.Count() == MAX_LIST_NORMALS; }
		void AddNormal( const Vector &normal )
		{
			if ( IsFull() )
				return;
			for ( int i = m_Normals.Count(); --i >= 0; )
			{
				if ( DotProduct( m_Normals[i], normal ) > 0.99f )
					return;
			}
			m_Normals.AddToTail( normal );
		}

		// UNDONE (IVP): handle clamping to multiple planes better.
		Vector ClampVector( const Vector &inVector, float limitVel ) const
		{
			if ( m_Normals.Count() > 2 )
			{
				for ( int i = 0; i < m_Normals.Count(); i++ )
				{
					if ( DotProduct( inVector, m_Normals[i] ) > 0 )
						return vec3_origin;
				}
			}
			else if ( m_Normals.Count() == 2 )
			{
				Vector crease;
				CrossProduct( m_Normals[0], m_Normals[1], crease );
				const float dot = DotProduct( inVector, crease );
				return crease * dot;
			}
			else if ( m_Normals.Count() == 1 )
			{
				const float dot = DotProduct( inVector, m_Normals[0] );
				if ( dot > limitVel )
					return inVector + m_Normals[0] * ( limitVel - dot );
			}
			return inVector;
		}

	private:
		CUtlVectorFixed<Vector, MAX_LIST_NORMALS>	m_Normals;
	};
}

//=============================================================================
// CJoltPlayerController
//=============================================================================
CJoltPlayerController::CJoltPlayerController( CJoltEnvironment *pEnv, CJoltObject *pObject )
	: m_pEnv( pEnv ), m_pObject( pObject )
{
	m_targetPosition.Init();
	m_targetVelocity.Init();
	m_maxSpeed.Init();
	m_groundPosition.Init();
	m_shadow.teleportDistance = SourceToJoltDistance( kPlayerMaxDeltaPositionInches );
	m_shadow.dampFactor = 1.0f;
	m_flPushableMassLimit = VPHYSICS_MAX_MASS;
	m_flPushableSpeedLimit = 1e4f;
	AttachObject();
}

CJoltPlayerController::~CJoltPlayerController()
{
	DetachObject();
}

void CJoltPlayerController::AttachObject()
{
	if ( !m_pObject )
		return;
	if ( !m_pEnv )
		m_pEnv = m_pObject->GetEnvironment();
	m_pObject->EnableDrag( false );
	// rot_speed_damp_factor = 100 is emulated in Simulate().
	m_savedCallbacks = m_pObject->GetCallbackFlags();
	m_pObject->AddCallbackFlags( CALLBACK_IS_PLAYER_CONTROLLER );
}

void CJoltPlayerController::DetachObject()
{
	if ( !m_pObject )
		return;
	m_pObject->RemoveCallbackFlags( CALLBACK_IS_PLAYER_CONTROLLER );
	m_pObject = nullptr;
	m_pGround = nullptr;
}

void CJoltPlayerController::OnObjectDestroyed( CJoltObject *pObject )
{
	if ( !pObject )
		return;
	if ( pObject == m_pGround )
		m_pGround = nullptr;
	if ( pObject == m_pObject )
	{
		m_pObject = nullptr;
		m_pGround = nullptr;
		m_bEnable = false;
	}
}

void CJoltPlayerController::SetObject( IPhysicsObject *pObject )
{
	CJoltObject *pJolt = ToJoltObject( pObject );
	if ( pJolt == m_pObject )
		return;

	DetachObject();
	m_pObject = pJolt;
	AttachObject();
}

IPhysicsObject *CJoltPlayerController::GetObject()
{
	return m_pObject;
}

void CJoltPlayerController::SetEventHandler( IPhysicsPlayerControllerEvent *handler )
{
	m_pHandler = handler;
}

void CJoltPlayerController::Update( const Vector &position, const Vector &velocity, float secondsToArrival, bool onground, IPhysicsObject *ground )
{
	if ( !m_pObject )
		return;

	const JPH::Vec3 targetPositionJ = SourceToJoltPosition( position );
	const JPH::Vec3 targetSpeedJ = SourceToJoltVelocity( velocity );

	m_bUpdatedSinceLast = true;
	m_ticksSinceUpdate = 0;

	// if the object hasn't moved, abort (IVP compares in meters)
	if ( ( targetSpeedJ - SourceToJoltVelocity( m_targetVelocity ) ).LengthSq() < 1e-6f )
	{
		if ( ( targetPositionJ - SourceToJoltPosition( m_targetPosition ) ).LengthSq() < 1e-6f )
			return;
	}

	m_targetPosition = position;
	m_flSecondsToArrival = secondsToArrival < 0.0f ? 0.0f : secondsToArrival;

#ifdef _DEBUG
	// Sanity check to make sure the position is good.
	const float large = 1024 * 512;
	Assert( position.x >= -large && position.x <= large );
	Assert( position.y >= -large && position.y <= large );
	Assert( position.z >= -large && position.z <= large );
#endif

	m_targetVelocity = velocity;

	// IVP ensure_core_in_simulation
	m_pObject->Wake();

	m_bEnable = true;
	// IVP: m_onground makes this object anti-grav. UNDONE: Re-evaluate this
	m_bOnGround = false;	// onground (ignored, like IVP)
	(void)onground;
	if ( velocity.LengthSqr() <= 0.1f )
	{
		// no input velocity, just go where physics takes you.
		m_bEnable = false;
		ground = nullptr;
	}
	else
	{
		MaxSpeed( velocity );
	}

	CJoltObject *pGround = ground ? ToJoltObject( ground ) : nullptr;
	if ( pGround && ( pGround == m_pObject || pGround->IsMarkedForDelete() || !pGround->GetBody() ) )
		pGround = nullptr;
	m_pGround = pGround;
	if ( m_pGround )
		m_pGround->WorldToLocal( &m_groundPosition, m_targetPosition );
}

void CJoltPlayerController::MaxSpeed( const Vector &maxVelocity )
{
	if ( !m_pObject )
		return;

	// Computed in meters exactly like IVP (the dot * length term is not
	// unit-consistent, so the unit matters).
	JPH::Vec3 vel = SourceToJoltVelocity( maxVelocity );
	JPH::Vec3 available = vel;

	// normalize and save length
	const float length = vel.Length();
	vel = ( length > 0.0f ) ? vel / length : JPH::Vec3::sZero();

	JPH::Body *pBody = m_pObject->GetBody();
	const JPH::Vec3 currentSpeed = ( pBody && !pBody->IsStatic() ) ? pBody->GetLinearVelocity() : JPH::Vec3::sZero();

	const float dot = vel.Dot( currentSpeed );
	if ( dot > 0.0f )
		available -= vel * ( dot * length );

	m_maxSpeed = JoltToSourceVelocity( available.Abs() );
}

// PreStep, main thread (IVP do_simulation_controller).
void CJoltPlayerController::Simulate( float dt )
{
	if ( !m_pObject || dt <= 0.0f )
		return;

	JPH::Body *pBody = m_pObject->GetBody();
	m_bWasFrozen = ( pBody && !pBody->IsDynamic() );
	if ( !pBody || !pBody->IsDynamic() || !pBody->IsActive() )
		return;

	++m_ticksSinceUpdate;

	JPH::Vec3 linear, angularLocal, gravityDt;
	if ( !JoltShadowReadVelocity( m_pObject, dt, kPlayerRotDampFactor, linear, angularLocal, gravityDt ) )
		return;

	if ( !m_bEnable )
	{
		// Only the rotational damping applies (IVP damps every simulated core).
		JoltShadowWriteVelocity( m_pObject, dt, linear, angularLocal, gravityDt );
		return;
	}

	// ---------------------------------------------------------
	// Translation
	// ---------------------------------------------------------
	JPH::Vec3 baseVelocity = JPH::Vec3::sZero();
	if ( m_pGround && m_pGround->GetBody() )
	{
		Vector worldTarget;
		m_pGround->LocalToWorld( &worldTarget, m_groundPosition );
		m_targetPosition = worldTarget;
		JPH::Body *pGroundBody = m_pGround->GetBody();
		if ( !pGroundBody->IsStatic() )
			baseVelocity = pGroundBody->GetPointVelocity( SourceToJoltRPosition( worldTarget ) );
		linear -= baseVelocity;
	}

	const JPH::RVec3 targetPosition = SourceToJoltRPosition( m_targetPosition );
	const JPH::Vec3 deltaPosition = JPH::Vec3( targetPosition - pBody->GetPosition() );

	// UNDONE (IVP): measure error using last known estimate, not current position.
	if ( deltaPosition.LengthSq() > m_shadow.teleportDistance * m_shadow.teleportDistance )
	{
		bool bTeleport = true;
		if ( m_pHandler && !m_pHandler->ShouldMoveTo( m_pObject, m_targetPosition ) )
			bTeleport = false;
		if ( bTeleport )
		{
			// IVP TryTeleportObject: keep the orientation, beam to the target.
			JoltShadowTeleport( m_pObject, targetPosition, pBody->GetRotation() );
			return;
		}
	}

	float fraction = 1.0f;
	if ( m_flSecondsToArrival > 0.0f )
	{
		fraction = dt / m_flSecondsToArrival;
		if ( fraction > 1.0f )
			fraction = 1.0f;
	}

	if ( !m_bUpdatedSinceLast )
	{
		// No update from the game since the last controller step: the error may
		// be exaggerated. Limit to the size of the last known good impulse and
		// don't update the saved impulse.
		const float len = m_lastImpulse.Length();
		ComputeControllerPerAxis( linear, deltaPosition, JPH::Vec3::sReplicate( len ), fraction / dt, m_shadow.dampFactor, nullptr );
	}
	else
	{
		ComputeControllerPerAxis( linear, deltaPosition, SourceToJoltVelocity( m_maxSpeed ), fraction / dt, m_shadow.dampFactor, &m_lastImpulse );
	}
	linear += baseVelocity;
	m_bUpdatedSinceLast = false;

	// ---------------------------------------------------------
	// Pushing: don't push heavy / immovable objects or faster than the limit.
	// UNDONE (IVP): assumes gravity points down.
	// ---------------------------------------------------------
	const Vector lastImpulseHL = JoltToSourceVelocity( linear );
	bool bGround = false;
	const float invMass = m_pObject->GetInvMass();
	float limitVel = m_flPushableSpeedLimit;
	CNormalList normalList;

	if ( IPhysicsFrictionSnapshot *pSnapshot = m_pObject->CreateFrictionSnapshot() )
	{
		while ( pSnapshot->IsValid() )
		{
			Vector normal;
			pSnapshot->GetSurfaceNormal( normal );
			if ( normal.z < -0.7f )
				bGround = true;

			// remove this when clamp works better
			if ( normal.z > -0.99f )
			{
				IPhysicsObject *pOther = pSnapshot->GetObject( 1 );
				if ( pOther && ( !pOther->IsMoveable() || pOther->GetMass() > m_flPushableMassLimit ) )
					limitVel = 0.0f;

				const float pushSpeed = DotProduct( lastImpulseHL, normal );
				const float contactVel = pSnapshot->GetNormalForce() * invMass;
				const float pushTotal = pushSpeed + contactVel;
				if ( pushTotal > limitVel )
					normalList.AddNormal( normal );
			}
			pSnapshot->NextFrictionData();
		}
		m_pObject->DestroyFrictionSnapshot( pSnapshot );
	}

	const Vector clamped = normalList.ClampVector( lastImpulseHL, limitVel );
	const JPH::Vec3 limit = SourceToJoltVelocity( clamped - lastImpulseHL );
	linear += limit;
	m_lastImpulse += limit;

	if ( bGround )
	{
		const float gravDt = m_pObject->GetEnvironment()->GetPhysicsSystem().GetGravity().Length() * dt;
		// moving down? Press down with full gravity and no more (down = -z).
		if ( m_lastImpulse.GetZ() <= 0.0f )
		{
			const float delta = gravDt + m_lastImpulse.GetZ();
			linear.SetZ( linear.GetZ() - delta );
			m_lastImpulse.SetZ( m_lastImpulse.GetZ() - delta );
		}
	}

	// if we have time left, subtract it off
	m_flSecondsToArrival -= dt;
	if ( m_flSecondsToArrival < 0.0f )
		m_flSecondsToArrival = 0.0f;

	JoltShadowWriteVelocity( m_pObject, dt, linear, angularLocal, gravityDt );
}

bool CJoltPlayerController::IsInContact( void )
{
	if ( !m_pObject || !m_pObject->IsCollisionEnabled() )
		return false;

	bool bContact = false;
	if ( IPhysicsFrictionSnapshot *pSnapshot = m_pObject->CreateFrictionSnapshot() )
	{
		while ( pSnapshot->IsValid() )
		{
			IPhysicsObject *pOther = pSnapshot->GetObject( 1 );
			// skip static / pinned objects and game-controlled shadows;
			// otherwise we're in contact with something physically simulated
			if ( pOther && pOther->IsCollisionEnabled() && pOther->IsMoveable() && !ToJoltObject( pOther )->IsControlledByGame() )
			{
				bContact = true;
				break;
			}
			pSnapshot->NextFrictionData();
		}
		m_pObject->DestroyFrictionSnapshot( pSnapshot );
	}
	return bContact;
}

int CJoltPlayerController::GetShadowPosition( Vector *position, QAngle *angles )
{
	if ( !m_pObject )
	{
		if ( position )
			position->Init();
		if ( angles )
			angles->Init();
		return 0;
	}
	// IVP calc_at_matrix( next PSI ): CJoltObject extrapolates one step.
	return m_pObject->GetShadowPosition( position, angles );
}

void CJoltPlayerController::GetShadowVelocity( Vector *velocity )
{
	if ( !velocity )
		return;
	JPH::Body *pBody = m_pObject ? m_pObject->GetBody() : nullptr;
	if ( !pBody || pBody->IsStatic() )
	{
		velocity->Init();
		return;
	}

	JPH::Vec3 speed = pBody->GetLinearVelocity();
	if ( m_pGround && m_pGround->GetBody() && !m_pGround->GetBody()->IsStatic() )
	{
		Vector worldGround;
		m_pGround->LocalToWorld( &worldGround, m_groundPosition );
		speed -= m_pGround->GetBody()->GetPointVelocity( SourceToJoltRPosition( worldGround ) );
	}
	*velocity = JoltToSourceVelocity( speed );
}

void CJoltPlayerController::StepUp( float height )
{
	if ( height == 0.0f || !m_pObject || !m_pObject->GetBody() )
		return;

	JPH::Body *pBody = m_pObject->GetBody();
	const JPH::RVec3 position = pBody->GetPosition() + JPH::RVec3( 0.0f, 0.0f, SourceToJoltDistance( height ) );
	m_pObject->GetEnvironment()->GetBodyInterface().SetPositionAndRotation( m_pObject->GetBodyID(), position, pBody->GetRotation(), JPH::EActivation::DontActivate );
}

void CJoltPlayerController::Jump()
{
	// IVP: disabled (#if 0 "float for one tick").
}

void CJoltPlayerController::GetLastImpulse( Vector *pOut )
{
	if ( pOut )
		*pOut = JoltToSourceImpulse( m_lastImpulse );
}

void CJoltPlayerController::SetPushMassLimit( float maxPushMass )		{ m_flPushableMassLimit = maxPushMass; }
void CJoltPlayerController::SetPushSpeedLimit( float maxPushSpeed )	{ m_flPushableSpeedLimit = maxPushSpeed; }
float CJoltPlayerController::GetPushMassLimit()						{ return m_flPushableMassLimit; }
float CJoltPlayerController::GetPushSpeedLimit()					{ return m_flPushableSpeedLimit; }

bool CJoltPlayerController::WasFrozen()
{
	// IVP reported IVP_Core::temporarily_unmovable (core frozen by the
	// solver). Jolt never freezes bodies; the closest state is a body that is
	// no longer dynamic (motion disabled) while under player control.
	return m_bWasFrozen;
}
