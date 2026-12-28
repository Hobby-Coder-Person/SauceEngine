//=============================================================================
// vphysics_jolt - constraints (IPhysicsConstraint / IPhysicsConstraintGroup).
//
// Type mapping (IVP/Havok -> Jolt):
//   ragdoll    -> SixDOFConstraint (pyramid swing, per-axis asymmetric limits,
//                 per-axis friction / velocity motors). The twist axis is chosen
//                 like hk_Ragdoll_Constraint_BP_Builder: the constraint axis with
//                 the largest inverse virtual mass.
//   hinge      -> HingeConstraint (limits centered so Jolt's [-pi,0]/[0,pi]
//                 range rule holds; friction = velocity motor with target 0).
//   fixed      -> FixedConstraint
//   ballsocket -> PointConstraint
//   sliding    -> SliderConstraint (limits centered; friction / linear motor)
//   pulley     -> PulleyConstraint
//   length     -> DistanceConstraint (min/max)
//
// All constraints are built in EConstraintSpace::LocalToBodyCOM: Source object
// space (origin relative, inches) -> meters minus the shape center of mass.
// Static / world objects use their own (static) Jolt body; a null object maps
// to JPH::Body::sFixedToWorld and its "local" space is world space.
//
// Sign conventions: Source ragdoll limits are counter-clockwise rotations of
// the attached frame relative to the reference frame about the constraint
// axes after the useClockwiseRotations flip (IVP negates + swaps when the flag
// is set; .phy data always sets it). Havok hinge limits are clockwise (see
// IVP ConvertRagdollToHinge), so hinge limits / motor speeds are negated.
//
// Motor / friction values: Havok's hk_Constraint_Limit::m_joint_friction is
// already a force/torque [Nm] (constraint_limit.h), and game code passes
// e.g. speed*load*mass/TICK_INTERVAL, so values are used directly (only unit
// converted). For parity, the Havok local-constraint-system epsilon (0.2,
// hk_Local_Constraint_System::get_epsilon) is applied where Havok applies it:
// at init of ragdoll and prismatic limits (init_angular_limit / init_limit
// scale friction AND desired velocity), and only for non-breakable
// constraints (breakable ones are built with sys == NULL -> factor 1).
// Hinge init and the runtime SetAngularMotor / SetLinearMotor calls
// (set_motor / set_friction / update_friction) apply no epsilon.
//
// Breaking: CheckBreak() (called by CJoltEnvironment::PostStep) compares the
// impulses Jolt applied last step (GetTotalLambda*) against forceLimit
// (kg*in/s -> kg*m/s) and torqueLimit (deg -> rad, kg*m^2/s). On break the
// constraint is deactivated and IPhysicsConstraintEvent::ConstraintBroken is
// fired directly (like hk_Breakable_Constraint); CheckBreak returns true. The
// handler may destroy the constraint, so the caller must not touch it after a
// true return (iterate over a copy).
//=============================================================================

#include "jolt_internal.h"

namespace
{
	constexpr float kUnbreakableLimit	= 1e12f;
	constexpr float kAngleEps			= 1e-5f;
	constexpr float kHavokLCSEpsilon	= 0.2f;		// hk_Local_Constraint_System::get_epsilon()

	// Live constraint groups (main thread only). Lets a constraint survive its
	// group being destroyed first without touching freed memory.
	std::unordered_set<const CJoltConstraintGroup *> &LiveGroups()
	{
		static std::unordered_set<const CJoltConstraintGroup *> s_groups;
		return s_groups;
	}

	inline bool IsLiveGroup( const CJoltConstraintGroup *pGroup )
	{
		return pGroup && LiveGroups().count( pGroup ) != 0;
	}

	inline bool IsBreakable( const constraint_breakableparams_t &c )
	{
		return ( c.forceLimit > 0.0f && c.forceLimit < kUnbreakableLimit ) ||
			   ( c.torqueLimit > 0.0f && c.torqueLimit < kUnbreakableLimit );
	}

	inline float SafeTimestep( CJoltEnvironment *pEnv )
	{
		const float dt = pEnv ? pEnv->GetTimestep() : kJoltDefaultTimestep;
		return dt > 1e-6f ? dt : kJoltDefaultTimestep;
	}

	inline JPH::Vec3 BodyCOM( const JPH::Body &body )
	{
		if ( &body == &JPH::Body::sFixedToWorld || !body.GetShape() )
			return JPH::Vec3::sZero();
		return body.GetShape()->GetCenterOfMass();
	}

	// Source object-space point (inches) -> Jolt LocalToBodyCOM point (meters).
	inline JPH::Vec3 LocalPointToCOM( const JPH::Body &body, const Vector &localInches )
	{
		return SourceToJoltPosition( localInches ) - BodyCOM( body );
	}

	inline JPH::Vec3 MatrixColumn( const matrix3x4_t &m, int col )
	{
		return JPH::Vec3( m[0][col], m[1][col], m[2][col] ).NormalizedOr( JPH::Vec3::sAxisX() );
	}

	inline float ClampAngle( float a )
	{
		return Clamp( a, -JPH::JPH_PI, JPH::JPH_PI );
	}

	void WakeBody( CJoltEnvironment *pEnv, const JPH::Body *pBody )
	{
		if ( !pEnv || !pBody || pBody == &JPH::Body::sFixedToWorld )
			return;
		if ( pBody->GetID().IsInvalid() || pBody->IsStatic() || pBody->IsActive() || !pBody->IsInBroadPhase() )
			return;
		pEnv->GetBodyInterface().ActivateBody( pBody->GetID() );
	}

	void WakeConstraintBodies( CJoltEnvironment *pEnv, const JPH::TwoBodyConstraint *pC )
	{
		if ( !pC )
			return;
		WakeBody( pEnv, pC->GetBody1() );
		WakeBody( pEnv, pC->GetBody2() );
	}

	void SetJoltConstraintEnabled( CJoltEnvironment *pEnv, JPH::TwoBodyConstraint *pC, bool bEnable )
	{
		if ( !pC || pC->GetEnabled() == bEnable )
			return;
		pC->SetEnabled( bEnable );
		WakeConstraintBodies( pEnv, pC );
	}

	// Should the Jolt constraint currently be enabled?
	inline bool WantEnabled( const CJoltConstraint *pConstraint )
	{
		if ( !pConstraint->IsActive() )
			return false;
		const CJoltConstraintGroup *pGroup = pConstraint->GetGroup();
		if ( IsLiveGroup( pGroup ) && !pGroup->IsActive() )
			return false;
		return true;
	}

	inline float Vec2Length( const JPH::Vector<2> &v )
	{
		return sqrtf( v[0] * v[0] + v[1] * v[1] );
	}

	// World-space anchor error of a point-like constraint (meters), 0 if n/a.
	float ConstraintAnchorError( const JPH::TwoBodyConstraint *pC )
	{
		if ( !pC || !pC->GetEnabled() )
			return 0.0f;

		switch ( pC->GetSubType() )
		{
		case JPH::EConstraintSubType::Point:
		case JPH::EConstraintSubType::Fixed:
		case JPH::EConstraintSubType::Hinge:
			break;
		case JPH::EConstraintSubType::SixDOF:
			if ( !static_cast<const JPH::SixDOFConstraint *>( pC )->IsFixedAxis( JPH::SixDOFConstraintSettings::TranslationX ) )
				return 0.0f;
			break;
		default:
			return 0.0f;
		}

		const JPH::Body *b1 = pC->GetBody1();
		const JPH::Body *b2 = pC->GetBody2();
		const JPH::RVec3 p1 = b1->GetCenterOfMassTransform() * pC->GetConstraintToBody1Matrix().GetTranslation();
		const JPH::RVec3 p2 = b2->GetCenterOfMassTransform() * pC->GetConstraintToBody2Matrix().GetTranslation();
		return JPH::Vec3( p2 - p1 ).Length();
	}

	// Angular inverse virtual mass of an object about a world axis (+ lever arm
	// term), as used by hk_Ragdoll_Constraint_BP_Builder to pick the twist axis.
	float InverseVirtualMass( CJoltObject *pObject, const Vector &axisWorld, const Vector &pivotWorld )
	{
		if ( !pObject || pObject->IsStatic() )
			return 0.0f;

		Vector axisLocal;
		pObject->WorldToLocalVector( &axisLocal, axisWorld );
		const Vector invI = pObject->GetInvInertia();
		float inv = axisLocal.x * axisLocal.x * invI.x + axisLocal.y * axisLocal.y * invI.y + axisLocal.z * axisLocal.z * invI.z;

		Vector comWorld;
		pObject->LocalToWorld( &comWorld, pObject->GetMassCenterLocalSpace() );
		const Vector r = ( pivotWorld - comWorld ) * kInchesToMeters;
		const Vector c = CrossProduct( r, axisWorld );
		inv += c.LengthSqr() * pObject->GetInvMass();
		return inv;
	}

	const char *ConstraintTypeName( EJoltConstraintType type )
	{
		switch ( type )
		{
		case JOLT_CONSTRAINT_RAGDOLL:		return "ragdoll (SixDOF)";
		case JOLT_CONSTRAINT_HINGE:			return "hinge";
		case JOLT_CONSTRAINT_FIXED:			return "fixed";
		case JOLT_CONSTRAINT_SLIDING:		return "sliding";
		case JOLT_CONSTRAINT_BALLSOCKET:	return "ballsocket";
		case JOLT_CONSTRAINT_PULLEY:		return "pulley";
		case JOLT_CONSTRAINT_LENGTH:		return "length";
		default:							return "unknown";
		}
	}

	using EAxis = JPH::SixDOFConstraintSettings::EAxis;
}

//=============================================================================
// CJoltConstraintGroup
//=============================================================================
CJoltConstraintGroup::CJoltConstraintGroup( CJoltEnvironment *pEnv, const constraint_groupparams_t &params )
	: m_pEnv( pEnv ), m_params( params )
{
	m_errorTicks = -1;	// tick index of the first observed error, -1 = none
	LiveGroups().insert( this );
}

CJoltConstraintGroup::~CJoltConstraintGroup()
{
	LiveGroups().erase( this );
	// Constraints are normally destroyed before their group. Any left over
	// become inert (IVP deleted the LCS and with it the Havok constraints).
	for ( int i = 0; i < m_constraints.Count(); ++i )
	{
		SetJoltConstraintEnabled( m_pEnv, m_constraints[i]->GetJoltConstraint(), false );
	}
	m_constraints.Purge();
}

void CJoltConstraintGroup::Activate()
{
	m_bActive = true;
	for ( int i = 0; i < m_constraints.Count(); ++i )
	{
		m_constraints[i]->Activate();
	}
}

bool CJoltConstraintGroup::IsInErrorState()
{
	if ( !m_bActive )
		return false;
	if ( m_bErrorState )
		return true;

	float maxError = 0.0f;
	for ( int i = 0; i < m_constraints.Count(); ++i )
	{
		maxError = Max( maxError, ConstraintAnchorError( m_constraints[i]->GetJoltConstraint() ) );
	}

	const float tolerance = SourceToJoltDistance( m_params.errorTolerance );
	if ( tolerance <= 0.0f || maxError <= tolerance )
	{
		m_errorTicks = -1;
		return false;
	}

	// Error ticks are measured in simulation steps (as IVP) using the
	// environment clock; the error is sampled whenever the game asks.
	const float timestep = SafeTimestep( m_pEnv );
	const int nowTick = (int)( m_pEnv->GetSimulationTime() / timestep );
	if ( m_errorTicks < 0 )
		m_errorTicks = nowTick;
	if ( nowTick - m_errorTicks >= m_params.minErrorTicks )
		m_bErrorState = true;
	return m_bErrorState;
}

void CJoltConstraintGroup::ClearErrorState()
{
	m_bErrorState = false;
	m_errorTicks = -1;
}

void CJoltConstraintGroup::GetErrorParams( constraint_groupparams_t *pParams )
{
	if ( pParams )
		*pParams = m_params;
}

void CJoltConstraintGroup::SetErrorParams( const constraint_groupparams_t &params )
{
	// IVP only changes the error ticks / tolerance, not the iterations.
	m_params.minErrorTicks = params.minErrorTicks;
	m_params.errorTolerance = params.errorTolerance;
}

void CJoltConstraintGroup::SolvePenetration( IPhysicsObject *pObj0, IPhysicsObject *pObj1 )
{
	if ( !pObj0 || !pObj1 || pObj0 == pObj1 || m_pEnv->IsInJoltUpdate() )
		return;

	CJoltObject *p0 = ToJoltObject( pObj0 );
	CJoltObject *p1 = ToJoltObject( pObj1 );
	JPH::Body *b0 = p0->GetBody();
	JPH::Body *b1 = p1->GetBody();
	if ( !b0 || !b1 )
		return;

	const float inv0 = p0->IsStatic() ? 0.0f : p0->GetInvMass();
	const float inv1 = p1->IsStatic() ? 0.0f : p1->GetInvMass();
	if ( inv0 + inv1 <= 0.0f )
		return;

	// Find the deepest penetration between the two shapes and push them apart
	// along it, split by inverse mass (hk_Local_Constraint_System::solve_penetration
	// equivalent, single pass).
	JPH::CollideShapeSettings settings;
	settings.mActiveEdgeMode = JPH::EActiveEdgeMode::CollideOnlyWithActive;
	JPH::AllHitCollisionCollector<JPH::CollideShapeCollector> collector;
	JPH::CollisionDispatch::sCollideShapeVsShape( b0->GetShape(), b1->GetShape(),
		JPH::Vec3::sReplicate( 1.0f ), JPH::Vec3::sReplicate( 1.0f ),
		b0->GetCenterOfMassTransform(), b1->GetCenterOfMassTransform(),
		JPH::SubShapeIDCreator(), JPH::SubShapeIDCreator(), settings, collector );

	float bestDepth = 0.0f;
	JPH::Vec3 bestAxis = JPH::Vec3::sZero();
	for ( const JPH::CollideShapeResult &hit : collector.mHits )
	{
		if ( hit.mPenetrationDepth > bestDepth && hit.mPenetrationAxis.LengthSq() > 1e-12f )
		{
			bestDepth = hit.mPenetrationDepth;
			bestAxis = hit.mPenetrationAxis.Normalized();
		}
	}
	if ( bestDepth <= 0.0f )
		return;

	// Penetration axis = direction to move body 1 (shape 2) out of collision.
	const float share1 = inv1 / ( inv0 + inv1 );
	const float share0 = 1.0f - share1;
	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	if ( share0 > 0.0f )
		bi.SetPosition( b0->GetID(), b0->GetPosition() - bestAxis * ( bestDepth * share0 ), JPH::EActivation::Activate );
	if ( share1 > 0.0f )
		bi.SetPosition( b1->GetID(), b1->GetPosition() + bestAxis * ( bestDepth * share1 ), JPH::EActivation::Activate );
}

void CJoltConstraintGroup::AddConstraint( CJoltConstraint *pConstraint )
{
	if ( pConstraint && m_constraints.Find( pConstraint ) == m_constraints.InvalidIndex() )
		m_constraints.AddToTail( pConstraint );
}

void CJoltConstraintGroup::RemoveConstraint( CJoltConstraint *pConstraint )
{
	m_constraints.FindAndRemove( pConstraint );
}

//=============================================================================
// CJoltConstraint
//=============================================================================
CJoltConstraint::CJoltConstraint( CJoltEnvironment *pEnv, CJoltObject *pReferenceObject, CJoltObject *pAttachedObject, CJoltConstraintGroup *pGroup, EJoltConstraintType type )
	: m_pEnv( pEnv ), m_pReferenceObject( pReferenceObject ), m_pAttachedObject( pAttachedObject ), m_pGroup( pGroup ), m_type( type )
{
	m_breakParams.Defaults();
	SetIdentityMatrix( m_constraintToReference );
	SetIdentityMatrix( m_constraintToAttached );

	if ( m_pReferenceObject )
		m_pReferenceObject->AddConstraint( this );
	if ( m_pAttachedObject && m_pAttachedObject != m_pReferenceObject )
		m_pAttachedObject->AddConstraint( this );
	if ( m_pGroup )
		m_pGroup->AddConstraint( this );
}

CJoltConstraint::~CJoltConstraint()
{
	RemoveFromSystem();
	m_pConstraint = nullptr;

	if ( m_pReferenceObject )
		m_pReferenceObject->RemoveConstraint( this );
	if ( m_pAttachedObject && m_pAttachedObject != m_pReferenceObject )
		m_pAttachedObject->RemoveConstraint( this );
	m_pReferenceObject = nullptr;
	m_pAttachedObject = nullptr;

	if ( IsLiveGroup( m_pGroup ) )
		m_pGroup->RemoveConstraint( this );
	m_pGroup = nullptr;
}

JPH::Body &CJoltConstraint::GetJoltBody( CJoltObject *pObject ) const
{
	if ( pObject && pObject->GetBody() )
		return *pObject->GetBody();
	return JPH::Body::sFixedToWorld;
}

void CJoltConstraint::AddToSystem()
{
	if ( m_pConstraint && !m_bInSystem )
	{
		m_pEnv->GetPhysicsSystem().AddConstraint( m_pConstraint.GetPtr() );
		m_bInSystem = true;
	}
}

void CJoltConstraint::RemoveFromSystem()
{
	if ( m_pConstraint && m_bInSystem )
	{
		WakeConstraintBodies( m_pEnv, m_pConstraint.GetPtr() );
		m_pEnv->GetPhysicsSystem().RemoveConstraint( m_pConstraint.GetPtr() );
	}
	m_bInSystem = false;
}

// Shared tail of every Init*: breakable params, group iterations, add to the
// system and apply the initial active state.
static bool FinishJoltConstraintInit( CJoltEnvironment *pEnv, CJoltConstraint *pThis, JPH::TwoBodyConstraint *pC, CJoltConstraintGroup *pGroup, bool bActive )
{
	if ( !pC )
		return false;
	pC->SetUserData( (JPH::uint64)(uintptr_t)pThis );
	if ( IsLiveGroup( pGroup ) && pGroup->GetAdditionalIterations() > 0 )
	{
		const JPH::uint base = pEnv->GetPhysicsSystem().GetPhysicsSettings().mNumVelocitySteps;
		pC->SetNumVelocityStepsOverride( Min<JPH::uint>( 255u, base + (JPH::uint)pGroup->GetAdditionalIterations() ) );
	}
	pC->SetEnabled( false );
	(void)bActive;
	return true;
}

#define JOLT_CONSTRAINT_FINISH( breakable, active )												\
	do {																						\
		if ( !FinishJoltConstraintInit( m_pEnv, this, m_pConstraint.GetPtr(), m_pGroup, active ) )	\
			return false;																		\
		m_breakParams = ( breakable );															\
		m_breakParams.isActive = ( active );													\
		m_flForceLimitJolt = ( m_breakParams.forceLimit > 0.0f && m_breakParams.forceLimit < kUnbreakableLimit ) ? SourceToJoltDistance( m_breakParams.forceLimit ) : 0.0f;	\
		m_flTorqueLimitJolt = ( m_breakParams.torqueLimit > 0.0f && m_breakParams.torqueLimit < kUnbreakableLimit ) ? SourceToJoltAngle( m_breakParams.torqueLimit ) : 0.0f;	\
		AddToSystem();																			\
		m_bActive = ( active );																	\
		SetJoltConstraintEnabled( m_pEnv, m_pConstraint.GetPtr(), WantEnabled( this ) );		\
		return true;																			\
	} while ( 0 )

//-----------------------------------------------------------------------------
// Ragdoll -> SixDOF
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitRagdoll( const constraint_ragdollparams_t &ragdoll )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	m_constraintToReference = ragdoll.constraintToReference;
	m_constraintToAttached = ragdoll.constraintToAttached;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	// Limits per Source constraint axis, counter-clockwise radians.
	float lo[3], hi[3];
	for ( int i = 0; i < 3; ++i )
	{
		float a = SourceToJoltAngle( ragdoll.axes[i].minRotation );
		float b = SourceToJoltAngle( ragdoll.axes[i].maxRotation );
		if ( ragdoll.useClockwiseRotations )
		{
			const float t = a;
			a = -b;
			b = -t;
		}
		if ( a > b )
			std::swap( a, b );
		lo[i] = a;
		hi[i] = b;
	}

	// Twist axis: largest inverse virtual mass (Havok ragdoll builder rule).
	matrix3x4_t refToWorld, constraintToWorld;
	if ( m_pReferenceObject )
		m_pReferenceObject->GetPositionMatrix( &refToWorld );
	else
		SetIdentityMatrix( refToWorld );
	ConcatTransforms( refToWorld, ragdoll.constraintToReference, constraintToWorld );
	const Vector pivotWorld = SourceMatrixOrigin( constraintToWorld );

	int twist = 0;
	float bestInv = -1.0f;
	for ( int i = 0; i < 3; ++i )
	{
		Vector axisWorld( constraintToWorld[0][i], constraintToWorld[1][i], constraintToWorld[2][i] );
		VectorNormalize( axisWorld );
		const float inv = InverseVirtualMass( m_pReferenceObject, axisWorld, pivotWorld ) + InverseVirtualMass( m_pAttachedObject, axisWorld, pivotWorld );
		if ( inv > bestInv )
		{
			bestInv = inv;
			twist = i;
		}
	}
	// Jolt axis j (X twist, Y, Z) <- Source axis (twist + j) % 3 (keeps handedness).
	int srcAxis[3] = { twist, ( twist + 1 ) % 3, ( twist + 2 ) % 3 };

	JPH::SixDOFConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mSwingType = JPH::ESwingType::Pyramid;
	s.mPosition1 = LocalPointToCOM( body1, SourceMatrixOrigin( ragdoll.constraintToReference ) );
	s.mAxisX1 = MatrixColumn( ragdoll.constraintToReference, srcAxis[0] );
	s.mAxisY1 = MatrixColumn( ragdoll.constraintToReference, srcAxis[1] );
	s.mPosition2 = LocalPointToCOM( body2, SourceMatrixOrigin( ragdoll.constraintToAttached ) );
	s.mAxisX2 = MatrixColumn( ragdoll.constraintToAttached, srcAxis[0] );
	s.mAxisY2 = MatrixColumn( ragdoll.constraintToAttached, srcAxis[1] );

	for ( int t = EAxis::TranslationX; t <= EAxis::TranslationZ; ++t )
	{
		if ( ragdoll.onlyAngularLimits )
			s.MakeFreeAxis( (EAxis)t );
		else
			s.MakeFixedAxis( (EAxis)t );
	}

	// Havok init_angular_limit scales friction and desired velocity by the LCS
	// epsilon (0.2); breakable constraints are created without an LCS (1.0).
	const float eps = IsBreakable( ragdoll.constraint ) ? 1.0f : kHavokLCSEpsilon;
	const float refMass = m_pReferenceObject ? m_pReferenceObject->GetMass() : 1.0f;
	const float sign = ragdoll.useClockwiseRotations ? -1.0f : 1.0f;
	bool bMotor[3] = { false, false, false };
	JPH::Vec3 targetAngVel = JPH::Vec3::sZero();

	for ( int j = 0; j < 3; ++j )
	{
		const int src = srcAxis[j];
		const EAxis axis = (EAxis)( EAxis::RotationX + j );
		const float range = hi[src] - lo[src];
		if ( range <= kAngleEps )
			s.MakeFixedAxis( axis );
		else if ( range >= 2.0f * JPH::JPH_PI - kAngleEps )
			s.MakeFreeAxis( axis );
		else
			s.SetLimitedAxis( axis, ClampAngle( lo[src] ), ClampAngle( hi[src] ) );

		// IVP: set_motor( DEG2RAD(angularVelocity), torque * refMass ) [Nm], then * eps.
		const constraint_axislimit_t &ax = ragdoll.axes[src];
		const float maxTorque = fabsf( ax.torque * refMass ) * eps;
		if ( ax.angularVelocity != 0.0f && maxTorque > 0.0f )
		{
			s.mMotorSettings[axis].SetTorqueLimit( maxTorque );
			targetAngVel.SetComponent( j, sign * SourceToJoltAngle( ax.angularVelocity ) * eps );
			bMotor[j] = true;
		}
		else if ( maxTorque > 0.0f )
		{
			s.mMaxFriction[axis] = maxTorque;
		}
	}

	JPH::SixDOFConstraint *pSixDOF = static_cast<JPH::SixDOFConstraint *>( s.Create( body1, body2 ) );
	m_pConstraint = pSixDOF;
	if ( !pSixDOF )
		return false;
	for ( int j = 0; j < 3; ++j )
	{
		if ( bMotor[j] )
			pSixDOF->SetMotorState( (EAxis)( EAxis::RotationX + j ), JPH::EMotorState::Velocity );
	}
	pSixDOF->SetTargetAngularVelocityCS( targetAngVel );

	JOLT_CONSTRAINT_FINISH( ragdoll.constraint, ragdoll.isActive );
}

//-----------------------------------------------------------------------------
// Hinge
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitHinge( const constraint_hingeparams_t &hinge )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	Vector axisWorld = hinge.worldAxisDirection;
	if ( VectorNormalize( axisWorld ) < 1e-6f )
		axisWorld.Init( 0, 0, 1 );

	const JPH::Vec3 axis = SourceToJoltDirection( axisWorld );
	const JPH::Vec3 perp = axis.GetNormalizedPerpendicular();
	const JPH::RVec3 point = SourceToJoltRPosition( hinge.worldPosition );

	// Havok hinge limits are clockwise: Jolt (CCW, body2 relative to body1)
	// range is [-max, -min]. Jolt needs min in [-pi,0] and max in [0,pi], so
	// center the range by rotating body 1's normal axis by the midpoint.
	float mid = 0.0f, half = JPH::JPH_PI;
	const bool bLimited = hinge.hingeAxis.minRotation != hinge.hingeAxis.maxRotation;
	if ( bLimited )
	{
		float a = -SourceToJoltAngle( hinge.hingeAxis.maxRotation );
		float b = -SourceToJoltAngle( hinge.hingeAxis.minRotation );
		if ( a > b )
			std::swap( a, b );
		mid = 0.5f * ( a + b );
		half = Min( 0.5f * ( b - a ), JPH::JPH_PI );
	}

	JPH::HingeConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::WorldSpace;
	s.mPoint1 = point;
	s.mPoint2 = point;
	s.mHingeAxis1 = axis;
	s.mHingeAxis2 = axis;
	s.mNormalAxis1 = JPH::Quat::sRotation( axis, mid ) * perp;
	s.mNormalAxis2 = perp;
	if ( bLimited )
	{
		s.mLimitsMin = -half;
		s.mLimitsMax = half;
	}

	bool bMotor = false;
	if ( hinge.hingeAxis.torque != 0.0f )
	{
		// IVP set_angular_motor( DEG2RAD(vel), DEG2RAD(torque) ): m_joint_friction
		// is a torque [Nm]; hinge init copies the limit without LCS epsilon.
		s.mMotorSettings.SetTorqueLimit( SourceToJoltAngle( fabsf( hinge.hingeAxis.torque ) ) );
		bMotor = true;
	}

	JPH::HingeConstraint *pHinge = static_cast<JPH::HingeConstraint *>( s.Create( body1, body2 ) );
	m_pConstraint = pHinge;
	if ( !pHinge )
		return false;
	if ( bMotor )
	{
		pHinge->SetMotorState( JPH::EMotorState::Velocity );
		pHinge->SetTargetAngularVelocity( -SourceToJoltAngle( hinge.hingeAxis.angularVelocity ) );
	}

	// Constraint frames for GetConstraintTransform bookkeeping (origin on axis).
	if ( m_pReferenceObject )
	{
		Vector local;
		m_pReferenceObject->WorldToLocal( &local, hinge.worldPosition );
		MatrixSetColumn( local, 3, m_constraintToReference );
	}
	if ( m_pAttachedObject )
	{
		Vector local;
		m_pAttachedObject->WorldToLocal( &local, hinge.worldPosition );
		MatrixSetColumn( local, 3, m_constraintToAttached );
	}

	JOLT_CONSTRAINT_FINISH( hinge.constraint, hinge.constraint.isActive );
}

//-----------------------------------------------------------------------------
// Fixed
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitFixed( const constraint_fixedparams_t &fixed )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	// attachedRefXform maps attached space -> reference space: the constraint
	// frame is the attached object's frame.
	m_constraintToReference = fixed.attachedRefXform;
	SetIdentityMatrix( m_constraintToAttached );

	JPH::FixedConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mAutoDetectPoint = false;
	s.mPoint1 = LocalPointToCOM( body1, SourceMatrixOrigin( fixed.attachedRefXform ) );
	s.mAxisX1 = MatrixColumn( fixed.attachedRefXform, 0 );
	s.mAxisY1 = MatrixColumn( fixed.attachedRefXform, 1 );
	s.mPoint2 = LocalPointToCOM( body2, vec3_origin );
	s.mAxisX2 = JPH::Vec3::sAxisX();
	s.mAxisY2 = JPH::Vec3::sAxisY();

	m_pConstraint = s.Create( body1, body2 );
	JOLT_CONSTRAINT_FINISH( fixed.constraint, fixed.constraint.isActive );
}

//-----------------------------------------------------------------------------
// Sliding -> Slider
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitSliding( const constraint_slidingparams_t &sliding )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	m_constraintToReference = sliding.attachedRefXform;
	SetIdentityMatrix( m_constraintToAttached );

	Vector axisRef = sliding.slideAxisRef;
	if ( VectorNormalize( axisRef ) < 1e-6f )
		axisRef.Init( 1, 0, 0 );
	const JPH::Vec3 axis1 = SourceToJoltDirection( axisRef );
	const JPH::Vec3 normal1 = axis1.GetNormalizedPerpendicular();

	// Same directions in attached space (rotation part of attachedRefXform^-1).
	Vector axisAtt, normalAtt;
	VectorIRotate( axisRef, sliding.attachedRefXform, axisAtt );
	VectorIRotate( JoltToSourceDirection( normal1 ), sliding.attachedRefXform, normalAtt );

	// Slider position 0 = attached origin at attachedRefXform's origin. Jolt
	// needs min <= 0 <= max: shift point 1 to the middle of the range.
	const bool bLimited = sliding.limitMin != sliding.limitMax;
	float mid = 0.0f, half = 0.0f;
	if ( bLimited )
	{
		const float a = Min( sliding.limitMin, sliding.limitMax );
		const float b = Max( sliding.limitMin, sliding.limitMax );
		mid = 0.5f * ( a + b );
		half = 0.5f * ( b - a );
	}
	const Vector point1Ref = SourceMatrixOrigin( sliding.attachedRefXform ) + axisRef * mid;

	JPH::SliderConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mAutoDetectPoint = false;
	s.mPoint1 = LocalPointToCOM( body1, point1Ref );
	s.mSliderAxis1 = axis1;
	s.mNormalAxis1 = normal1;
	s.mPoint2 = LocalPointToCOM( body2, vec3_origin );
	s.mSliderAxis2 = SourceToJoltDirection( axisAtt ).NormalizedOr( JPH::Vec3::sAxisX() );
	s.mNormalAxis2 = SourceToJoltDirection( normalAtt ).NormalizedOr( JPH::Vec3::sAxisY() );
	if ( bLimited )
	{
		s.mLimitsMin = -SourceToJoltDistance( half );
		s.mLimitsMax = SourceToJoltDistance( half );
	}

	// Havok prismatic init_limit scales friction and desired velocity by the
	// LCS epsilon (0.2); breakable constraints have no LCS (1.0).
	const float eps = IsBreakable( sliding.constraint ) ? 1.0f : kHavokLCSEpsilon;
	bool bMotor = false;
	if ( sliding.friction != 0.0f )
	{
		const float maxForce = SourceToJoltDistance( fabsf( sliding.friction ) ) * eps;
		if ( sliding.velocity != 0.0f )
		{
			s.mMotorSettings.SetForceLimit( maxForce );
			bMotor = true;
		}
		else
		{
			s.mMaxFrictionForce = maxForce;
		}
	}

	JPH::SliderConstraint *pSlider = static_cast<JPH::SliderConstraint *>( s.Create( body1, body2 ) );
	m_pConstraint = pSlider;
	if ( !pSlider )
		return false;
	if ( bMotor )
	{
		pSlider->SetMotorState( JPH::EMotorState::Velocity );
		pSlider->SetTargetVelocity( SourceToJoltDistance( sliding.velocity ) * eps );
	}

	JOLT_CONSTRAINT_FINISH( sliding.constraint, sliding.constraint.isActive );
}

//-----------------------------------------------------------------------------
// Ballsocket -> Point
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitBallsocket( const constraint_ballsocketparams_t &ballsocket )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	AngleMatrix( vec3_angle, ballsocket.constraintPosition[0], m_constraintToReference );
	AngleMatrix( vec3_angle, ballsocket.constraintPosition[1], m_constraintToAttached );

	JPH::PointConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mPoint1 = LocalPointToCOM( body1, ballsocket.constraintPosition[0] );
	s.mPoint2 = LocalPointToCOM( body2, ballsocket.constraintPosition[1] );

	m_pConstraint = s.Create( body1, body2 );
	JOLT_CONSTRAINT_FINISH( ballsocket.constraint, ballsocket.constraint.isActive );
}

//-----------------------------------------------------------------------------
// Pulley
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitPulley( const constraint_pulleyparams_t &pulley )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	AngleMatrix( vec3_angle, pulley.objectPosition[0], m_constraintToReference );
	AngleMatrix( vec3_angle, pulley.objectPosition[1], m_constraintToAttached );

	const float totalLength = Max( 0.0f, SourceToJoltDistance( pulley.totalLength ) );

	JPH::PulleyConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mBodyPoint1 = LocalPointToCOM( body1, pulley.objectPosition[0] );
	s.mFixedPoint1 = SourceToJoltRPosition( pulley.pulleyPosition[0] );
	s.mBodyPoint2 = LocalPointToCOM( body2, pulley.objectPosition[1] );
	s.mFixedPoint2 = SourceToJoltRPosition( pulley.pulleyPosition[1] );
	s.mRatio = pulley.gearRatio > 0.0f ? pulley.gearRatio : 1.0f;
	s.mMaxLength = totalLength;
	s.mMinLength = pulley.isRigid ? totalLength : 0.0f;

	m_pConstraint = s.Create( body1, body2 );
	JOLT_CONSTRAINT_FINISH( pulley.constraint, pulley.constraint.isActive );
}

//-----------------------------------------------------------------------------
// Length -> Distance
//-----------------------------------------------------------------------------
bool CJoltConstraint::InitLength( const constraint_lengthparams_t &length )
{
	if ( m_pReferenceObject == m_pAttachedObject )
		return false;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );

	AngleMatrix( vec3_angle, length.objectPosition[0], m_constraintToReference );
	AngleMatrix( vec3_angle, length.objectPosition[1], m_constraintToAttached );

	const float maxLen = Max( 0.0f, SourceToJoltDistance( length.totalLength ) );
	const float minLen = Clamp( SourceToJoltDistance( length.minLength ), 0.0f, maxLen );

	JPH::DistanceConstraintSettings s;
	s.mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s.mPoint1 = LocalPointToCOM( body1, length.objectPosition[0] );
	s.mPoint2 = LocalPointToCOM( body2, length.objectPosition[1] );
	s.mMinDistance = minLen;
	s.mMaxDistance = maxLen;

	m_pConstraint = s.Create( body1, body2 );
	JOLT_CONSTRAINT_FINISH( length.constraint, length.constraint.isActive );
}

#undef JOLT_CONSTRAINT_FINISH

//-----------------------------------------------------------------------------
// IPhysicsConstraint
//-----------------------------------------------------------------------------
void CJoltConstraint::Activate( void )
{
	m_bActive = true;
	SetJoltConstraintEnabled( m_pEnv, m_pConstraint.GetPtr(), WantEnabled( this ) );
}

void CJoltConstraint::Deactivate( void )
{
	m_bActive = false;
	SetJoltConstraintEnabled( m_pEnv, m_pConstraint.GetPtr(), false );
}

void CJoltConstraint::SetGameData( void *gameData )
{
	m_pGameData = gameData;
}

void *CJoltConstraint::GetGameData( void ) const
{
	return m_pGameData;
}

IPhysicsObject *CJoltConstraint::GetReferenceObject( void ) const
{
	return m_pReferenceObject;
}

IPhysicsObject *CJoltConstraint::GetAttachedObject( void ) const
{
	return m_pAttachedObject;
}

void CJoltConstraint::SetLinearMotor( float speed, float maxLinearImpulse )
{
	if ( m_type != JOLT_CONSTRAINT_SLIDING || !m_pConstraint )
		return;

	JPH::SliderConstraint *pSlider = static_cast<JPH::SliderConstraint *>( m_pConstraint.GetPtr() );
	// hk_Prismatic_Constraint::set_motor: force [N], no LCS epsilon at runtime.
	const float maxForce = SourceToJoltDistance( fabsf( maxLinearImpulse ) );
	pSlider->GetMotorSettings().SetForceLimit( maxForce );
	pSlider->SetTargetVelocity( SourceToJoltDistance( speed ) );
	pSlider->SetMotorState( maxForce > 0.0f ? JPH::EMotorState::Velocity : JPH::EMotorState::Off );
	WakeConstraintBodies( m_pEnv, pSlider );
}

void CJoltConstraint::SetAngularMotor( float rotSpeed, float maxAngularImpulse )
{
	if ( !m_pConstraint )
		return;

	if ( m_type == JOLT_CONSTRAINT_RAGDOLL && rotSpeed == 0.0f )
	{
		// hk_Ragdoll_Constraint::update_friction -> set_friction on all axes:
		// friction torque [Nm], desired velocity zeroed (so stop any motor;
		// Jolt only applies friction when the axis motor is off).
		JPH::SixDOFConstraint *pSixDOF = static_cast<JPH::SixDOFConstraint *>( m_pConstraint.GetPtr() );
		const float friction = SourceToJoltAngle( fabsf( maxAngularImpulse ) );
		for ( int j = 0; j < 3; ++j )
		{
			const EAxis axis = (EAxis)( EAxis::RotationX + j );
			pSixDOF->SetMotorState( axis, JPH::EMotorState::Off );
			if ( !pSixDOF->IsFixedAxis( axis ) )
				pSixDOF->SetMaxFriction( axis, friction );
		}
		pSixDOF->SetTargetAngularVelocityCS( JPH::Vec3::sZero() );
		WakeConstraintBodies( m_pEnv, pSixDOF );
	}
	else if ( m_type == JOLT_CONSTRAINT_HINGE )
	{
		JPH::HingeConstraint *pHinge = static_cast<JPH::HingeConstraint *>( m_pConstraint.GetPtr() );
		// hk_Hinge_Constraint::set_motor: torque [Nm], no LCS epsilon at runtime.
		const float maxTorque = SourceToJoltAngle( fabsf( maxAngularImpulse ) );
		pHinge->GetMotorSettings().SetTorqueLimit( maxTorque );
		pHinge->SetTargetAngularVelocity( -SourceToJoltAngle( rotSpeed ) );
		pHinge->SetMotorState( maxTorque > 0.0f ? JPH::EMotorState::Velocity : JPH::EMotorState::Off );
		WakeConstraintBodies( m_pEnv, pHinge );
	}
}

void CJoltConstraint::UpdateRagdollTransforms( const matrix3x4_t &constraintToReference, const matrix3x4_t &constraintToAttached )
{
	if ( m_type != JOLT_CONSTRAINT_RAGDOLL || !m_pConstraint || m_pEnv->IsInJoltUpdate() )
		return;

	JPH::SixDOFConstraint *pOld = static_cast<JPH::SixDOFConstraint *>( m_pConstraint.GetPtr() );
	JPH::Ref<JPH::ConstraintSettings> settingsRef = pOld->GetConstraintSettings();
	JPH::SixDOFConstraintSettings *s = static_cast<JPH::SixDOFConstraintSettings *>( settingsRef.GetPtr() );
	if ( !s )
		return;

	// Recover which Source axis became Jolt's twist axis.
	const JPH::Vec3 oldTwist = pOld->GetConstraintToBody1Matrix().GetAxisX();
	int twist = 0;
	float best = -2.0f;
	for ( int i = 0; i < 3; ++i )
	{
		const float d = fabsf( oldTwist.Dot( MatrixColumn( m_constraintToReference, i ) ) );
		if ( d > best )
		{
			best = d;
			twist = i;
		}
	}
	const int axisY = ( twist + 1 ) % 3;

	m_constraintToReference = constraintToReference;
	m_constraintToAttached = constraintToAttached;

	JPH::Body &body1 = GetJoltBody( m_pReferenceObject );
	JPH::Body &body2 = GetJoltBody( m_pAttachedObject );
	s->mSpace = JPH::EConstraintSpace::LocalToBodyCOM;
	s->mPosition1 = LocalPointToCOM( body1, SourceMatrixOrigin( constraintToReference ) );
	s->mAxisX1 = MatrixColumn( constraintToReference, twist );
	s->mAxisY1 = MatrixColumn( constraintToReference, axisY );
	s->mPosition2 = LocalPointToCOM( body2, SourceMatrixOrigin( constraintToAttached ) );
	s->mAxisX2 = MatrixColumn( constraintToAttached, twist );
	s->mAxisY2 = MatrixColumn( constraintToAttached, axisY );

	JPH::SixDOFConstraint *pNew = static_cast<JPH::SixDOFConstraint *>( s->Create( body1, body2 ) );
	if ( !pNew )
		return;

	// Carry over runtime state that is not part of the settings.
	for ( int a = 0; a < EAxis::Num; ++a )
		pNew->SetMotorState( (EAxis)a, pOld->GetMotorState( (EAxis)a ) );
	pNew->SetTargetAngularVelocityCS( pOld->GetTargetAngularVelocityCS() );
	pNew->SetTargetVelocityCS( pOld->GetTargetVelocityCS() );
	pNew->SetUserData( pOld->GetUserData() );
	pNew->SetNumVelocityStepsOverride( pOld->GetNumVelocityStepsOverride() );
	pNew->SetNumPositionStepsOverride( pOld->GetNumPositionStepsOverride() );
	const bool bEnabled = pOld->GetEnabled();

	RemoveFromSystem();
	m_pConstraint = pNew;	// releases the old one
	pNew->SetEnabled( bEnabled );
	AddToSystem();
	WakeConstraintBodies( m_pEnv, pNew );
}

bool CJoltConstraint::GetConstraintTransform( matrix3x4_t *pConstraintToReference, matrix3x4_t *pConstraintToAttached ) const
{
	switch ( m_type )
	{
	case JOLT_CONSTRAINT_RAGDOLL:
	case JOLT_CONSTRAINT_BALLSOCKET:
	case JOLT_CONSTRAINT_FIXED:
		if ( !m_pConstraint )
			return false;
		if ( pConstraintToReference )
			*pConstraintToReference = m_constraintToReference;
		if ( pConstraintToAttached )
			*pConstraintToAttached = m_constraintToAttached;
		return true;
	default:
		return false;
	}
}

bool CJoltConstraint::GetConstraintParams( constraint_breakableparams_t *pParams ) const
{
	if ( !pParams || m_type == JOLT_CONSTRAINT_UNKNOWN || !m_pConstraint || !m_pReferenceObject || !m_pAttachedObject )
		return false;
	*pParams = m_breakParams;
	pParams->isActive = m_bActive;
	return true;
}

void CJoltConstraint::OutputDebugInfo()
{
	Msg( "Constraint %p: %s, %s, jolt %s, group %p\n", this, ConstraintTypeName( m_type ),
		m_bActive ? "active" : "inactive",
		m_pConstraint ? ( m_pConstraint->GetEnabled() ? "enabled" : "disabled" ) : "none",
		m_pGroup );
	Msg( "\treference %s, attached %s\n",
		m_pReferenceObject ? m_pReferenceObject->GetName() : "(none)",
		m_pAttachedObject ? m_pAttachedObject->GetName() : "(none)" );
	if ( IsBreakable( m_breakParams ) )
		Msg( "\tbreakable: force %.2f torque %.2f\n", m_breakParams.forceLimit, m_breakParams.torqueLimit );
	if ( IsLiveGroup( m_pGroup ) )
		Msg( "\tgroup %s, %d additional iterations\n", m_pGroup->IsActive() ? "active" : "inactive", m_pGroup->GetAdditionalIterations() );
}

//-----------------------------------------------------------------------------
// Internal
//-----------------------------------------------------------------------------
void CJoltConstraint::OnObjectDestroyed( CJoltObject *pObject )
{
	if ( pObject != m_pReferenceObject && pObject != m_pAttachedObject )
		return;

	// IVP event_object_deleted: the underlying constraint goes away, both
	// object pointers are cleared and the environment is notified.
	RemoveFromSystem();
	m_pConstraint = nullptr;

	CJoltObject *pOther = ( pObject == m_pReferenceObject ) ? m_pAttachedObject : m_pReferenceObject;
	if ( pOther && pOther != pObject )
		pOther->RemoveConstraint( this );	// the dying object clears its own list
	m_pReferenceObject = nullptr;
	m_pAttachedObject = nullptr;
	m_bActive = false;

	m_pEnv->NotifyConstraintDisabled( this );
}

bool CJoltConstraint::CheckBreak( float dt )
{
	(void)dt;
	if ( !m_pConstraint || !m_bActive || !m_pConstraint->GetEnabled() )
		return false;
	if ( m_flForceLimitJolt <= 0.0f && m_flTorqueLimitJolt <= 0.0f )
		return false;
	// Sleeping / non-simulated constraints keep stale lambdas.
	if ( !m_pConstraint->IsActive() )
		return false;

	float linear = 0.0f, angular = 0.0f;
	JPH::TwoBodyConstraint *pC = m_pConstraint.GetPtr();
	switch ( m_type )
	{
	case JOLT_CONSTRAINT_RAGDOLL:
	{
		const JPH::SixDOFConstraint *p = static_cast<const JPH::SixDOFConstraint *>( pC );
		linear = ( p->GetTotalLambdaPosition() + p->GetTotalLambdaMotorTranslation() ).Length();
		angular = ( p->GetTotalLambdaRotation() + p->GetTotalLambdaMotorRotation() ).Length();
		break;
	}
	case JOLT_CONSTRAINT_HINGE:
	{
		const JPH::HingeConstraint *p = static_cast<const JPH::HingeConstraint *>( pC );
		linear = p->GetTotalLambdaPosition().Length();
		angular = Vec2Length( p->GetTotalLambdaRotation() ) + fabsf( p->GetTotalLambdaRotationLimits() ) + fabsf( p->GetTotalLambdaMotor() );
		break;
	}
	case JOLT_CONSTRAINT_FIXED:
	{
		const JPH::FixedConstraint *p = static_cast<const JPH::FixedConstraint *>( pC );
		linear = p->GetTotalLambdaPosition().Length();
		angular = p->GetTotalLambdaRotation().Length();
		break;
	}
	case JOLT_CONSTRAINT_SLIDING:
	{
		const JPH::SliderConstraint *p = static_cast<const JPH::SliderConstraint *>( pC );
		linear = Vec2Length( p->GetTotalLambdaPosition() ) + fabsf( p->GetTotalLambdaPositionLimits() ) + fabsf( p->GetTotalLambdaMotor() );
		angular = p->GetTotalLambdaRotation().Length();
		break;
	}
	case JOLT_CONSTRAINT_BALLSOCKET:
		linear = static_cast<const JPH::PointConstraint *>( pC )->GetTotalLambdaPosition().Length();
		break;
	case JOLT_CONSTRAINT_PULLEY:
		linear = fabsf( static_cast<const JPH::PulleyConstraint *>( pC )->GetTotalLambdaPosition() );
		break;
	case JOLT_CONSTRAINT_LENGTH:
		linear = fabsf( static_cast<const JPH::DistanceConstraint *>( pC )->GetTotalLambdaPosition() );
		break;
	default:
		return false;
	}

	const bool bBroken = ( m_flForceLimitJolt > 0.0f && linear > m_flForceLimitJolt ) ||
						 ( m_flTorqueLimitJolt > 0.0f && angular > m_flTorqueLimitJolt );
	if ( !bBroken )
		return false;

	Deactivate();
	// NOTE: the handler may destroy this constraint - do not touch members after.
	if ( IPhysicsConstraintEvent *pEvents = m_pEnv->GetConstraintEventHandler() )
		pEvents->ConstraintBroken( this );
	return true;
}

bool CJoltConstraint::IsExternal() const
{
	// IVP IsExternalConstraint: the constraint links objects owned by
	// different game entities.
	if ( !m_pReferenceObject || !m_pAttachedObject )
		return false;
	return m_pReferenceObject->GetGameData() != m_pAttachedObject->GetGameData();
}
