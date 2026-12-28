//=============================================================================
// vphysics_jolt - CJoltObject (IPhysicsObject) on top of a JPH::Body.
//
// Reference behavior: vphysics/physics_object.cpp (IVP).
//
// Conventions (see convert.h / jolt_internal.h):
//   * Jolt body position == Source object origin (Body::GetPosition()),
//     Body::GetCenterOfMassPosition() is the COM (IVP "core").
//   * Linear quantities scale by kInchesToMeters; angles deg <-> rad.
//   * Angular velocity in Get/Set/AddVelocity is LOCAL space (IVP quirk);
//     ApplyTorqueCenter takes a WORLD space angular impulse.
//   * Inertia is kg*m^2 in the public API and is never scaled. Bodies keep an
//     identity inertia rotation so the inertia diagonal is in object axes,
//     exactly like the IVP core.
//   * The Source "force" calls (ApplyForceCenter/ApplyForceOffset/
//     ApplyTorqueCenter) are impulses (kg*in/s), as in IVP.
//=============================================================================

#include "jolt_internal.h"

//-----------------------------------------------------------------------------
// Local helpers (free functions: they get private state passed explicitly).
//-----------------------------------------------------------------------------
namespace
{
	const unsigned short kDefaultCallbacks = CALLBACK_GLOBAL_COLLISION | CALLBACK_GLOBAL_FRICTION | CALLBACK_FLUID_TOUCH |
		CALLBACK_GLOBAL_TOUCH | CALLBACK_GLOBAL_COLLIDE_STATIC | CALLBACK_DO_FLUID_SIMULATION;

	// IVP: "This angular basis is the integral of each differential drag area's
	// torque over the whole OBB". l = half width along the axis, w = in the face
	// plane, h = perpendicular to the face. Returns one pair of opposite faces.
	inline float AngDragIntegral( float invInertia, float l, float w, float h )
	{
		const float w2 = w * w;
		const float l2 = l * l;
		const float h2 = h * h;
		return invInertia * ( ( 1.0f / 3.0f ) * w2 * l * l2 + 0.5f * w2 * w2 * l + l * w2 * h2 );
	}

	// IVP CPhysicsObject::GetDragInDirection, local-space velocity (m/s).
	// NOTE: IVP's operator precedence applies the coefficient only to the x
	// term. Kept on purpose so drag feels exactly like IVP.
	inline float DragInDirection( const Vector &basis, float coefficient, JPH::Vec3Arg local )
	{
		return coefficient * fabsf( local.GetX() * basis.x ) +
			fabsf( local.GetY() * basis.y ) +
			fabsf( local.GetZ() * basis.z );
	}

	// IVP CPhysicsObject::GetAngularDragInDirection, local-space rad/s (same quirk).
	inline float AngularDragInDirection( const Vector &basis, float coefficient, JPH::Vec3Arg localAngVel )
	{
		return coefficient * fabsf( localAngVel.GetX() * basis.x ) +
			fabsf( localAngVel.GetY() * basis.y ) +
			fabsf( localAngVel.GetZ() * basis.z );
	}

	inline float SafeInv( float v ) { return ( v > 1e-30f ) ? 1.0f / v : 0.0f; }

	// Inverse inertia actually given to Jolt. Hinged objects (IVP BecomeHinged)
	// keep their real inverse inertia only on the hinge axis; the other two are
	// scaled as if the object had VPHYSICS_MAX_MASS.
	JPH::Vec3 EffectiveInvInertia( const Vector &inertia, float mass, int hingeAxis )
	{
		float inv[3] = { SafeInv( inertia.x ), SafeInv( inertia.y ), SafeInv( inertia.z ) };
		if ( hingeAxis >= 0 && hingeAxis < 3 )
		{
			const float scale = mass / VPHYSICS_MAX_MASS;
			for ( int i = 0; i < 3; ++i )
			{
				if ( i != hingeAxis )
					inv[i] *= scale;
			}
		}
		return JPH::Vec3( inv[0], inv[1], inv[2] );
	}

	// Push mass/inertia into the Jolt motion properties (identity inertia rotation).
	void ApplyMassToBody( JPH::Body *pBody, float mass, const Vector &inertia, int hingeAxis )
	{
		if ( !pBody )
			return;
		JPH::MotionProperties *pMP = pBody->GetMotionPropertiesUnchecked();
		if ( !pMP )
			return;
		pMP->SetInverseMass( SafeInv( mass ) );
		pMP->SetInverseInertia( EffectiveInvInertia( inertia, mass, hingeAxis ), JPH::Quat::sIdentity() );
	}

	// IVP CPhysicsObject::SetVolume -> buoyancy ratio.
	float ComputeBuoyancyRatio( float mass, float volumeInches, int materialIndex )
	{
		if ( volumeInches == 0.0f )
			return 1.0f;
		// minimum volume is 5 cubic inches - otherwise buoyancy can get unstable
		float volume = ( volumeInches < 5.0f ) ? 5.0f : volumeInches;
		volume *= kInchesToMetersCube;
		const float density = mass / volume;
		float matDensity = 0.0f;
		g_JoltSurfaceProps.GetPhysicsProperties( materialIndex, &matDensity, nullptr, nullptr, nullptr );
		if ( matDensity <= 0.0f )
			return 1.0f;
		return density / matDensity;
	}

	inline bool IsFiniteVec( JPH::Vec3Arg v )
	{
		return std::isfinite( v.GetX() ) && std::isfinite( v.GetY() ) && std::isfinite( v.GetZ() );
	}

	// Inertia per kg (kg*m^2/kg) about the mass center in object axes.
	JPH::Vec3 ComputeUnitInertia( const CPhysCollide *pCollide, const JPH::Shape *pShape, float sphereRadiusMeters )
	{
		if ( sphereRadiusMeters > 0.0f )
		{
			const float r = ( 2.0f / 5.0f ) * sphereRadiusMeters * sphereRadiusMeters;
			return JPH::Vec3::sReplicate( r );
		}

		// .phy files carry the IVP compiler's inertia (per unit mass).
		if ( pCollide && pCollide->m_rotationInertia != Vector( 1, 1, 1 ) &&
			pCollide->m_rotationInertia.x > 0 && pCollide->m_rotationInertia.y > 0 && pCollide->m_rotationInertia.z > 0 )
		{
			return SourceToJoltInertia( pCollide->m_rotationInertia );
		}

		if ( pShape )
		{
			JPH::MassProperties mp = pShape->GetMassProperties();
			if ( mp.mMass > 1e-12f && std::isfinite( mp.mMass ) )
			{
				mp.ScaleToMass( 1.0f );
				JPH::Vec3 diag( mp.mInertia( 0, 0 ), mp.mInertia( 1, 1 ), mp.mInertia( 2, 2 ) );
				if ( IsFiniteVec( diag ) && diag.GetX() > 0.0f && diag.GetY() > 0.0f && diag.GetZ() > 0.0f )
					return diag;
			}

			// Fallback: solid box of the local bounds.
			const JPH::Vec3 e = pShape->GetLocalBounds().GetSize();
			const float x2 = e.GetX() * e.GetX(), y2 = e.GetY() * e.GetY(), z2 = e.GetZ() * e.GetZ();
			JPH::Vec3 box( ( y2 + z2 ) / 12.0f, ( x2 + z2 ) / 12.0f, ( x2 + y2 ) / 12.0f );
			return JPH::Vec3::sMax( box, JPH::Vec3::sReplicate( 1e-6f ) );
		}
		return JPH::Vec3::sReplicate( 1.0f );
	}
}

//=============================================================================
// Construction / destruction
//=============================================================================
CJoltObject::CJoltObject()
{
	m_bStatic = false;
	m_bMotionEnabled = true;
	m_bGravityEnabled = true;
	m_bDragEnabled = false;
	m_bCollisionsEnabled = false;
	m_bTrigger = false;
	m_bAsleep = true;
	m_bAsleepSinceCreation = true;
	m_bHasTouchedDynamic = false;
	m_bForceSilentDelete = false;
	m_bShadowTempGravityDisable = false;
	m_contentsMask = CONTENTS_SOLID;
	m_collideType = JOLT_COLLIDE_POLY;
}

CJoltObject::~CJoltObject()
{
	// Normal path: CJoltEnvironment::DestroyObject -> PrepareForDestroy (body
	// already gone). Anything left here means the environment is tearing down.
	m_callbacks = 0;
	m_pGameData = nullptr;
	DestroyBody();
}

bool CJoltObject::Init( CJoltEnvironment *pEnv, const CPhysCollide *pCollide, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic )
{
	if ( !pEnv || !pCollide || !pCollide->GetShape() || !pParams )
		return false;

	JoltEnsureInitialized();

	m_pEnv = pEnv;

	if ( materialIndex < 0 )
		materialIndex = g_JoltSurfaceProps.GetSurfaceIndex( "default" );
	if ( materialIndex < 0 )
		materialIndex = 0;
	AssertOnce( materialIndex == MATERIAL_INDEX_SHADOW || ( materialIndex >= 0 && materialIndex < 128 ) );
	m_materialIndex = (unsigned short)materialIndex;

	// Spheres: IVP returned a NULL collide for CreateSphereObject objects.
	const bool bBall = ( pCollide->m_modelType == JOLT_COLLIDE_BALL );
	if ( bBall )
	{
		m_collideType = JOLT_COLLIDE_BALL;
		m_flSphereRadius = pCollide->m_flSphereRadius;
		m_pCollide = nullptr;
	}
	else
	{
		m_collideType = (unsigned char)pCollide->m_modelType;
		m_pCollide = pCollide;
	}

	m_pName = pParams->pName ? pParams->pName : "";
	m_pGameData = pParams->pGameData;
	m_gameFlags = 0;
	m_gameIndex = 0;
	m_callbacks = kDefaultCallbacks;
	m_contentsMask = CONTENTS_SOLID;
	m_bStatic = isStatic;
	m_bMotionEnabled = true;
	m_bGravityEnabled = !isStatic;
	m_bCollisionsEnabled = pParams->enableCollisions;
	m_bTrigger = false;
	m_bAsleep = true;
	m_bAsleepSinceCreation = true;

	// Validate the initial transform like IVP did.
	Vector pos = position;
	QAngle ang = angles;
	if ( !pos.IsValid() || !ang.IsValid() )
	{
		Warning( "Invalid initial position on %s\n", m_pName );
		if ( !pos.IsValid() )
			pos.Init();
		if ( !ang.IsValid() )
			ang.Init();
	}

	// Shape (+ mass center override).
	JPH::RefConst<JPH::Shape> pShape = pCollide->m_pShape;
	if ( pParams->massCenterOverride && !bBall && !isStatic )
	{
		const JPH::Shape *pBase = pCollide->m_pBaseShape ? pCollide->m_pBaseShape.GetPtr() : pCollide->m_pShape.GetPtr();
		const JPH::Vec3 offset = SourceToJoltPosition( *pParams->massCenterOverride ) - pBase->GetCenterOfMass();
		if ( offset.LengthSq() > 1e-12f )
		{
			JPH::OffsetCenterOfMassShapeSettings settings( offset, pBase );
			JPH::ShapeSettings::ShapeResult result = settings.Create();
			if ( result.IsValid() )
				pShape = result.Get();
		}
		else
		{
			pShape = pBase;
		}
	}

	// Mass / inertia (IVP InitObjectTemplate + IVP_Real_Object init).
	m_flMass = clamp( pParams->mass, VPHYSICS_MIN_MASS, VPHYSICS_MAX_MASS );
	if ( !( m_flMass > 0.0f ) )
		m_flMass = 1.0f;
	float inertiaFactor = pParams->inertia;
	if ( !( inertiaFactor > 0.0f ) )
		inertiaFactor = 1.0f;
	if ( inertiaFactor > 1e14f )
		inertiaFactor = 1e14f;

	JPH::Vec3 inertia = ComputeUnitInertia( pCollide, pShape.GetPtr(), bBall ? SourceToJoltDistance( m_flSphereRadius ) : 0.0f ) * ( inertiaFactor * m_flMass );
	if ( pParams->rotInertiaLimit != 0.0f )
	{
		const float minInertia = inertia.Length() * pParams->rotInertiaLimit;
		inertia = JPH::Vec3::sMax( inertia, JPH::Vec3::sReplicate( minInertia ) );
	}
	m_inertia = JoltToSourceInertia( inertia );

	m_flLinearDamping = Max( pParams->damping, 0.0f );
	m_flAngularDamping = Max( pParams->rotdamping, 0.0f );

	// Material -> fallback friction / restitution (the contact listener
	// overrides per pair using the surfaceprops rules).
	float friction = 0.8f, elasticity = 0.25f;
	g_JoltSurfaceProps.GetPhysicsProperties( m_materialIndex, nullptr, nullptr, &friction, &elasticity );

	JPH::BodyCreationSettings settings( pShape.GetPtr(), SourceToJoltRPosition( pos ), SourceToJoltRotation( ang ),
		isStatic ? JPH::EMotionType::Static : JPH::EMotionType::Dynamic, ComputeObjectLayer() );
	settings.mUserData = JoltUserDataFromObject( this );
	settings.mAllowDynamicOrKinematic = !isStatic;
	settings.mAllowSleeping = true;
	settings.mFriction = clamp( friction, 0.0f, 1.0f );
	settings.mRestitution = clamp( elasticity, 0.0f, 1.0f );
	settings.mLinearDamping = m_flLinearDamping;
	settings.mAngularDamping = m_flAngularDamping;
	settings.mGravityFactor = isStatic ? 0.0f : 1.0f;
	settings.mMotionQuality = JPH::EMotionQuality::Discrete;
	if ( !isStatic )
	{
		const physics_performanceparams_t &perf = pEnv->GetPerformanceParams();
		// The environment clamps to the Source limits in ClampVelocities(); keep
		// Jolt's own caps out of the way but finite.
		if ( perf.maxVelocity > 0.0f )
			settings.mMaxLinearVelocity = Max( settings.mMaxLinearVelocity, SourceToJoltDistance( perf.maxVelocity ) * 1.5f );
		if ( perf.maxAngularVelocity > 0.0f )
			settings.mMaxAngularVelocity = Max( settings.mMaxAngularVelocity, SourceToJoltAngle( perf.maxAngularVelocity ) * 1.5f );
		settings.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
		settings.mMassPropertiesOverride.mMass = m_flMass;
		settings.mMassPropertiesOverride.mInertia = JPH::Mat44::sScale( inertia );
	}

	JPH::BodyInterface &bi = pEnv->GetBodyInterface();
	JPH::Body *pBody = bi.CreateBody( settings );
	if ( !pBody )
	{
		Warning( "vphysics_jolt: out of bodies creating %s\n", m_pName );
		return false;
	}
	m_pBody = pBody;
	m_bodyID = pBody->GetID();

	// Jolt decomposes the provided inertia into principal axes (and may permute
	// them). Force the IVP layout: diagonal in object axes, identity rotation.
	ApplyMassToBody( m_pBody, m_flMass, m_inertia, -1 );

	// Objects start asleep (IVP).
	bi.AddBody( m_bodyID, JPH::EActivation::DontActivate );

	// Volume / buoyancy.
	float volume = pParams->volume;
	if ( bBall && volume <= 0.0f )
		volume = 4.0f * m_flSphereRadius * m_flSphereRadius * m_flSphereRadius * M_PI_F / 3.0f;
	m_flVolume = volume;
	m_flBuoyancyRatio = ComputeBuoyancyRatio( m_flMass, m_flVolume, m_materialIndex );

	// Drag (not supported on spheres / static objects, like IVP).
	m_dragBasis = vec3_origin;
	m_angDragBasis = vec3_origin;
	if ( !isStatic && m_pCollide )
	{
		m_flDragCoefficient = pParams->dragCoefficient;
		m_flAngDragCoefficient = pParams->dragCoefficient;
		RecomputeDragBases();
	}
	else
	{
		m_flDragCoefficient = 0.0f;
		m_flAngDragCoefficient = 0.0f;
	}
	m_bDragEnabled = !isStatic && m_pCollide && pParams->dragCoefficient != 0.0f;

	StorePreviousTransform();
	return true;
}

CJoltObject *CreateJoltObject( CJoltEnvironment *pEnvironment, const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic )
{
	if ( !pEnvironment || !pCollisionModel || !pParams )
		return nullptr;

	CJoltObject *pObject = new CJoltObject();
	if ( !pObject->Init( pEnvironment, pCollisionModel, materialIndex, position, angles, pParams, isStatic ) )
	{
		delete pObject;
		return nullptr;
	}
	pEnvironment->AddObject( pObject );
	return pObject;
}

CJoltObject *CreateJoltSphere( CJoltEnvironment *pEnvironment, float radius, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic )
{
	if ( !pEnvironment || !pParams )
		return nullptr;

	// Cached per radius and owned by CJoltCollision (never freed by the game).
	CPhysCollide *pSphere = g_JoltCollision.CreateSphereCollide( Max( radius, 0.01f ) );
	if ( !pSphere )
		return nullptr;

	return CreateJoltObject( pEnvironment, pSphere, materialIndex, position, angles, pParams, isStatic );
}

//=============================================================================
// State queries
//=============================================================================
bool CJoltObject::IsStatic() const				{ return m_bStatic; }
bool CJoltObject::IsTrigger() const				{ return m_bTrigger; }
bool CJoltObject::IsFluid() const				{ return m_pFluid != nullptr; }
bool CJoltObject::IsHinged() const				{ return m_hingedAxis != 0; }
bool CJoltObject::IsCollisionEnabled() const	{ return m_bCollisionsEnabled; }
bool CJoltObject::IsGravityEnabled() const		{ return !m_bStatic && m_bGravityEnabled; }
bool CJoltObject::IsDragEnabled() const			{ return !m_bStatic && m_bDragEnabled; }
bool CJoltObject::IsMotionEnabled() const		{ return m_bMotionEnabled; }
bool CJoltObject::IsMoveable() const			{ return !m_bStatic && m_bMotionEnabled; }

bool CJoltObject::IsAsleep() const
{
	if ( !m_pBody )
		return true;
	// Body::IsActive is updated synchronously by Activate/Deactivate, so this
	// also covers IVP's "pending wakeup" check.
	return !m_pBody->IsActive();
}

bool CJoltObject::IsAttachedToConstraint( bool bExternalOnly ) const
{
	for ( int i = 0; i < m_constraints.Count(); ++i )
	{
		if ( !bExternalOnly || m_constraints[i]->IsExternal() )
			return true;
	}
	return false;
}

bool CJoltObject::IsControlledByGame() const
{
	if ( m_pShadow && !m_pShadow->IsPhysicallyControlled() )
		return true;
	if ( m_callbacks & CALLBACK_IS_PLAYER_CONTROLLER )
		return true;
	return false;
}

bool CJoltObject::IsMassCenterAtDefault() const
{
	if ( !m_pBody || !m_pCollide )
		return true;
	const JPH::Shape *pBase = m_pCollide->m_pBaseShape ? m_pCollide->m_pBaseShape.GetPtr() : m_pCollide->m_pShape.GetPtr();
	if ( !pBase )
		return true;
	const Vector current = JoltToSourcePosition( m_pBody->GetShape()->GetCenterOfMass() );
	const Vector def = JoltToSourcePosition( pBase->GetCenterOfMass() );
	// IVP: g_PhysicsUnits.collisionSweepIncrementalEpsilon (0.01 in)
	return ( current - def ).Length() <= 0.01f;
}

//=============================================================================
// Layers / collision enable
//=============================================================================
JPH::ObjectLayer CJoltObject::ComputeObjectLayer() const
{
	if ( !m_bCollisionsEnabled )
		return MakeObjectLayer( LAYER_NO_COLLIDE );
	if ( m_bTrigger )
		return MakeObjectLayer( LAYER_TRIGGER );
	if ( m_bStatic )
		return MakeObjectLayer( LAYER_STATIC );
	return MakeObjectLayer( LAYER_MOVING );
}

void CJoltObject::UpdateObjectLayer()
{
	if ( !m_pBody || !m_pEnv )
		return;
	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::ObjectLayer layer = ComputeObjectLayer();
	if ( m_pBody->GetObjectLayer() != layer )
		bi.SetObjectLayer( m_bodyID, layer );
	bi.InvalidateContactCache( m_bodyID );
}

void CJoltObject::EnableCollisions( bool enable )
{
	if ( enable )
	{
		if ( m_bCollisionsEnabled )
			return;
		m_callbacks |= CALLBACK_ENABLING_COLLISION;
		m_bCollisionsEnabled = true;
		UpdateObjectLayer();
		m_callbacks &= ~CALLBACK_ENABLING_COLLISION;
	}
	else
	{
		if ( !m_bCollisionsEnabled )
			return;

		// Delete all contact points with this object because its collision is becoming disabled.
		IPhysicsFrictionSnapshot *pSnapshot = CreateFrictionSnapshot();
		while ( pSnapshot->IsValid() )
		{
			pSnapshot->MarkContactForDelete();
			pSnapshot->NextFrictionData();
		}
		pSnapshot->DeleteAllMarkedContacts( true );
		DestroyFrictionSnapshot( pSnapshot );

		m_bCollisionsEnabled = false;
		UpdateObjectLayer();
	}
}

void CJoltObject::RecheckCollisionFilter()
{
	if ( IsMarkedForDelete() || !m_pBody )
		return;
	// Jolt re-runs OnContactValidate (-> IPhysicsCollisionSolver::ShouldCollide)
	// for every pair involving this body on the next step.
	m_pEnv->GetBodyInterface().InvalidateContactCache( m_bodyID );
}

void CJoltObject::RecheckContactPoints()
{
	if ( !m_pEnv )
		return;
	IPhysicsFrictionSnapshot *pSnapshot = CreateFrictionSnapshot();
	while ( pSnapshot->IsValid() )
	{
		CJoltObject *pOther = ToJoltObject( pSnapshot->GetObject( 1 ) );
		bool bCollide = pOther && m_bCollisionsEnabled && pOther->IsCollisionEnabled() &&
			JoltLayerCategoriesCollide( GetLayerCategory( ComputeObjectLayer() ), GetLayerCategory( pOther->ComputeObjectLayer() ) ) &&
			!m_pEnv->IsCollisionPairDisabled( this, pOther ) &&
			m_pEnv->ShouldCollide( this, pOther );
		if ( !bCollide )
			pSnapshot->MarkContactForDelete();
		pSnapshot->NextFrictionData();
	}
	pSnapshot->DeleteAllMarkedContacts( true );
	DestroyFrictionSnapshot( pSnapshot );
}

//=============================================================================
// Gravity / drag / motion
//=============================================================================
void CJoltObject::EnableGravity( bool enable )
{
	if ( m_bStatic )
		return;
	if ( m_bGravityEnabled == enable )
		return;
	m_bGravityEnabled = enable;
	if ( m_pBody )
	{
		if ( JPH::MotionProperties *pMP = m_pBody->GetMotionPropertiesUnchecked() )
			pMP->SetGravityFactor( enable ? 1.0f : 0.0f );
	}
}

void CJoltObject::EnableDrag( bool enable )
{
	if ( m_bStatic )
		return;
	m_bDragEnabled = enable;
}

void CJoltObject::SetDragCoefficient( float *pDrag, float *pAngularDrag )
{
	if ( pDrag )
		m_flDragCoefficient = *pDrag;
	if ( pAngularDrag )
		m_flAngDragCoefficient = *pAngularDrag;

	EnableDrag( m_flDragCoefficient != 0.0f || m_flAngDragCoefficient != 0.0f );
}

void CJoltObject::RecomputeDragBases()
{
	if ( m_bStatic || !m_pCollide || !m_pCollide->GetShape() )
		return;

	// Drag as an OBB (IVP). Computed in meters (IVP units): drag basis is the
	// area of each side * invMass, so the drag pass changes velocity directly.
	// Bounds are taken from the collide (not the body) so a mass-center offset
	// does not matter; only the extents are used.
	const JPH::AABox bounds = m_pCollide->GetShape()->GetLocalBounds();
	JPH::Vec3 delta = ( bounds.mMax - bounds.mMin ).Abs();
	const Vector &areaFractions = m_pCollide->m_orthoAreas;

	m_dragBasis.x = delta.GetY() * delta.GetZ() * areaFractions.x;
	m_dragBasis.y = delta.GetX() * delta.GetZ() * areaFractions.y;
	m_dragBasis.z = delta.GetX() * delta.GetY() * areaFractions.z;
	m_dragBasis *= SafeInv( m_flMass );

	const JPH::Vec3 invI = EffectiveInvInertia( m_inertia, m_flMass, GetHingedAxis() );

	// Half extents for the angular integral.
	delta *= 0.5f;
	const float dx = delta.GetX(), dy = delta.GetY(), dz = delta.GetZ();
	// rotation about x: faces perpendicular to z (w = y) and to y (w = z)
	m_angDragBasis.x = areaFractions.z * AngDragIntegral( invI.GetX(), dx, dy, dz ) + areaFractions.y * AngDragIntegral( invI.GetX(), dx, dz, dy );
	// rotation about y
	m_angDragBasis.y = areaFractions.z * AngDragIntegral( invI.GetY(), dy, dx, dz ) + areaFractions.x * AngDragIntegral( invI.GetY(), dy, dz, dx );
	// rotation about z
	m_angDragBasis.z = areaFractions.y * AngDragIntegral( invI.GetZ(), dz, dx, dy ) + areaFractions.x * AngDragIntegral( invI.GetZ(), dz, dy, dx );
}

void CJoltObject::ApplyDrag( float dt )
{
	if ( !m_bDragEnabled || !IsMoveable() || !m_pBody || !m_pBody->IsActive() || m_pBody->IsStatic() )
		return;

	const float airDensity = m_pEnv->GetAirDensity();
	if ( airDensity <= 0.0f )
		return;

	const JPH::Quat rot = m_pBody->GetRotation();

	// Linear (IVP CDragController::do_simulation_controller).
	JPH::Vec3 v = m_pBody->GetLinearVelocity();
	float dragForce = -0.5f * DragInDirection( m_dragBasis, m_flDragCoefficient, rot.InverseRotate( v ) ) * airDensity * dt;
	if ( dragForce < -1.0f )
		dragForce = -1.0f;
	if ( dragForce < 0.0f )
		m_pBody->SetLinearVelocity( v + v * dragForce );

	// Angular (IVP rot_speed is core/local space).
	JPH::Vec3 w = m_pBody->GetAngularVelocity();
	float angDragForce = -AngularDragInDirection( m_angDragBasis, m_flAngDragCoefficient, rot.InverseRotate( w ) ) * airDensity * dt;
	if ( angDragForce < -1.0f )
		angDragForce = -1.0f;
	if ( angDragForce < 0.0f )
		m_pBody->SetAngularVelocity( w + w * angDragForce );
}

void CJoltObject::ClampVelocity( float maxSpeedInches, float maxAngularDegrees )
{
	if ( !m_pBody || m_pBody->IsStatic() )
		return;

	if ( maxSpeedInches > 0.0f )
	{
		const float maxSpeed = SourceToJoltDistance( maxSpeedInches );
		JPH::Vec3 v = m_pBody->GetLinearVelocity();
		const float lenSq = v.LengthSq();
		if ( lenSq > maxSpeed * maxSpeed )
			m_pBody->SetLinearVelocity( v * ( maxSpeed / sqrtf( lenSq ) ) );
	}
	if ( maxAngularDegrees > 0.0f )
	{
		const float maxAng = SourceToJoltAngle( maxAngularDegrees );
		JPH::Vec3 w = m_pBody->GetAngularVelocity();
		const float lenSq = w.LengthSq();
		if ( lenSq > maxAng * maxAng )
			m_pBody->SetAngularVelocity( w * ( maxAng / sqrtf( lenSq ) ) );
	}
}

void CJoltObject::EnableMotion( bool enable )
{
	if ( m_bStatic )
		return;
	if ( m_bMotionEnabled == enable )
		return;

	m_bMotionEnabled = enable;
	if ( m_pBody )
	{
		// Bodies are created with mAllowDynamicOrKinematic: pinning just switches
		// the motion type, the layer stays MOVING (see jolt_layers.h).
		m_pEnv->GetBodyInterface().SetMotionType( m_bodyID, enable ? JPH::EMotionType::Dynamic : JPH::EMotionType::Static, JPH::EActivation::DontActivate );
		if ( enable )
		{
			// Restore Jolt-side mass state (and the hinge inertia, IVP BecomeHinged).
			ApplyMassToBody( m_pBody, m_flMass, m_inertia, GetHingedAxis() );
			if ( JPH::MotionProperties *pMP = m_pBody->GetMotionPropertiesUnchecked() )
			{
				pMP->SetGravityFactor( m_bGravityEnabled ? 1.0f : 0.0f );
				pMP->SetLinearDamping( m_flLinearDamping );
				pMP->SetAngularDamping( m_flAngularDamping );
			}
		}
	}
	RecheckCollisionFilter();
	RecheckContactPoints();
}

//=============================================================================
// Game data / flags
//=============================================================================
void CJoltObject::SetGameData( void *pGameData )				{ m_pGameData = pGameData; }
void *CJoltObject::GetGameData( void ) const					{ return m_pGameData; }
void CJoltObject::SetGameFlags( unsigned short userFlags )		{ m_gameFlags = userFlags; }
unsigned short CJoltObject::GetGameFlags( void ) const			{ return m_gameFlags; }
void CJoltObject::SetGameIndex( unsigned short gameIndex )		{ m_gameIndex = gameIndex; }
unsigned short CJoltObject::GetGameIndex( void ) const			{ return m_gameIndex; }
void CJoltObject::SetCallbackFlags( unsigned short callbackflags ) { m_callbacks = callbackflags; }
unsigned short CJoltObject::GetCallbackFlags( void ) const		{ return m_callbacks; }

//=============================================================================
// Sleep
//=============================================================================
void CJoltObject::Wake( void )
{
	if ( !m_pBody || m_pBody->IsStatic() || !m_pEnv )
		return;
	if ( !m_pBody->IsActive() )
		m_pEnv->GetBodyInterface().ActivateBody( m_bodyID );
}

void CJoltObject::Sleep( void )
{
	if ( !m_pBody || m_pBody->IsStatic() || !m_pEnv )
		return;
	if ( m_pBody->IsActive() )
		m_pEnv->GetBodyInterface().DeactivateBody( m_bodyID );
}

void CJoltObject::NotifySleep()
{
	m_bAsleep = true;
}

void CJoltObject::NotifyWake()
{
	m_bAsleepSinceCreation = false;
	m_bAsleep = false;
}

//=============================================================================
// Mass properties
//=============================================================================
void CJoltObject::SetMass( float mass )
{
	Assert( mass > 0 );
	mass = clamp( mass, 1.0f, VPHYSICS_MAX_MASS );

	// IVP_Core::set_mass scales the rotation inertia with the mass.
	const float factor = mass / m_flMass;
	m_inertia *= factor;
	m_flMass = mass;

	ApplyMassToBody( m_pBody, m_flMass, m_inertia, GetHingedAxis() );
	m_flBuoyancyRatio = ComputeBuoyancyRatio( m_flMass, m_flVolume, m_materialIndex );
	RecomputeDragBases();
}

float CJoltObject::GetMass( void ) const		{ return m_flMass; }
float CJoltObject::GetInvMass( void ) const		{ return SafeInv( m_flMass ); }

Vector CJoltObject::GetInertia( void ) const
{
	const JPH::Vec3 inv = EffectiveInvInertia( m_inertia, m_flMass, GetHingedAxis() );
	return Vector( SafeInv( inv.GetX() ), SafeInv( inv.GetY() ), SafeInv( inv.GetZ() ) );
}

Vector CJoltObject::GetInvInertia( void ) const
{
	const JPH::Vec3 inv = EffectiveInvInertia( m_inertia, m_flMass, GetHingedAxis() );
	return Vector( inv.GetX(), inv.GetY(), inv.GetZ() );
}

void CJoltObject::SetInertia( const Vector &inertia )
{
	Vector abs( fabsf( inertia.x ), fabsf( inertia.y ), fabsf( inertia.z ) );
	// Never allow zero inertia (Jolt would get inf inverse inertia).
	abs.x = Max( abs.x, 1e-6f );
	abs.y = Max( abs.y, 1e-6f );
	abs.z = Max( abs.z, 1e-6f );
	m_inertia = abs;
	ApplyMassToBody( m_pBody, m_flMass, m_inertia, GetHingedAxis() );
}

void CJoltObject::SetDamping( const float *speed, const float *rot )
{
	JPH::MotionProperties *pMP = m_pBody ? m_pBody->GetMotionPropertiesUnchecked() : nullptr;
	if ( speed )
	{
		m_flLinearDamping = Max( *speed, 0.0f );
		if ( pMP )
			pMP->SetLinearDamping( m_flLinearDamping );
	}
	if ( rot )
	{
		m_flAngularDamping = Max( *rot, 0.0f );
		if ( pMP )
			pMP->SetAngularDamping( m_flAngularDamping );
	}
}

void CJoltObject::GetDamping( float *speed, float *rot ) const
{
	if ( speed )
		*speed = m_flLinearDamping;
	if ( rot )
		*rot = m_flAngularDamping;
}

void CJoltObject::SetBuoyancyRatio( float ratio )	{ m_flBuoyancyRatio = ratio; }

//=============================================================================
// Material / contents
//=============================================================================
int CJoltObject::GetMaterialIndex() const		{ return m_materialIndex; }

void CJoltObject::SetMaterialIndex( int materialIndex )
{
	if ( m_materialIndex == materialIndex )
		return;

	m_materialIndex = (unsigned short)materialIndex;
	if ( m_pBody )
	{
		float friction = 0.8f, elasticity = 0.25f;
		g_JoltSurfaceProps.GetPhysicsProperties( m_materialIndex, nullptr, nullptr, &friction, &elasticity );
		m_pBody->SetFriction( clamp( friction, 0.0f, 1.0f ) );
		m_pBody->SetRestitution( clamp( elasticity, 0.0f, 1.0f ) );
		// Combined pair materials are recomputed by the contact listener.
		m_callbacks |= CALLBACK_ENABLING_COLLISION;
		m_pEnv->GetBodyInterface().InvalidateContactCache( m_bodyID );
		m_callbacks &= ~CALLBACK_ENABLING_COLLISION;
	}
	if ( m_pShadow )
		m_pShadow->ObjectMaterialChanged( materialIndex );
}

unsigned int CJoltObject::GetContents() const				{ return m_contentsMask; }
void CJoltObject::SetContents( unsigned int contents )		{ m_contentsMask = contents; }

//=============================================================================
// Misc geometric queries
//=============================================================================
float CJoltObject::GetSphereRadius() const
{
	if ( m_collideType != JOLT_COLLIDE_BALL )
		return 0.0f;
	return m_flSphereRadius;
}

float CJoltObject::GetEnergy() const
{
	if ( !m_pBody || m_pBody->IsStatic() )
		return 0.0f;

	const JPH::Vec3 v = m_pBody->GetLinearVelocity();
	const JPH::Vec3 wLocal = m_pBody->GetRotation().InverseRotate( m_pBody->GetAngularVelocity() );
	const JPH::Vec3 I( m_inertia.x, m_inertia.y, m_inertia.z );

	float energy = 0.5f * m_flMass * v.LengthSq();		// 1/2 m v^2
	energy += 0.5f * ( wLocal * I ).Dot( wLocal );		// + 1/2 w I w
	return JoltToSourceEnergy( energy );
}

Vector CJoltObject::GetMassCenterLocalSpace() const
{
	if ( !m_pBody )
		return vec3_origin;
	return JoltToSourcePosition( m_pBody->GetShape()->GetCenterOfMass() );
}

//=============================================================================
// Position
//=============================================================================
void CJoltObject::SetPosition( const Vector &worldPosition, const QAngle &angles, bool isTeleport )
{
	if ( m_pShadow )
		UpdateShadow( worldPosition, angles, false, 0 );

	if ( !m_pBody )
		return;

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	// IVP beam_object_to_new_position does not wake the object.
	bi.SetPositionAndRotation( m_bodyID, SourceToJoltRPosition( worldPosition ), SourceToJoltRotation( angles ), JPH::EActivation::DontActivate );
	if ( isTeleport )
	{
		// Teleports must not show up as implicit velocity.
		StorePreviousTransform();
		if ( m_bCollisionsEnabled )
			bi.InvalidateContactCache( m_bodyID );
	}
}

void CJoltObject::SetPositionMatrix( const matrix3x4_t &matrix, bool isTeleport )
{
	if ( m_pShadow )
	{
		Vector worldPosition;
		QAngle angles;
		MatrixAngles( matrix, angles );
		MatrixGetColumn( matrix, 3, worldPosition );
		UpdateShadow( worldPosition, angles, false, 0 );
	}

	if ( !m_pBody )
		return;

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	bi.SetPositionAndRotation( m_bodyID, SourceToJoltRPosition( SourceMatrixOrigin( matrix ) ), SourceMatrixToJoltQuat( matrix ), JPH::EActivation::DontActivate );
	if ( isTeleport )
	{
		// Teleports must not show up as implicit velocity.
		StorePreviousTransform();
		if ( m_bCollisionsEnabled )
			bi.InvalidateContactCache( m_bodyID );
	}
}

void CJoltObject::GetPosition( Vector *worldPosition, QAngle *angles ) const
{
	if ( !m_pBody )
	{
		if ( worldPosition )
			worldPosition->Init();
		if ( angles )
			angles->Init();
		return;
	}
	if ( worldPosition )
		*worldPosition = JoltToSourcePosition( JPH::Vec3( m_pBody->GetPosition() ) );
	if ( angles )
		*angles = JoltToSourceRotation( m_pBody->GetRotation() );
}

void CJoltObject::GetPositionMatrix( matrix3x4_t *positionMatrix ) const
{
	if ( !positionMatrix )
		return;
	if ( !m_pBody )
	{
		SetIdentityMatrix( *positionMatrix );
		return;
	}
	JoltToSourceMatrix( m_pBody->GetPosition(), m_pBody->GetRotation(), *positionMatrix );
}

void CJoltObject::LocalToWorld( Vector *worldPosition, const Vector &localPosition ) const
{
	matrix3x4_t matrix;
	GetPositionMatrix( &matrix );
	VectorTransform( Vector( localPosition ), matrix, *worldPosition );
}

void CJoltObject::WorldToLocal( Vector *localPosition, const Vector &worldPosition ) const
{
	matrix3x4_t matrix;
	GetPositionMatrix( &matrix );
	VectorITransform( Vector( worldPosition ), matrix, *localPosition );
}

void CJoltObject::LocalToWorldVector( Vector *worldVector, const Vector &localVector ) const
{
	matrix3x4_t matrix;
	GetPositionMatrix( &matrix );
	VectorRotate( Vector( localVector ), matrix, *worldVector );
}

void CJoltObject::WorldToLocalVector( Vector *localVector, const Vector &worldVector ) const
{
	matrix3x4_t matrix;
	GetPositionMatrix( &matrix );
	VectorIRotate( Vector( worldVector ), matrix, *localVector );
}

//=============================================================================
// Velocity
//=============================================================================
void CJoltObject::SetVelocity( const Vector *velocity, const AngularImpulse *angularVelocity )
{
	if ( !IsMoveable() || !m_pBody )
		return;

	Wake();
	if ( velocity )
		m_pBody->SetLinearVelocityClamped( SourceToJoltVelocity( *velocity ) );
	if ( angularVelocity )
		m_pBody->SetAngularVelocityClamped( SourceLocalAngVelToJolt( *angularVelocity, m_pBody->GetRotation() ) );

	if ( !m_pShadow )
	{
		const physics_performanceparams_t &perf = m_pEnv->GetPerformanceParams();
		ClampVelocity( perf.maxVelocity, perf.maxAngularVelocity );
	}
}

void CJoltObject::SetVelocityInstantaneous( const Vector *velocity, const AngularImpulse *angularVelocity )
{
	// IVP distinguished speed vs speed_change; Jolt velocities are applied at
	// the next step either way.
	SetVelocity( velocity, angularVelocity );
}

void CJoltObject::GetVelocity( Vector *velocity, AngularImpulse *angularVelocity ) const
{
	if ( !m_pBody || m_pBody->IsStatic() )
	{
		if ( velocity )
			velocity->Init();
		if ( angularVelocity )
			angularVelocity->Init();
		return;
	}
	if ( velocity )
		*velocity = JoltToSourceVelocity( m_pBody->GetLinearVelocity() );
	if ( angularVelocity )
		*angularVelocity = JoltAngVelToSourceLocal( m_pBody->GetAngularVelocity(), m_pBody->GetRotation() );
}

void CJoltObject::AddVelocity( const Vector *velocity, const AngularImpulse *angularVelocity )
{
	Assert( IsMoveable() );
	if ( !IsMoveable() || !m_pBody )
		return;

	Wake();
	if ( velocity )
		m_pBody->SetLinearVelocityClamped( m_pBody->GetLinearVelocity() + SourceToJoltVelocity( *velocity ) );
	if ( angularVelocity )
		m_pBody->SetAngularVelocityClamped( m_pBody->GetAngularVelocity() + SourceLocalAngVelToJolt( *angularVelocity, m_pBody->GetRotation() ) );

	if ( !m_pShadow )
	{
		const physics_performanceparams_t &perf = m_pEnv->GetPerformanceParams();
		ClampVelocity( perf.maxVelocity, perf.maxAngularVelocity );
	}
}

void CJoltObject::GetVelocityAtPoint( const Vector &worldPosition, Vector *pVelocity ) const
{
	if ( !pVelocity )
		return;
	if ( !m_pBody || m_pBody->IsStatic() )
	{
		pVelocity->Init();
		return;
	}
	*pVelocity = JoltToSourceVelocity( m_pBody->GetPointVelocity( SourceToJoltRPosition( worldPosition ) ) );
}

void CJoltObject::StorePreviousTransform()
{
	if ( !m_pBody )
		return;
	m_prevPosition = m_pBody->GetCenterOfMassPosition();
	m_prevRotation = m_pBody->GetRotation();
}

void CJoltObject::GetImplicitVelocity( Vector *velocity, AngularImpulse *angularVelocity ) const
{
	if ( !velocity && !angularVelocity )
		return;

	const float dt = m_pEnv ? m_pEnv->GetTimestep() : kJoltDefaultTimestep;
	const float invDt = ( dt > 0.0f ) ? 1.0f / dt : 0.0f;

	// Sleeping / static bodies are not refreshed by PreStep: they did not move.
	if ( !m_pBody || m_pBody->IsStatic() || !m_pBody->IsActive() )
	{
		if ( velocity )
			velocity->Init();
		if ( angularVelocity )
			angularVelocity->Init();
		return;
	}

	if ( velocity )
	{
		// Movement of the mass center over the last step (IVP delta_world_f_core_psis).
		const JPH::Vec3 delta = JPH::Vec3( m_pBody->GetCenterOfMassPosition() - m_prevPosition );
		*velocity = JoltToSourceVelocity( delta * invDt );
	}

	if ( angularVelocity )
	{
		// Relative rotation actually integrated in the last step, in the
		// previous local frame (IVP q_core_f_core), as axis * deg/s.
		const JPH::Quat qRel = ( m_prevRotation.Conjugated() * m_pBody->GetRotation() ).Normalized();
		Quaternion q = JoltToSourceQuat( qRel );
		Vector axis;
		float angle;
		QuaternionAxisAngle( q, axis, angle );		// degrees
		*angularVelocity = axis * ( angle * invDt );
	}
}

//=============================================================================
// Forces (impulses)
//=============================================================================
void CJoltObject::ApplyForceCenter( const Vector &forceVector )
{
	if ( !IsMoveable() || !m_pBody )
		return;

	// BodyInterface::AddImpulse wakes the body (IVP async_add_speed_object_ws).
	m_pEnv->GetBodyInterface().AddImpulse( m_bodyID, SourceToJoltImpulse( forceVector ) );
	if ( !m_pShadow )
	{
		const physics_performanceparams_t &perf = m_pEnv->GetPerformanceParams();
		ClampVelocity( perf.maxVelocity, perf.maxAngularVelocity );
	}
}

void CJoltObject::ApplyForceOffset( const Vector &forceVector, const Vector &worldPosition )
{
	if ( !IsMoveable() || !m_pBody )
		return;

	m_pEnv->GetBodyInterface().AddImpulse( m_bodyID, SourceToJoltImpulse( forceVector ), SourceToJoltRPosition( worldPosition ) );
	if ( !m_pShadow )
	{
		const physics_performanceparams_t &perf = m_pEnv->GetPerformanceParams();
		ClampVelocity( perf.maxVelocity, perf.maxAngularVelocity );
	}
}

void CJoltObject::ApplyTorqueCenter( const AngularImpulse &torque )
{
	if ( !IsMoveable() || !m_pBody )
		return;

	// World-space angular impulse (kg*m^2*deg/s) -> rad. Jolt applies the world
	// inverse inertia, same as IVP async_rot_push_core_multiple_ws.
	m_pEnv->GetBodyInterface().AddAngularImpulse( m_bodyID, SourceToJoltAngular( torque ) );
	if ( !m_pShadow )
	{
		const physics_performanceparams_t &perf = m_pEnv->GetPerformanceParams();
		ClampVelocity( perf.maxVelocity, perf.maxAngularVelocity );
	}
}

void CJoltObject::CalculateForceOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerForce, AngularImpulse *centerTorque ) const
{
	const JPH::Vec3 force = SourceToJoltImpulse( forceVector );
	JPH::Vec3 torqueLocal = JPH::Vec3::sZero();
	if ( m_pBody )
	{
		const JPH::Vec3 r = JPH::Vec3( SourceToJoltRPosition( worldPosition ) - m_pBody->GetCenterOfMassPosition() );
		torqueLocal = m_pBody->GetRotation().InverseRotate( r.Cross( force ) );
	}
	if ( centerTorque )
		*centerTorque = JoltToSourceAngular( torqueLocal );
	if ( centerForce )
		*centerForce = forceVector;
}

void CJoltObject::CalculateVelocityOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerVelocity, AngularImpulse *centerAngularVelocity ) const
{
	const JPH::Vec3 force = SourceToJoltImpulse( forceVector );
	JPH::Vec3 torqueLocal = JPH::Vec3::sZero();
	if ( m_pBody )
	{
		const JPH::Vec3 r = JPH::Vec3( SourceToJoltRPosition( worldPosition ) - m_pBody->GetCenterOfMassPosition() );
		torqueLocal = m_pBody->GetRotation().InverseRotate( r.Cross( force ) );
	}
	const JPH::Vec3 invI = EffectiveInvInertia( m_inertia, m_flMass, GetHingedAxis() );
	if ( centerAngularVelocity )
		*centerAngularVelocity = JoltToSourceAngular( torqueLocal * invI );
	if ( centerVelocity )
		*centerVelocity = forceVector * SafeInv( m_flMass );
}

float CJoltObject::CalculateLinearDrag( const Vector &unitDirection ) const
{
	JPH::Vec3 local = SourceToJoltDirection( unitDirection );
	if ( m_pBody )
		local = m_pBody->GetRotation().InverseRotate( local );
	return DragInDirection( m_dragBasis, m_flDragCoefficient, local );
}

float CJoltObject::CalculateAngularDrag( const Vector &objectSpaceRotationAxis ) const
{
	// drag factor is per-radian, convert to per-degree
	return AngularDragInDirection( m_angDragBasis, m_flAngDragCoefficient, SourceToJoltDirection( objectSpaceRotationAxis ) ) * kDegToRad;
}

//=============================================================================
// Contacts
//=============================================================================
bool CJoltObject::GetContactPoint( Vector *contactPoint, IPhysicsObject **contactObject ) const
{
	if ( !m_pEnv )
		return false;

	CUtlVector<JoltContactPoint_t *> contacts;
	m_pEnv->GetContactListener().GetContactsForObject( this, contacts );
	for ( int i = 0; i < contacts.Count(); ++i )
	{
		const JoltContactPoint_t *pContact = contacts[i];
		if ( !pContact || pContact->bMarkedForDelete )
			continue;
		CJoltObject *pOther = ( pContact->pObject0 == this ) ? pContact->pObject1 : pContact->pObject0;
		if ( contactPoint )
			*contactPoint = pContact->point;
		if ( contactObject )
			*contactObject = pOther;
		return true;
	}
	return false;
}

IPhysicsFrictionSnapshot *CJoltObject::CreateFrictionSnapshot()
{
	return new CJoltFrictionSnapshot( this );
}

void CJoltObject::DestroyFrictionSnapshot( IPhysicsFrictionSnapshot *pSnapshot )
{
	delete static_cast<CJoltFrictionSnapshot *>( pSnapshot );
}

//=============================================================================
// Shadow
//=============================================================================
void CJoltObject::SetShadow( float maxSpeed, float maxAngularSpeed, bool allowPhysicsMovement, bool allowPhysicsRotation )
{
	if ( m_pShadow )
	{
		m_pShadow->MaxSpeed( maxSpeed, maxAngularSpeed );
		return;
	}

	m_bShadowTempGravityDisable = false;
	IPhysicsShadowController *pShadow = m_pEnv->CreateShadowController( this, allowPhysicsMovement, allowPhysicsRotation );
	m_pShadow = static_cast<CJoltShadowController *>( pShadow );
	if ( m_pShadow )
		m_pShadow->MaxSpeed( maxSpeed, maxAngularSpeed );
	// The game uses shadow/AI control as a collision filter indicator.
	RecheckCollisionFilter();
}

void CJoltObject::UpdateShadow( const Vector &targetPosition, const QAngle &targetAngles, bool tempDisableGravity, float timeOffset )
{
	if ( tempDisableGravity != m_bShadowTempGravityDisable )
	{
		m_bShadowTempGravityDisable = tempDisableGravity;
		if ( !m_pShadow || m_pShadow->AllowsTranslation() )
			EnableGravity( !m_bShadowTempGravityDisable );
	}
	if ( m_pShadow )
		m_pShadow->Update( targetPosition, targetAngles, timeOffset );
}

int CJoltObject::GetShadowPosition( Vector *position, QAngle *angles ) const
{
	// IVP returned the transform at the next PSI: extrapolate one step.
	if ( !m_pBody )
	{
		GetPosition( position, angles );
		return 1;
	}

	const float dt = m_pEnv ? m_pEnv->GetTimestep() : kJoltDefaultTimestep;
	JPH::Quat rot = m_pBody->GetRotation();
	JPH::Vec3 com = JPH::Vec3( m_pBody->GetCenterOfMassPosition() );
	if ( !m_pBody->IsStatic() && m_pBody->IsActive() )
	{
		com += m_pBody->GetLinearVelocity() * dt;
		const JPH::Vec3 w = m_pBody->GetAngularVelocity();
		const float len = w.Length();
		if ( len > 1e-6f )
			rot = ( JPH::Quat::sRotation( w / len, len * dt ) * rot ).Normalized();
	}
	if ( position )
		*position = JoltToSourcePosition( com - rot * m_pBody->GetShape()->GetCenterOfMass() );
	if ( angles )
		*angles = JoltToSourceRotation( rot );
	return 1;
}

IPhysicsShadowController *CJoltObject::GetShadowController( void ) const
{
	return m_pShadow;
}

void CJoltObject::RemoveShadowController()
{
	if ( !m_pShadow )
		return;
	CJoltShadowController *pShadow = m_pShadow;
	m_pShadow = nullptr;
	if ( m_pEnv )
		m_pEnv->DestroyShadowController( pShadow );
}

float CJoltObject::ComputeShadowControl( const hlshadowcontrol_params_t &params, float secondsToArrival, float dt )
{
	JoltShadowControlParams_t joltParams;
	ConvertShadowParamsToJolt( params, joltParams );
	return ComputeShadowControllerJolt( this, joltParams, secondsToArrival, dt );
}

//=============================================================================
// Collide / name
//=============================================================================
const CPhysCollide *CJoltObject::GetCollide( void ) const	{ return m_pCollide; }
const char *CJoltObject::GetName() const					{ return m_pName; }

//=============================================================================
// Triggers / hinges
//=============================================================================
void CJoltObject::BecomeTrigger()
{
	if ( IsTrigger() )
		return;

	if ( m_pShadow )
	{
		// triggers won't have the standard collisions, so the material change is
		// no longer necessary (also fixes surfaceprops if the trigger becomes a fluid)
		m_pShadow->UseShadowMaterial( false );
	}
	EnableDrag( false );
	EnableGravity( false );

	m_bTrigger = true;
	if ( m_pBody )
	{
		JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
		bi.SetIsSensor( m_bodyID, true );
		// Static / pinned triggers must still see sleeping and static-motion
		// objects entering them (IVP phantoms tracked every core).
		m_pBody->SetCollideKinematicVsNonDynamic( true );
	}
	UpdateObjectLayer();
}

void CJoltObject::RemoveTrigger()
{
	if ( !IsTrigger() )
		return;

	m_bTrigger = false;
	if ( m_pBody )
	{
		m_pEnv->GetBodyInterface().SetIsSensor( m_bodyID, false );
		m_pBody->SetCollideKinematicVsNonDynamic( false );
	}
	UpdateObjectLayer();
}

void CJoltObject::BecomeHinged( int localAxis )
{
	if ( localAxis < 0 || localAxis > 2 )
		return;
	m_hingedAxis = (unsigned char)( localAxis + 1 );
	if ( IsMoveable() )
		ApplyMassToBody( m_pBody, m_flMass, m_inertia, GetHingedAxis() );
}

void CJoltObject::RemoveHinged()
{
	m_hingedAxis = 0;
	ApplyMassToBody( m_pBody, m_flMass, m_inertia, -1 );
}

//=============================================================================
// Controller / constraint bookkeeping
//=============================================================================
void CJoltObject::AddConstraint( CJoltConstraint *pConstraint )
{
	if ( pConstraint && m_constraints.Find( pConstraint ) == m_constraints.InvalidIndex() )
		m_constraints.AddToTail( pConstraint );
}

void CJoltObject::RemoveConstraint( CJoltConstraint *pConstraint )
{
	m_constraints.FindAndFastRemove( pConstraint );
}

void CJoltObject::AddMotionController( CJoltMotionController *pController )
{
	if ( pController && m_motionControllers.Find( pController ) == m_motionControllers.InvalidIndex() )
		m_motionControllers.AddToTail( pController );
}

void CJoltObject::RemoveMotionController( CJoltMotionController *pController )
{
	m_motionControllers.FindAndFastRemove( pController );
}

void CJoltObject::PrepareForDestroy()
{
	// Prevent callbacks to the game / queued events for this object.
	m_callbacks |= CALLBACK_MARKED_FOR_DELETE;

	RemoveShadowController();

	if ( m_pFluid )
	{
		CJoltFluidController *pFluid = m_pFluid;
		m_pFluid = nullptr;
		pFluid->OnObjectDestroyed( this );
	}

	// Copy first: the callbacks may call back into Remove*().
	if ( m_motionControllers.Count() )
	{
		CUtlVector<CJoltMotionController *> controllers;
		controllers.AddVectorToTail( m_motionControllers );
		m_motionControllers.RemoveAll();
		for ( int i = 0; i < controllers.Count(); ++i )
			controllers[i]->OnObjectDestroyed( this );
	}

	if ( m_constraints.Count() )
	{
		CUtlVector<CJoltConstraint *> constraints;
		constraints.AddVectorToTail( m_constraints );
		m_constraints.RemoveAll();
		for ( int i = 0; i < constraints.Count(); ++i )
			constraints[i]->OnObjectDestroyed( this );
	}

	// Wake whatever rests on us unless a silent delete was requested (IVP
	// delete_and_check_vicinity vs delete_silently).
	const bool bSilent = m_bForceSilentDelete || !m_bHasTouchedDynamic;
	if ( !bSilent && m_pEnv && m_pBody )
	{
		CUtlVector<JoltContactPoint_t *> contacts;
		m_pEnv->GetContactListener().GetContactsForObject( this, contacts );
		for ( int i = 0; i < contacts.Count(); ++i )
		{
			CJoltObject *pOther = ( contacts[i]->pObject0 == this ) ? contacts[i]->pObject1 : contacts[i]->pObject0;
			if ( pOther && pOther != this && !pOther->IsMarkedForDelete() )
				pOther->Wake();
		}
	}

	if ( m_pEnv )
		m_pEnv->GetContactListener().OnObjectDestroyed( this );

	DestroyBody();
}

void CJoltObject::DestroyBody()
{
	if ( m_bodyID.IsInvalid() || !m_pEnv )
	{
		m_pBody = nullptr;
		return;
	}
	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	if ( bi.IsAdded( m_bodyID ) )
		bi.RemoveBody( m_bodyID );
	bi.DestroyBody( m_bodyID );
	m_bodyID = JPH::BodyID();
	m_pBody = nullptr;
}

//=============================================================================
// Debug
//=============================================================================
void CJoltObject::OutputDebugInfo() const
{
	Msg( "-----------------\nObject: %s\n", m_pName );
	Msg( "Mass: %.3e (inv %.3e)\n", GetMass(), GetInvMass() );
	const Vector inertia = GetInertia();
	const Vector invInertia = GetInvInertia();
	Msg( "Inertia: %.3e, %.3e, %.3e (inv %.3e, %.3e, %.3e)\n", inertia.x, inertia.y, inertia.z, invInertia.x, invInertia.y, invInertia.z );

	Vector speed;
	AngularImpulse angSpeed;
	GetVelocity( &speed, &angSpeed );
	Msg( "Velocity: %.2f, %.2f, %.2f \n", speed.x, speed.y, speed.z );
	Msg( "Ang Velocity: %.2f, %.2f, %.2f \n", angSpeed.x, angSpeed.y, angSpeed.z );

	float damp, angDamp;
	GetDamping( &damp, &angDamp );
	Msg( "Damping %.3e linear, %.3e angular\n", damp, angDamp );

	Msg( "Linear Drag: %.2f, %.2f, %.2f (factor %.2f)%s\n", m_dragBasis.x, m_dragBasis.y, m_dragBasis.z, m_flDragCoefficient, m_bDragEnabled ? "" : " (disabled)" );
	Msg( "Angular Drag: %.2f, %.2f, %.2f (factor %.2f)\n", m_angDragBasis.x, m_angDragBasis.y, m_angDragBasis.z, m_flAngDragCoefficient );

	if ( IsHinged() )
	{
		const char *pAxisNames[] = { "x", "y", "z" };
		Msg( "Hinged on %s axis\n", pAxisNames[m_hingedAxis - 1] );
	}
	Msg( "attached to %d motion controllers, %d constraints%s%s\n", m_motionControllers.Count(), m_constraints.Count(),
		m_pShadow ? ", shadow" : "", m_pFluid ? ", fluid" : "" );
	Msg( "State: %s, Collision %s, Motion %s, %sFlags %04X (game %04x, index %d)\n",
		IsAsleep() ? "Asleep" : "Awake",
		IsCollisionEnabled() ? "Enabled" : "Disabled",
		IsStatic() ? "Static" : ( IsMotionEnabled() ? "Enabled" : "Disabled" ),
		( GetCallbackFlags() & CALLBACK_MARKED_FOR_TEST ) ? "Debug! " : "",
		(int)GetCallbackFlags(), (int)GetGameFlags(), (int)GetGameIndex() );

	float matDensity = 0, matThickness = 0, matFriction = 0, matElasticity = 0;
	g_JoltSurfaceProps.GetPhysicsProperties( m_materialIndex, &matDensity, &matThickness, &matFriction, &matElasticity );
	const char *pMatName = g_JoltSurfaceProps.GetPropName( m_materialIndex );
	Msg( "Material: %s : density(%.1f), thickness(%.2f), friction(%.2f), elasticity(%.2f)\n", pMatName ? pMatName : "(null)",
		matDensity, matThickness, matFriction, matElasticity );
	if ( m_pBody )
		Msg( "Jolt body %u, layer %d\n", m_bodyID.GetIndexAndSequenceNumber(), (int)GetLayerCategory( m_pBody->GetObjectLayer() ) );
	if ( GetCollide() )
		g_JoltCollision.OutputDebugInfo( GetCollide() );
}
