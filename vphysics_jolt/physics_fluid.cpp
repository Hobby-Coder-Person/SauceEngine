//=============================================================================
// vphysics_jolt - IPhysicsFluidController.
//
// The fluid object is a trigger body (LAYER_TRIGGER / Jolt sensor). The
// contact listener reports objects entering / leaving it in PostStep via
// OnObjectEnter / OnObjectLeave (the game's FluidStartTouch / FluidEndTouch
// events are raised by the contact listener, not here). Every PreStep,
// Simulate() applies buoyancy + drag to each touching object with
// JPH::Body::ApplyBuoyancyImpulse against the fluid surface plane.
//
// Like IVP's CLiquidSurfaceDescriptor, the surface plane and current are kept
// in the fluid OBJECT's space (m_surfacePlane / m_currentVelocity) and
// transformed to world each time, so moving fluid volumes work.
//
// Parameters (IVP CreateFluidController):
//   density       = fluid object's surfaceprop density (kg/m^3), scaled per
//                   object by IPhysicsObject::SetBuoyancyRatio.
//   damping       = fluidparams_t::damping (pressure damping) -> Jolt linear drag
//   torque factor = 0.01 (IVP hard-coded)                      -> Jolt angular drag
//   Objects with a shadow controller or without CALLBACK_DO_FLUID_SIMULATION
//   get no buoyancy (IVP set medium_density = 0 for them).
//=============================================================================

#include "jolt_internal.h"

namespace
{
	constexpr float kIVPTorqueFactor	= 0.01f;	// IVP buoyancy_input.torque_factor
	constexpr float kIVPViscosityFactor	= 0.0f;		// IVP buoyancy_input.viscosity_factor
}

CJoltFluidController::CJoltFluidController( CJoltEnvironment *pEnv, CJoltObject *pFluidObject, const fluidparams_t &params )
	: m_pEnv( pEnv ), m_pFluidObject( pFluidObject ), m_pGameData( params.pGameData )
{
	m_flDamping = params.damping;
	m_flTorqueFactor = kIVPTorqueFactor;
	m_flViscosityFactor = kIVPViscosityFactor;
	m_nContents = params.contents;
	m_bUseAerodynamics = params.useAerodynamics;
	m_flDensity = 1000.0f;

	// World plane / current -> fluid object space.
	cplane_t worldPlane;
	worldPlane.normal = params.surfacePlane.AsVector3D();
	worldPlane.dist = params.surfacePlane[3];
	cplane_t localPlane = worldPlane;
	m_currentVelocity = params.currentVelocity;

	if ( m_pFluidObject )
	{
		matrix3x4_t objectToWorld;
		m_pFluidObject->GetPositionMatrix( &objectToWorld );
		MatrixITransformPlane( objectToWorld, worldPlane, localPlane );
		VectorIRotate( params.currentVelocity, objectToWorld, m_currentVelocity );

		const int surfaceIndex = m_pFluidObject->GetMaterialIndex();
		if ( const surfacedata_t *pSurface = g_JoltSurfaceProps.GetSurfaceData( surfaceIndex ) )
			m_flDensity = pSurface->physics.density;

		if ( !m_pFluidObject->IsTrigger() )
			m_pFluidObject->BecomeTrigger();
		m_pFluidObject->SetFluidController( this );
	}

	m_surfacePlane.Init( localPlane.normal.x, localPlane.normal.y, localPlane.normal.z, localPlane.dist );
}

CJoltFluidController::~CJoltFluidController()
{
	if ( m_pFluidObject && m_pFluidObject->GetFluidController() == this )
		m_pFluidObject->SetFluidController( nullptr );
	m_pFluidObject = nullptr;
	m_touching.Purge();
}

void CJoltFluidController::SetGameData( void *pGameData )
{
	m_pGameData = pGameData;
}

void *CJoltFluidController::GetGameData( void ) const
{
	return m_pGameData;
}

void CJoltFluidController::GetSurfacePlane( Vector *pNormal, float *pDist ) const
{
	cplane_t localPlane, worldPlane;
	localPlane.normal.Init( m_surfacePlane.x, m_surfacePlane.y, m_surfacePlane.z );
	localPlane.dist = m_surfacePlane.w;
	worldPlane = localPlane;

	if ( m_pFluidObject )
	{
		matrix3x4_t objectToWorld;
		m_pFluidObject->GetPositionMatrix( &objectToWorld );
		MatrixTransformPlane( objectToWorld, localPlane, worldPlane );
	}

	if ( pNormal )
		*pNormal = worldPlane.normal;
	if ( pDist )
		*pDist = worldPlane.dist;
}

float CJoltFluidController::GetDensity() const
{
	return m_flDensity;
}

void CJoltFluidController::WakeAllSleepingObjects()
{
	for ( int i = 0; i < m_touching.Count(); ++i )
	{
		CJoltObject *pObject = m_touching[i];
		if ( pObject && !pObject->IsMarkedForDelete() && pObject->IsAsleep() )
			pObject->Wake();
	}
}

int CJoltFluidController::GetContents() const
{
	return m_nContents;
}

void CJoltFluidController::OnObjectEnter( CJoltObject *pObject )
{
	if ( !pObject || pObject == m_pFluidObject || pObject->IsStatic() )
		return;
	if ( m_touching.Find( pObject ) == m_touching.InvalidIndex() )
		m_touching.AddToTail( pObject );
}

void CJoltFluidController::OnObjectLeave( CJoltObject *pObject )
{
	m_touching.FindAndRemove( pObject );
}

void CJoltFluidController::OnObjectDestroyed( CJoltObject *pObject )
{
	if ( pObject == m_pFluidObject )
	{
		m_pFluidObject = nullptr;
		m_touching.Purge();
		return;
	}
	m_touching.FindAndRemove( pObject );
}

void CJoltFluidController::Simulate( float dt )
{
	if ( !m_pFluidObject || m_touching.Count() == 0 || dt <= 0.0f )
		return;

	// World-space surface and current.
	Vector normal;
	float dist;
	GetSurfacePlane( &normal, &dist );
	const float normalLen = VectorNormalize( normal );
	if ( normalLen < 1e-6f )
		return;
	dist /= normalLen;

	Vector currentWorld;
	{
		matrix3x4_t objectToWorld;
		m_pFluidObject->GetPositionMatrix( &objectToWorld );
		VectorRotate( m_currentVelocity, objectToWorld, currentWorld );
	}

	const JPH::Vec3 surfaceNormal = SourceToJoltDirection( normal );
	const JPH::RVec3 surfacePoint = JPH::RVec3( surfaceNormal * SourceToJoltDistance( dist ) );
	const JPH::Vec3 fluidVelocity = SourceToJoltVelocity( currentWorld );
	const JPH::Vec3 gravity = m_pEnv->GetPhysicsSystem().GetGravity();
	const float linearDrag = Max( 0.0f, m_flDamping );
	const float angularDrag = Max( 0.0f, m_flTorqueFactor );

	for ( int i = m_touching.Count() - 1; i >= 0; --i )
	{
		CJoltObject *pObject = m_touching[i];
		if ( !pObject || pObject->IsMarkedForDelete() || pObject->IsStatic() || !pObject->IsMoveable() )
			continue;
		// IVP: no buoyancy for shadow-controlled objects or objects that opted out.
		if ( pObject->GetShadowController() || !( pObject->CallbackFlags() & CALLBACK_DO_FLUID_SIMULATION ) )
			continue;

		JPH::Body *pBody = pObject->GetBody();
		if ( !pBody || !pBody->IsDynamic() || !pBody->IsActive() )
			continue;

		const float invMass = pBody->GetMotionProperties()->GetInverseMass();
		if ( invMass <= 0.0f )
			continue;

		float totalVolume = 0.0f, submergedVolume = 0.0f;
		JPH::Vec3 centerOfBuoyancy;
		pBody->GetSubmergedVolume( surfacePoint, surfaceNormal, totalVolume, submergedVolume, centerOfBuoyancy );
		if ( submergedVolume <= 0.0f || totalVolume <= 0.0f )
			continue;

		// Jolt buoyancy factor B gives fluid density = B / (V * invMass); we want
		// density * buoyancyRatio (IVP CBuoyancyAttacher::get_parameters_per_core).
		const float fluidDensity = m_flDensity * pObject->GetBuoyancyRatio();
		const float buoyancy = fluidDensity * totalVolume * invMass;

		// Body::ApplyBuoyancyImpulse scales the buoyant force by the body's
		// gravity factor, but IVP buoyancy is independent of the object's
		// gravity (EnableGravity(false) objects still float). Evaluate it with
		// a gravity factor of 1 and restore the body's own factor afterwards
		// (exact, and also correct for factor 0; drag does not use gravity).
		JPH::MotionProperties *pMotion = pBody->GetMotionProperties();
		const float gravityFactor = pMotion->GetGravityFactor();
		pMotion->SetGravityFactor( 1.0f );
		pBody->ApplyBuoyancyImpulse( totalVolume, submergedVolume, centerOfBuoyancy, buoyancy,
			linearDrag, angularDrag, fluidVelocity, gravity, dt );
		pMotion->SetGravityFactor( gravityFactor );
	}
}
