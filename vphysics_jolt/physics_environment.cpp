//=============================================================================
// vphysics_jolt - CJoltEnvironment (IPhysicsEnvironment).
//
// One JPH::PhysicsSystem per environment. Simulate() runs fixed steps of
// m_flTimestep: PreStep (controllers, main thread) -> PhysicsSystem::Update
// (worker threads, only Jolt listeners run) -> PostStep (game events, main
// thread). See the design rules in jolt_internal.h.
//
// Save/PreRestore/Restore/PostRestore and the object serialize functions are
// in physics_saverestore.cpp.
//=============================================================================

#include "jolt_internal.h"

//-----------------------------------------------------------------------------
// physics_saverestore.cpp helpers (same module group, not part of the shared header)
//-----------------------------------------------------------------------------
unsigned int	JoltEnv_GetObjectTemplateSize();
bool			JoltEnv_WriteObjectTemplate( CJoltObject *pObject, unsigned char *pBuffer, unsigned int bufferSize );
CJoltObject		*JoltEnv_CreateObjectFromTemplate( CJoltEnvironment *pEnv, void *pGameData, const unsigned char *pBuffer, unsigned int bufferSize, bool enableCollisions, CJoltObject *pExistingMemory );
void			JoltEnv_RegisterConstraintParams( CJoltConstraint *pConstraint, EJoltConstraintType type, const void *pParams, size_t size );
void			JoltEnv_UnregisterConstraintParams( CJoltConstraint *pConstraint );

namespace
{
	//-------------------------------------------------------------------------
	// ShouldCollide result cache.
	//
	// Contract: IPhysicsCollisionSolver::ShouldCollide must be a pure function
	// of game state, and game state cannot change while PhysicsSystem::Update
	// runs (no other game code runs on any thread then). So a result is valid
	// for the rest of the Update it was computed in. Jolt calls
	// OnContactValidate once per new manifold (several per body pair per step
	// for compound / mesh shapes), and every step for pairs whose bounds
	// overlap but which are not in the contact cache, so the cache removes the
	// repeated game calls and most of the contention on m_SolverMutex.
	//
	// The cache is cleared right before every Update. It is deliberately NOT
	// kept across steps: game code (PreStep motion controllers, PostStep
	// collision callbacks, the game between frames) can change collision rules,
	// and it signals that through IPhysicsObject::RecheckCollisionFilter /
	// EnableCollisions / SetCallbackFlags, which live in physics_object.cpp and
	// only invalidate Jolt's contact cache - the environment is not told. A
	// cross-step cache would need those to call an environment hook (header
	// change), and stale "don't collide" answers would be very visible bugs.
	// Main-thread queries (RecheckContactPoints, DebugCheckContacts) bypass it.
	//-------------------------------------------------------------------------
	struct ShouldCollideEntry
	{
		const CJoltEnvironment	*pEnv;
		const CJoltObject		*p0;
		const CJoltObject		*p1;
		bool					result;
	};
	std::mutex										g_ShouldCollideCacheMutex;
	std::unordered_map<JPH::uint64, ShouldCollideEntry>	g_ShouldCollideCache;

	void ClearShouldCollideCache( const CJoltEnvironment *pEnv )
	{
		std::lock_guard<std::mutex> lock( g_ShouldCollideCacheMutex );
		if ( g_ShouldCollideCache.empty() )
			return;
		for ( auto it = g_ShouldCollideCache.begin(); it != g_ShouldCollideCache.end(); )
		{
			if ( it->second.pEnv == pEnv )
				it = g_ShouldCollideCache.erase( it );
			else
				++it;
		}
	}

	//-------------------------------------------------------------------------
	// Debug overlay used when the engine did not provide one (IVP did the same).
	//-------------------------------------------------------------------------
	class CJoltNullDebugOverlay final : public IVPhysicsDebugOverlay
	{
	public:
		void AddEntityTextOverlay( int, int, float, int, int, int, int, const char *, ... ) override {}
		void AddBoxOverlay( const Vector &, const Vector &, const Vector &, QAngle const &, int, int, int, int, float ) override {}
		void AddTriangleOverlay( const Vector &, const Vector &, const Vector &, int, int, int, int, bool, float ) override {}
		void AddLineOverlay( const Vector &, const Vector &, int, int, int, bool, float ) override {}
		void AddTextOverlay( const Vector &, float, const char *, ... ) override {}
		void AddTextOverlay( const Vector &, int, float, const char *, ... ) override {}
		void AddScreenTextOverlay( float, float, float, int, int, int, int, const char * ) override {}
		void AddSweptBoxOverlay( const Vector &, const Vector &, const Vector &, const Vector &, const QAngle &, int, int, int, int, float ) override {}
		void AddTextOverlayRGB( const Vector &, int, float, float, float, float, float, const char *, ... ) override {}
	};
	CJoltNullDebugOverlay g_JoltNullDebugOverlay;

	// Default gravity until the game calls SetGravity (9.81 m/s^2 down).
	const Vector kDefaultGravity( 0.0f, 0.0f, -9.81f * kMetersToInches );

	// Constraint-break notification is deferred while PostStep runs the break
	// checks, so game code may destroy the constraint from ConstraintBroken().
	CJoltEnvironment					*g_pBreakCheckEnv = nullptr;
	std::vector<IPhysicsConstraint *>	g_PendingBrokenConstraints;

	// Simple filters for environment traces.
	class CJoltTraceBodyFilter final : public JPH::BodyFilter
	{
	public:
		CJoltTraceBodyFilter( IPhysicsTraceFilter *pFilter, unsigned int fMask ) : m_pFilter( pFilter ), m_fMask( fMask ) {}

		bool ShouldCollideLocked( const JPH::Body &inBody ) const override
		{
			CJoltObject *pObject = JoltObjectFromBody( inBody );
			if ( !pObject || pObject->IsMarkedForDelete() )
				return false;
			if ( !( pObject->GetContents() & m_fMask ) )
				return false;
			if ( m_pFilter && !m_pFilter->ShouldHitObject( pObject, (int)m_fMask ) )
				return false;
			return true;
		}

	private:
		IPhysicsTraceFilter	*m_pFilter;
		unsigned int		m_fMask;
	};

	void FillTraceHit( const Ray_t &ray, float fraction, const Vector &normal, CJoltObject *pObject, int surfaceIndex, bool bStartSolid, trace_t *pTrace )
	{
		pTrace->fraction = Clamp( fraction, 0.0f, 1.0f );
		pTrace->startpos = ray.m_Start + ray.m_StartOffset;
		pTrace->endpos = pTrace->startpos + ray.m_Delta * pTrace->fraction;
		pTrace->plane.normal = normal;
		pTrace->plane.dist = DotProduct( pTrace->endpos, normal );
		pTrace->plane.type = 3;
		pTrace->plane.signbits = 0;
		pTrace->contents = pObject ? (int)pObject->GetContents() : CONTENTS_SOLID;
		pTrace->startsolid = bStartSolid;
		pTrace->allsolid = bStartSolid && fraction <= 0.0f && ray.m_Delta.LengthSqr() <= 0.0f;
		pTrace->surface.surfaceProps = (short)( surfaceIndex >= 0 ? surfaceIndex : 0 );
	}
}

//=============================================================================
// Construction
//=============================================================================

CJoltEnvironment::CJoltEnvironment()
	: m_contactListener( this ),
	  m_activationListener( this )
{
	JoltEnsureInitialized();

	m_pTempAllocator = new JPH::TempAllocatorImplWithMallocFallback( (JPH::uint)kJoltTempAllocatorSize );

	m_physicsSystem.Init( kJoltMaxBodies, kJoltNumBodyMutexes, kJoltMaxBodyPairs, kJoltMaxContactConstraints,
		g_JoltBPLayerInterface, g_JoltObjectVsBPFilter, g_JoltObjectLayerPairFilter );
	m_physicsSystem.SetContactListener( &m_contactListener );
	m_physicsSystem.SetBodyActivationListener( &m_activationListener );

	// Tuned for Source scale: props are 0.1 - 3 m, IVP's collision tolerance
	// was 1/4 inch, players and NPC shadows push things around constantly.
	JPH::PhysicsSettings settings;
	settings.mSpeculativeContactDistance	= 0.02f;	// ~0.8 in
	// Allowed resting penetration. Jolt's default (2 cm) and 5 mm both made
	// props visibly sink into floors; IVP rested slightly *above* surfaces.
	// 1 mm (~0.04 in) is invisible; the speculative contact distance above
	// keeps stacks stable (bodies start resolving before they touch).
	settings.mPenetrationSlop				= 0.001f;
	settings.mMaxPenetrationDistance		= 0.2f;
	settings.mLinearCastThreshold			= 0.75f;
	settings.mLinearCastMaxPenetration		= 0.25f;
	settings.mNumVelocitySteps				= 10;
	settings.mNumPositionSteps				= 2;
	settings.mBaumgarte						= 0.2f;
	settings.mMinVelocityForRestitution		= 0.5f;		// Source props bounce at lower speeds than Jolt's default 1 m/s
	settings.mTimeBeforeSleep				= 0.5f;
	settings.mPointVelocitySleepThreshold	= 0.03f;
	settings.mAllowSleeping					= true;
	settings.mUseLargeIslandSplitter		= true;
	m_physicsSystem.SetPhysicsSettings( settings );

	m_gravity = kDefaultGravity;
	m_physicsSystem.SetGravity( SourceToJoltPosition( m_gravity ) );

	m_performanceParams.Defaults();
	memset( &m_stats, 0, sizeof( m_stats ) );
	SetPerformanceSettings( &m_performanceParams );
}

CJoltEnvironment::~CJoltEnvironment()
{
	// no callbacks during shutdown
	m_pCollisionSolver = nullptr;
	m_pCollisionEvents = nullptr;
	m_pObjectEvents = nullptr;
	m_pConstraintEvents = nullptr;
	m_bDeleteQuick = true;
	m_bInSimulation = false;
	m_bQueueDeleteObject = false;

	// 1) Vehicles first: they own wheel proxy objects and destroy them through us.
	for ( int i = m_vehicles.Count() - 1; i >= 0; --i )
		delete m_vehicles[i];
	m_vehicles.Purge();

	// 2) Detach + remove every object (bodies go away, controllers and
	//    constraints get OnObjectDestroyed) but keep the memory until the
	//    controllers are gone.
	m_bQueueDeleteObject = true;
	while ( m_objects.Count() )
	{
		CJoltObject *pObject = ToJoltObject( m_objects.Tail() );
		m_objects.Remove( m_objects.Count() - 1 );
		DestroyObjectInternal( pObject );
	}

	// 3) Controllers / constraints (no longer reference any body).
	for ( int i = m_playerControllers.Count() - 1; i >= 0; --i )		delete m_playerControllers[i];
	for ( int i = m_shadowControllers.Count() - 1; i >= 0; --i )		delete m_shadowControllers[i];
	for ( int i = m_motionControllers.Count() - 1; i >= 0; --i )		delete m_motionControllers[i];
	for ( int i = m_springs.Count() - 1; i >= 0; --i )					delete m_springs[i];
	for ( int i = m_fluids.Count() - 1; i >= 0; --i )					delete m_fluids[i];
	for ( int i = m_constraints.Count() - 1; i >= 0; --i )
	{
		JoltEnv_UnregisterConstraintParams( m_constraints[i] );
		delete m_constraints[i];
	}
	for ( int i = m_constraintGroups.Count() - 1; i >= 0; --i )		delete m_constraintGroups[i];
	m_playerControllers.Purge();
	m_shadowControllers.Purge();
	m_motionControllers.Purge();
	m_springs.Purge();
	m_fluids.Purge();
	m_constraints.Purge();
	m_constraintGroups.Purge();

	// 4) Object memory.
	m_bQueueDeleteObject = false;
	CleanupDeleteList();
	m_activeObjects.Purge();
	m_disabledPairs.clear();

	ClearShouldCollideCache( this );
	m_contactListener.Clear();
	m_activationListener.DispatchEvents();	// drains (all bodies are gone -> no callbacks)

	m_physicsSystem.SetContactListener( nullptr );
	m_physicsSystem.SetBodyActivationListener( nullptr );

	delete m_pTempAllocator;
	m_pTempAllocator = nullptr;
}

//=============================================================================
// Debug overlay / gravity / air
//=============================================================================

void CJoltEnvironment::SetDebugOverlay( CreateInterfaceFn debugOverlayFactory )
{
	m_pDebugOverlay = nullptr;
	if ( debugOverlayFactory )
		m_pDebugOverlay = (IVPhysicsDebugOverlay *)debugOverlayFactory( VPHYSICS_DEBUG_OVERLAY_INTERFACE_VERSION, nullptr );
	if ( !m_pDebugOverlay )
		m_pDebugOverlay = &g_JoltNullDebugOverlay;
}

IVPhysicsDebugOverlay *CJoltEnvironment::GetDebugOverlay( void )
{
	return m_pDebugOverlay ? m_pDebugOverlay : &g_JoltNullDebugOverlay;
}

void CJoltEnvironment::SetGravity( const Vector &gravityVector )
{
	m_gravity = gravityVector;
	m_physicsSystem.SetGravity( SourceToJoltPosition( gravityVector ) );
	DevMsg( 1, "Set Gravity %.1f\n", gravityVector.Length() );
}

void CJoltEnvironment::GetGravity( Vector *pGravityVector ) const
{
	if ( pGravityVector )
		*pGravityVector = m_gravity;
}

void CJoltEnvironment::SetAirDensity( float density )
{
	m_flAirDensity = density;
}

float CJoltEnvironment::GetAirDensity( void ) const
{
	return m_flAirDensity;
}

//=============================================================================
// Objects
//=============================================================================

void CJoltEnvironment::AddObject( CJoltObject *pObject )
{
	if ( !pObject )
		return;
	// CreateJoltObject registers the object; Create* below call this again
	// defensively - the newest object is always the tail, so this dedupes in O(1).
	if ( m_objects.Count() && m_objects.Tail() == pObject )
		return;
	m_objects.AddToTail( pObject );
}

IPhysicsObject *CJoltEnvironment::CreatePolyObject( const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams )
{
	if ( !pCollisionModel )
		return nullptr;
	CJoltObject *pObject = CreateJoltObject( this, pCollisionModel, materialIndex, position, angles, pParams, false );
	AddObject( pObject );
	return pObject;
}

IPhysicsObject *CJoltEnvironment::CreatePolyObjectStatic( const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams )
{
	if ( !pCollisionModel )
		return nullptr;
	CJoltObject *pObject = CreateJoltObject( this, pCollisionModel, materialIndex, position, angles, pParams, true );
	AddObject( pObject );
	return pObject;
}

IPhysicsObject *CJoltEnvironment::CreateSphereObject( float radius, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic )
{
	CJoltObject *pObject = CreateJoltSphere( this, radius, materialIndex, position, angles, pParams, isStatic );
	AddObject( pObject );
	return pObject;
}

void CJoltEnvironment::DestroyObject( IPhysicsObject *pObject )
{
	if ( !pObject )
	{
		DevMsg( "Deleted NULL vphysics object\n" );
		return;
	}

	Assert( !m_bInJoltUpdate );	// illegal from ShouldCollide

	// search from the end: recently created objects are deleted most often
	int index = -1;
	for ( int i = m_objects.Count(); --i >= 0; )
	{
		if ( m_objects[i] == pObject )
		{
			index = i;
			break;
		}
	}

	CJoltObject *pJolt = ToJoltObject( pObject );
	if ( index < 0 )
	{
		DevMsg( 1, "error deleting physics object\n" );
		Assert( 0 );	// deleted twice or a bad pointer
		return;
	}

	m_objects.FastRemove( index );
	DestroyObjectInternal( pJolt );
}

void CJoltEnvironment::DestroyObjectInternal( CJoltObject *pObject )
{
	pObject->AddCallbackFlags( CALLBACK_MARKED_FOR_DELETE );

	// Wake everything around the object (Jolt does not wake bodies resting on
	// a removed body; IVP woke the neighbours of a deleted core).
	if ( !m_bDeleteQuick && !pObject->IsForceSilentDelete() )
	{
		JPH::Body *pBody = pObject->GetBody();
		if ( pBody )
		{
			JPH::AABox box = pBody->GetWorldSpaceBounds();
			box.ExpandBy( JPH::Vec3::sReplicate( 2.0f * kInchesToMeters ) );
			GetBodyInterface().ActivateBodiesInAABox( box, JPH::BroadPhaseLayerFilter(), JPH::ObjectLayerFilter() );
		}
	}

	// Controllers tracked by the environment.
	for ( int i = m_springs.Count() - 1; i >= 0; --i )			m_springs[i]->OnObjectDestroyed( pObject );
	for ( int i = m_playerControllers.Count() - 1; i >= 0; --i )	m_playerControllers[i]->OnObjectDestroyed( pObject );
	for ( int i = m_vehicles.Count() - 1; i >= 0; --i )			m_vehicles[i]->OnObjectDestroyed( pObject );
	for ( int i = m_fluids.Count() - 1; i >= 0; --i )			m_fluids[i]->OnObjectDestroyed( pObject );
	// (PrepareForDestroy wakes touching objects from the contact cache, then
	// calls ContactListener::OnObjectDestroyed itself.)

	// active list
	const int activeIndex = pObject->GetActiveIndex();
	if ( activeIndex >= 0 && activeIndex < m_activeObjects.Count() && m_activeObjects[activeIndex] == pObject )
	{
		m_activeObjects.FastRemove( activeIndex );
		if ( activeIndex < m_activeObjects.Count() )
			m_activeObjects[activeIndex]->SetActiveIndex( activeIndex );
	}
	pObject->SetActiveIndex( -1 );

	// Shadow / fluid / motion controllers / constraints + the Jolt body.
	pObject->PrepareForDestroy();

	if ( m_bInSimulation || m_bQueueDeleteObject )
		m_deadObjects.AddToTail( pObject );
	else
		delete pObject;
}

void CJoltEnvironment::CleanupDeleteList( void )
{
	for ( int i = 0; i < m_deadObjects.Count(); ++i )
		delete m_deadObjects[i];
	m_deadObjects.Purge();
}

void CJoltEnvironment::EnableDeleteQueue( bool enable )
{
	m_bQueueDeleteObject = enable;
}

void CJoltEnvironment::SetQuickDelete( bool bQuick )
{
	m_bDeleteQuick = bQuick;
}

int CJoltEnvironment::GetActiveObjectCount() const
{
	return m_activeObjects.Count();
}

void CJoltEnvironment::GetActiveObjects( IPhysicsObject **pOutputObjectList ) const
{
	if ( !pOutputObjectList )
		return;
	for ( int i = 0; i < m_activeObjects.Count(); ++i )
		pOutputObjectList[i] = m_activeObjects[i];
}

const IPhysicsObject **CJoltEnvironment::GetObjectList( int *pOutputObjectCount ) const
{
	const int count = m_objects.Count();
	if ( pOutputObjectCount )
		*pOutputObjectCount = count;
	return count ? (const IPhysicsObject **)m_objects.Base() : nullptr;
}

bool CJoltEnvironment::IsCollisionModelUsed( CPhysCollide *pCollide ) const
{
	for ( int i = m_deadObjects.Count() - 1; i >= 0; --i )
	{
		if ( m_deadObjects[i]->GetCollide() == pCollide )
			return true;
	}
	for ( int i = m_objects.Count() - 1; i >= 0; --i )
	{
		if ( m_objects[i]->GetCollide() == pCollide )
			return true;
	}
	return false;
}

bool CJoltEnvironment::TransferObject( IPhysicsObject *pObject, IPhysicsEnvironment *pDestinationEnvironment )
{
	CJoltEnvironment *pDest = static_cast<CJoltEnvironment *>( pDestinationEnvironment );
	if ( !pObject || !pDest || pDest == this )
		return false;

	const int index = m_objects.Find( pObject );
	if ( index < 0 || ( pObject->GetCallbackFlags() & CALLBACK_MARKED_FOR_DELETE ) )
		return false;

	CJoltObject *pJolt = ToJoltObject( pObject );

	// Player controllers and vehicles keep environment pointers we cannot
	// rebind from here; IVP only ever transferred shadow-controlled props.
	if ( ( pObject->GetCallbackFlags() & CALLBACK_IS_PLAYER_CONTROLLER ) || FindPlayerController( pJolt ) )
		return false;
	for ( int i = 0; i < m_vehicles.Count(); ++i )
	{
		if ( m_vehicles[i]->GetBodyObject() == pJolt )
			return false;
	}

	void *pGameData = pObject->GetGameData();

	// temporarily (and silently) detach the shadow controller
	CJoltShadowController *pShadow = static_cast<CJoltShadowController *>( pObject->GetShadowController() );
	if ( pShadow )
	{
		pJolt->SetShadowControllerInternal( nullptr );
		m_shadowControllers.FindAndRemove( pShadow );
	}

	// templatize
	const unsigned int templateSize = JoltEnv_GetObjectTemplateSize();
	CUtlVector<unsigned char> buffer;
	buffer.SetCount( (int)templateSize );
	if ( !JoltEnv_WriteObjectTemplate( pJolt, buffer.Base(), templateSize ) )
	{
		if ( pShadow )
		{
			pJolt->SetShadowControllerInternal( pShadow );
			m_shadowControllers.AddToTail( pShadow );
		}
		return false;
	}

	// remove from this environment without waking neighbours / events
	m_objects.FastRemove( index );
	pJolt->ForceSilentDelete();
	const bool bOldQuick = m_bDeleteQuick;
	m_bDeleteQuick = true;
	for ( int i = m_springs.Count() - 1; i >= 0; --i )			m_springs[i]->OnObjectDestroyed( pJolt );
	for ( int i = m_fluids.Count() - 1; i >= 0; --i )			m_fluids[i]->OnObjectDestroyed( pJolt );
	for ( int i = m_playerControllers.Count() - 1; i >= 0; --i )	m_playerControllers[i]->OnObjectDestroyed( pJolt );
	const int activeIndex = pJolt->GetActiveIndex();
	if ( activeIndex >= 0 && activeIndex < m_activeObjects.Count() && m_activeObjects[activeIndex] == pJolt )
	{
		m_activeObjects.FastRemove( activeIndex );
		if ( activeIndex < m_activeObjects.Count() )
			m_activeObjects[activeIndex]->SetActiveIndex( activeIndex );
	}
	pJolt->SetActiveIndex( -1 );
	pJolt->PrepareForDestroy();
	m_bDeleteQuick = bOldQuick;

	// recreate in place (same IPhysicsObject pointer) in the destination
	pJolt->~CJoltObject();
	CJoltObject *pNew = JoltEnv_CreateObjectFromTemplate( pDest, pGameData, buffer.Base(), templateSize, true, pJolt );
	if ( !pNew )
	{
		// The memory is a destroyed shell now; reconstruct an empty object so
		// the game's pointer stays valid until it destroys it.
		new ( pJolt ) CJoltObject();
		Warning( "TransferObject: failed to recreate object in the destination environment\n" );
		return false;
	}
	pDest->AddObject( pNew );

	// put it active right away (IVP: fixes hitching)
	pNew->Wake();

	if ( pShadow )
	{
		pNew->SetShadowControllerInternal( pShadow );
		pDest->m_shadowControllers.AddToTail( pShadow );
	}
	return true;
}

//=============================================================================
// Fluids / springs / constraints / controllers
//=============================================================================

IPhysicsFluidController *CJoltEnvironment::CreateFluidController( IPhysicsObject *pFluidObject, fluidparams_t *pParams )
{
	if ( !pFluidObject || !pParams )
		return nullptr;
	CJoltObject *pObject = ToJoltObject( pFluidObject );
	CJoltFluidController *pFluid = new CJoltFluidController( this, pObject, *pParams );
	pObject->SetFluidController( pFluid );
	if ( !pObject->IsTrigger() )
		pObject->BecomeTrigger();
	m_fluids.AddToTail( pFluid );
	return pFluid;
}

void CJoltEnvironment::DestroyFluidController( IPhysicsFluidController *pFluid )
{
	if ( !pFluid )
		return;
	CJoltFluidController *pJoltFluid = static_cast<CJoltFluidController *>( pFluid );
	m_fluids.FindAndRemove( pJoltFluid );
	CJoltObject *pObject = pJoltFluid->GetFluidObject();
	if ( pObject && !pObject->IsMarkedForDelete() && pObject->GetFluidController() == pJoltFluid )
		pObject->SetFluidController( nullptr );
	delete pJoltFluid;
}

IPhysicsSpring *CJoltEnvironment::CreateSpring( IPhysicsObject *pObjectStart, IPhysicsObject *pObjectEnd, springparams_t *pParams )
{
	if ( !pObjectStart || !pObjectEnd || !pParams )
		return nullptr;
	CJoltSpring *pSpring = new CJoltSpring( this, ToJoltObject( pObjectStart ), ToJoltObject( pObjectEnd ), *pParams );
	m_springs.AddToTail( pSpring );
	return pSpring;
}

void CJoltEnvironment::DestroySpring( IPhysicsSpring *pSpring )
{
	if ( !pSpring )
		return;
	CJoltSpring *pJoltSpring = static_cast<CJoltSpring *>( pSpring );
	m_springs.FindAndRemove( pJoltSpring );
	delete pJoltSpring;
}

namespace
{
	template <typename T>
	CJoltConstraint *BuildConstraint( CJoltEnvironment *pEnv, EJoltConstraintType type, IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject,
		IPhysicsConstraintGroup *pGroup, const T &params, bool ( CJoltConstraint::*pfnInit )( const T & ) )
	{
		CJoltConstraint *pConstraint = new CJoltConstraint( pEnv, ToJoltObject( pReferenceObject ), ToJoltObject( pAttachedObject ),
			static_cast<CJoltConstraintGroup *>( pGroup ), type );
		if ( !( pConstraint->*pfnInit )( params ) )
		{
			delete pConstraint;
			return nullptr;
		}
		JoltEnv_RegisterConstraintParams( pConstraint, type, &params, sizeof( T ) );
		return pConstraint;
	}
}

IPhysicsConstraint *CJoltEnvironment::CreateRagdollConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_ragdollparams_t &ragdoll )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_RAGDOLL, pReferenceObject, pAttachedObject, pGroup, ragdoll, &CJoltConstraint::InitRagdoll );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreateHingeConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_hingeparams_t &hinge )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_HINGE, pReferenceObject, pAttachedObject, pGroup, hinge, &CJoltConstraint::InitHinge );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreateFixedConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_fixedparams_t &fixed )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_FIXED, pReferenceObject, pAttachedObject, pGroup, fixed, &CJoltConstraint::InitFixed );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreateSlidingConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_slidingparams_t &sliding )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_SLIDING, pReferenceObject, pAttachedObject, pGroup, sliding, &CJoltConstraint::InitSliding );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreateBallsocketConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_ballsocketparams_t &ballsocket )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_BALLSOCKET, pReferenceObject, pAttachedObject, pGroup, ballsocket, &CJoltConstraint::InitBallsocket );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreatePulleyConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_pulleyparams_t &pulley )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_PULLEY, pReferenceObject, pAttachedObject, pGroup, pulley, &CJoltConstraint::InitPulley );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

IPhysicsConstraint *CJoltEnvironment::CreateLengthConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_lengthparams_t &length )
{
	CJoltConstraint *p = BuildConstraint( this, JOLT_CONSTRAINT_LENGTH, pReferenceObject, pAttachedObject, pGroup, length, &CJoltConstraint::InitLength );
	if ( p ) m_constraints.AddToTail( p );
	return p;
}

void CJoltEnvironment::DestroyConstraint( IPhysicsConstraint *pConstraint )
{
	if ( !pConstraint )
		return;

	CJoltConstraint *pJolt = static_cast<CJoltConstraint *>( pConstraint );
	if ( !m_bDeleteQuick )
	{
		IPhysicsObject *pObj0 = pConstraint->GetReferenceObject();
		if ( pObj0 && !( pObj0->GetCallbackFlags() & CALLBACK_MARKED_FOR_DELETE ) )
			pObj0->Wake();
		IPhysicsObject *pObj1 = pConstraint->GetAttachedObject();
		if ( pObj1 && !( pObj1->GetCallbackFlags() & CALLBACK_MARKED_FOR_DELETE ) )
			pObj1->Wake();
	}

	m_constraints.FindAndRemove( pJolt );
	JoltEnv_UnregisterConstraintParams( pJolt );
	// We are never inside PhysicsSystem::Update when game code runs, so the
	// Jolt constraint can be removed right away (IVP needed a delete queue).
	delete pJolt;
}

IPhysicsConstraintGroup *CJoltEnvironment::CreateConstraintGroup( const constraint_groupparams_t &groupParams )
{
	CJoltConstraintGroup *pGroup = new CJoltConstraintGroup( this, groupParams );
	m_constraintGroups.AddToTail( pGroup );
	return pGroup;
}

void CJoltEnvironment::DestroyConstraintGroup( IPhysicsConstraintGroup *pGroup )
{
	if ( !pGroup )
		return;
	CJoltConstraintGroup *pJolt = static_cast<CJoltConstraintGroup *>( pGroup );
	m_constraintGroups.FindAndRemove( pJolt );
	delete pJolt;
}

IPhysicsShadowController *CJoltEnvironment::CreateShadowController( IPhysicsObject *pObject, bool allowTranslation, bool allowRotation )
{
	if ( !pObject )
		return nullptr;
	CJoltObject *pJolt = ToJoltObject( pObject );
	CJoltShadowController *pShadow = new CJoltShadowController( pJolt, allowTranslation, allowRotation );
	pJolt->SetShadowControllerInternal( pShadow );
	m_shadowControllers.AddToTail( pShadow );
	return pShadow;
}

void CJoltEnvironment::DestroyShadowController( IPhysicsShadowController *pController )
{
	if ( !pController )
		return;
	CJoltShadowController *pShadow = static_cast<CJoltShadowController *>( pController );
	m_shadowControllers.FindAndRemove( pShadow );
	CJoltObject *pObject = pShadow->GetObject();
	if ( pObject && pObject->GetShadowController() == pController )
		pObject->SetShadowControllerInternal( nullptr );
	delete pShadow;
}

IPhysicsPlayerController *CJoltEnvironment::CreatePlayerController( IPhysicsObject *pObject )
{
	if ( !pObject )
		return nullptr;
	CJoltPlayerController *pController = new CJoltPlayerController( this, ToJoltObject( pObject ) );
	if ( m_playerControllers.Find( pController ) < 0 )
		m_playerControllers.AddToTail( pController );
	return pController;
}

void CJoltEnvironment::DestroyPlayerController( IPhysicsPlayerController *pController )
{
	if ( !pController )
		return;
	CJoltPlayerController *pJolt = static_cast<CJoltPlayerController *>( pController );
	m_playerControllers.FindAndRemove( pJolt );
	delete pJolt;
}

IPhysicsMotionController *CJoltEnvironment::CreateMotionController( IMotionEvent *pHandler )
{
	if ( !pHandler )
		return nullptr;	// same as IVP
	CJoltMotionController *pController = new CJoltMotionController( this, pHandler );
	m_motionControllers.AddToTail( pController );
	return pController;
}

void CJoltEnvironment::DestroyMotionController( IPhysicsMotionController *pController )
{
	if ( !pController )
		return;
	CJoltMotionController *pJolt = static_cast<CJoltMotionController *>( pController );
	m_motionControllers.FindAndRemove( pJolt );
	delete pJolt;
}

IPhysicsVehicleController *CJoltEnvironment::CreateVehicleController( IPhysicsObject *pVehicleBodyObject, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace )
{
	if ( !pVehicleBodyObject )
		return nullptr;
	IPhysicsVehicleController *pController = CreateJoltVehicleController( this, ToJoltObject( pVehicleBodyObject ), params, nVehicleType, pGameTrace );
	if ( pController )
		m_vehicles.AddToTail( static_cast<CJoltVehicleController *>( pController ) );
	return pController;
}

void CJoltEnvironment::DestroyVehicleController( IPhysicsVehicleController *pController )
{
	if ( !pController )
		return;
	CJoltVehicleController *pJolt = static_cast<CJoltVehicleController *>( pController );
	m_vehicles.FindAndRemove( pJolt );
	delete pJolt;
}

CJoltPlayerController *CJoltEnvironment::FindPlayerController( const CJoltObject *pObject ) const
{
	for ( int i = m_playerControllers.Count() - 1; i >= 0; --i )
	{
		if ( m_playerControllers[i]->GetJoltObject() == pObject )
			return m_playerControllers[i];
	}
	return nullptr;
}

CJoltFluidController *CJoltEnvironment::FindFluidController( const CJoltObject *pFluidObject ) const
{
	for ( int i = m_fluids.Count() - 1; i >= 0; --i )
	{
		if ( m_fluids[i]->GetFluidObject() == pFluidObject )
			return m_fluids[i];
	}
	return nullptr;
}

//=============================================================================
// Handlers / filtering
//=============================================================================

void CJoltEnvironment::SetCollisionSolver( IPhysicsCollisionSolver *pSolver )
{
	std::lock_guard<std::mutex> lock( m_SolverMutex );
	m_pCollisionSolver = pSolver;
}

void CJoltEnvironment::SetCollisionEventHandler( IPhysicsCollisionEvent *pCollisionEvents )
{
	m_pCollisionEvents = pCollisionEvents;
}

void CJoltEnvironment::SetObjectEventHandler( IPhysicsObjectEvent *pObjectEvents )
{
	m_pObjectEvents = pObjectEvents;
}

void CJoltEnvironment::SetConstraintEventHandler( IPhysicsConstraintEvent *pConstraintEvents )
{
	m_pConstraintEvents = pConstraintEvents;
}

void CJoltEnvironment::EnableConstraintNotify( bool bEnable )
{
	m_bEnableConstraintNotify = bEnable;
}

bool CJoltEnvironment::ShouldCollide( CJoltObject *pObject0, CJoltObject *pObject1 )
{
	if ( !m_pCollisionSolver )
		return true;

	// Outside PhysicsSystem::Update (RecheckContactPoints etc.) always ask the
	// game: rules may just have changed. See the cache contract above.
	const bool bCache = m_bInJoltUpdate;
	const JPH::uint64 key = PairKey( pObject0, pObject1 ) ^ ( (JPH::uint64)(uintptr_t)this * 0xC2B2AE3D27D4EB4Full );
	const CJoltObject *pLo = ( (uintptr_t)pObject0 < (uintptr_t)pObject1 ) ? pObject0 : pObject1;
	const CJoltObject *pHi = ( pLo == pObject0 ) ? pObject1 : pObject0;
	if ( bCache )
	{
		std::lock_guard<std::mutex> lock( g_ShouldCollideCacheMutex );
		auto it = g_ShouldCollideCache.find( key );
		if ( it != g_ShouldCollideCache.end() && it->second.pEnv == this && it->second.p0 == pLo && it->second.p1 == pHi )
			return it->second.result;
	}

	bool result;
	{
		std::lock_guard<std::mutex> lock( m_SolverMutex );
		if ( !m_pCollisionSolver )
			return true;
		result = m_pCollisionSolver->ShouldCollide( pObject0, pObject1, pObject0->GetGameData(), pObject1->GetGameData() ) != 0;
	}

	if ( bCache )
	{
		std::lock_guard<std::mutex> lock( g_ShouldCollideCacheMutex );
		g_ShouldCollideCache[ key ] = ShouldCollideEntry{ this, pLo, pHi, result };
	}
	return result;
}

void CJoltEnvironment::DisableCollisionPair( const CJoltObject *pObject0, const CJoltObject *pObject1 )
{
	Assert( !m_bInJoltUpdate );
	m_disabledPairs.insert( PairKey( pObject0, pObject1 ) );
	if ( pObject0 && pObject0->GetBody() ) GetBodyInterface().InvalidateContactCache( pObject0->GetBodyID() );
	if ( pObject1 && pObject1->GetBody() ) GetBodyInterface().InvalidateContactCache( pObject1->GetBodyID() );
}

void CJoltEnvironment::EnableCollisionPair( const CJoltObject *pObject0, const CJoltObject *pObject1 )
{
	Assert( !m_bInJoltUpdate );
	m_disabledPairs.erase( PairKey( pObject0, pObject1 ) );
	if ( pObject0 && pObject0->GetBody() ) GetBodyInterface().InvalidateContactCache( pObject0->GetBodyID() );
	if ( pObject1 && pObject1->GetBody() ) GetBodyInterface().InvalidateContactCache( pObject1->GetBodyID() );
}

bool CJoltEnvironment::IsCollisionPairDisabled( const CJoltObject *pObject0, const CJoltObject *pObject1 ) const
{
	if ( m_disabledPairs.empty() )
		return false;
	return m_disabledPairs.find( PairKey( pObject0, pObject1 ) ) != m_disabledPairs.end();
}

void CJoltEnvironment::OnObjectActivated( CJoltObject *pObject )
{
	if ( !pObject || pObject->IsMarkedForDelete() )
		return;

	pObject->NotifyWake();

	// only track objects that can move (the world never enters the list)
	if ( !pObject->IsStatic() && pObject->GetActiveIndex() < 0 )
	{
		const int index = m_activeObjects.AddToTail( pObject );
		pObject->SetActiveIndex( index );
	}

	if ( m_pObjectEvents )
		m_pObjectEvents->ObjectWake( pObject );
}

void CJoltEnvironment::OnObjectDeactivated( CJoltObject *pObject )
{
	if ( !pObject || pObject->IsMarkedForDelete() )
		return;

	pObject->NotifySleep();

	const int index = pObject->GetActiveIndex();
	if ( index >= 0 && index < m_activeObjects.Count() && m_activeObjects[index] == pObject )
	{
		m_activeObjects.FastRemove( index );
		if ( index < m_activeObjects.Count() )
			m_activeObjects[index]->SetActiveIndex( index );
	}
	pObject->SetActiveIndex( -1 );

	if ( m_pObjectEvents )
		m_pObjectEvents->ObjectSleep( pObject );
}

void CJoltEnvironment::NotifyConstraintDisabled( IPhysicsConstraint *pConstraint )
{
	if ( !pConstraint || !m_bEnableConstraintNotify || !m_pConstraintEvents )
		return;

	if ( g_pBreakCheckEnv == this )
	{
		// defer until the break-check loop is done (see PostStep)
		g_PendingBrokenConstraints.push_back( pConstraint );
		return;
	}
	m_pConstraintEvents->ConstraintBroken( pConstraint );
}

//=============================================================================
// Simulation
//=============================================================================

void CJoltEnvironment::Simulate( float deltaTime )
{
	VPROF( "CJoltEnvironment::Simulate" );

	if ( m_bInSimulation )
	{
		AssertMsg( 0, "CJoltEnvironment::Simulate called recursively" );
		return;
	}

	CleanupDeleteList();

	// Trap interrupts and clock changes; don't simulate less than .1 ms (IVP)
	if ( !( deltaTime <= 1.0f && deltaTime > 0.0001f ) )
		return;
	if ( deltaTime > 0.1f )
		deltaTime = 0.1f;

	// Wake/sleep changes made by game code since the last step (Wake(), new
	// bodies, ...). Dispatched only when a step really runs: IVP's Wake() only
	// queued the core (ensure_in_simulation -> wakeup vector) and revived it at
	// the next PSI, so objects woken while the simulation does not advance
	// (paused server, dedicated server without clients: frametime == 0 ->
	// Simulate(0)) never entered the active list or raised ObjectWake.
	// IsAsleep() follows the Jolt body, i.e. "pending wake" reads as awake,
	// like IVP's is_in_wakeup_vec check.
	m_activationListener.DispatchEvents();

	m_bInSimulation = true;

	const float step = m_flTimestep;
	const float epsilon = step * 1e-3f;
	const int maxSteps = (int)ceilf( 0.1f / step ) + 1;
	JPH::JobSystem *pJobSystem = JoltGetJobSystem();

	m_flAccumulator += deltaTime;

	int steps = 0;
	while ( m_flAccumulator + epsilon >= step && steps < maxSteps )
	{
		m_flAccumulator -= step;
		if ( m_flAccumulator < 0.0f )
			m_flAccumulator = 0.0f;

		// first step after load/reset: everything was inserted at once
		if ( steps == 0 && m_flSimTime <= 0.0f )
			m_physicsSystem.OptimizeBroadPhase();

		PreStep( step );

		ClearShouldCollideCache( this );	// game state may have changed in PreStep / last PostStep
		m_bInJoltUpdate = true;
		const JPH::EPhysicsUpdateError error = m_physicsSystem.Update( step, m_nCollisionSteps, m_pTempAllocator, pJobSystem );
		m_bInJoltUpdate = false;

		if ( error != JPH::EPhysicsUpdateError::None )
		{
			static bool s_bWarned = false;
			if ( !s_bWarned )
			{
				s_bWarned = true;
				Warning( "vphysics_jolt: PhysicsSystem::Update reported overflow (flags 0x%x): raise kJoltMaxBodyPairs / kJoltMaxContactConstraints\n", (unsigned int)error );
			}
		}

		m_flSimTime += step;
		PostStep( step );
		++steps;
	}

	if ( steps >= maxSteps )
		m_flAccumulator = 0.0f;	// spiral of death guard

	// Leave the simulation state BEFORE PostSimulationFrame: the game deletes
	// broken props from it (UpdateRemoveObjects asserts !PhysIsInCallback).
	// IVP raised it from EventPSI outside m_inSimulation as well.
	m_bInSimulation = false;

	if ( m_pCollisionEvents )
		m_pCollisionEvents->PostSimulationFrame();

	// If the queue is disabled it's only used during simulation: flush now.
	if ( !m_bQueueDeleteObject )
		CleanupDeleteList();
}

void CJoltEnvironment::PreStep( float dt )
{
	VPROF( "CJoltEnvironment::PreStep" );

	// implicit velocity bookkeeping
	for ( int i = 0; i < m_activeObjects.Count(); ++i )
		m_activeObjects[i]->StorePreviousTransform();

	// Motion controllers call game code (IMotionEvent::Simulate) which may
	// create/destroy controllers or objects: iterate a snapshot, re-validate.
	if ( m_motionControllers.Count() )
	{
		static thread_local std::vector<CJoltMotionController *> s_controllers;
		s_controllers.assign( m_motionControllers.Base(), m_motionControllers.Base() + m_motionControllers.Count() );
		static const IPhysicsMotionController::priority_t kOrder[] =
		{
			IPhysicsMotionController::HIGH_PRIORITY,
			IPhysicsMotionController::MEDIUM_PRIORITY,
			IPhysicsMotionController::LOW_PRIORITY,
		};
		for ( IPhysicsMotionController::priority_t priority : kOrder )
		{
			for ( CJoltMotionController *pController : s_controllers )
			{
				if ( m_motionControllers.Find( pController ) < 0 )
					continue;
				if ( pController->GetPriority() == priority )
					pController->Simulate( dt );
			}
		}
		s_controllers.clear();
	}

	// Shadow controllers (only those with an object), before player controllers.
	for ( int i = 0; i < m_shadowControllers.Count(); ++i )
	{
		CJoltShadowController *pShadow = m_shadowControllers[i];
		CJoltObject *pObject = pShadow->GetObject();
		if ( pObject && !pObject->IsMarkedForDelete() )
			pShadow->Simulate( dt );
	}

	for ( int i = 0; i < m_playerControllers.Count(); ++i )
		m_playerControllers[i]->Simulate( dt );

	for ( int i = 0; i < m_springs.Count(); ++i )
		m_springs[i]->Simulate( dt );

	for ( int i = 0; i < m_fluids.Count(); ++i )
		m_fluids[i]->Simulate( dt );

	ApplyAirDrag( dt );

	for ( int i = 0; i < m_vehicles.Count(); ++i )
		m_vehicles[i]->PreStep( dt );

	ClampVelocities();
}

void CJoltEnvironment::PostStep( float dt )
{
	VPROF( "CJoltEnvironment::PostStep" );

	// wheel proxies / operating params first so game code sees current state
	for ( int i = 0; i < m_vehicles.Count(); ++i )
		m_vehicles[i]->PostStep( dt );

	m_contactListener.DispatchEvents( dt );
	m_activationListener.DispatchEvents();

	// constraint breaking
	if ( m_constraints.Count() )
	{
		static thread_local std::vector<CJoltConstraint *> s_constraints;
		s_constraints.assign( m_constraints.Base(), m_constraints.Base() + m_constraints.Count() );

		CJoltEnvironment *pOldBreakEnv = g_pBreakCheckEnv;
		g_pBreakCheckEnv = this;
		const size_t pendingStart = g_PendingBrokenConstraints.size();
		for ( CJoltConstraint *pConstraint : s_constraints )
		{
			// CheckBreak fires ConstraintBroken itself; the handler may destroy
			// other constraints of the snapshot, so re-validate each one.
			if ( m_constraints.Find( pConstraint ) < 0 )
				continue;
			if ( pConstraint->IsActive() )
				pConstraint->CheckBreak( dt );
		}
		g_pBreakCheckEnv = pOldBreakEnv;
		s_constraints.clear();

		if ( g_PendingBrokenConstraints.size() > pendingStart )
		{
			std::vector<IPhysicsConstraint *> broken( g_PendingBrokenConstraints.begin() + pendingStart, g_PendingBrokenConstraints.end() );
			g_PendingBrokenConstraints.resize( pendingStart );
			for ( IPhysicsConstraint *pConstraint : broken )
			{
				// the game may have destroyed it from an earlier callback
				if ( m_constraints.Find( static_cast<CJoltConstraint *>( pConstraint ) ) < 0 )
					continue;
				if ( m_bEnableConstraintNotify && m_pConstraintEvents )
					m_pConstraintEvents->ConstraintBroken( pConstraint );
			}
		}
	}

	m_stats.impactCounter = m_stats.collisionPairsCreated;
	m_stats.impactSysNum = m_activeObjects.Count();
}

void CJoltEnvironment::ApplyAirDrag( float dt )
{
	if ( m_flAirDensity <= 0.0f )
		return;
	for ( int i = 0; i < m_activeObjects.Count(); ++i )
	{
		CJoltObject *pObject = m_activeObjects[i];
		if ( pObject->IsDragEnabled() && pObject->IsMoveable() )
			pObject->ApplyDrag( dt );
	}
}

void CJoltEnvironment::ClampVelocities()
{
	const float maxSpeed = m_performanceParams.maxVelocity;
	const float maxAngular = m_performanceParams.maxAngularVelocity;
	if ( maxSpeed <= 0.0f && maxAngular <= 0.0f )
		return;
	for ( int i = 0; i < m_activeObjects.Count(); ++i )
	{
		CJoltObject *pObject = m_activeObjects[i];
		// IVP did not clamp shadow-controlled objects (max_velocity_exceeded)
		if ( pObject->IsControlledByGame() || !pObject->IsMoveable() )
			continue;
		pObject->ClampVelocity( maxSpeed, maxAngular );
	}
}

bool CJoltEnvironment::IsInSimulation() const
{
	return m_bInSimulation;
}

float CJoltEnvironment::GetSimulationTimestep() const
{
	return m_flTimestep;
}

void CJoltEnvironment::SetSimulationTimestep( float timestep )
{
	m_flTimestep = Clamp( timestep, 0.001f, 0.1f );
}

float CJoltEnvironment::GetSimulationTime() const
{
	// Continuous clock (simulated steps + the not yet simulated remainder),
	// like IVP's get_current_time(). Client PhysGetSyncCreateTime compares
	// GetSimulationTime() + frametime against GetNextFrameTime() (the next
	// step boundary), which only works if this is not step-quantized.
	return m_flSimTime + m_flAccumulator;
}

void CJoltEnvironment::ResetSimulationClock()
{
	m_flSimTime = 0.0f;
	m_flAccumulator = 0.0f;
}

float CJoltEnvironment::GetNextFrameTime( void ) const
{
	// time at which the next fixed step completes (IVP get_next_PSI_time);
	// always > GetSimulationTime() because the accumulator stays < one step
	return m_flSimTime + m_flTimestep;
}

//=============================================================================
// Queries
//=============================================================================

void CJoltEnvironment::TraceRay( const Ray_t &ray, unsigned int fMask, IPhysicsTraceFilter *pTraceFilter, trace_t *pTrace )
{
	if ( !pTrace )
		return;
	JoltFillTraceMiss( ray, pTrace );

	const PhysicsTraceType_t type = pTraceFilter ? pTraceFilter->GetTraceType() : VPHYSICS_TRACE_EVERYTHING;
	CJoltTraceBroadPhaseFilter bpFilter( type );
	CJoltTraceLayerFilter layerFilter( type );
	CJoltTraceBodyFilter bodyFilter( pTraceFilter, fMask );

	const JPH::NarrowPhaseQuery &query = m_physicsSystem.GetNarrowPhaseQueryNoLock();
	const JPH::BodyLockInterfaceNoLock &lockInterface = m_physicsSystem.GetBodyLockInterfaceNoLock();

	const Vector start = ray.m_Start;
	const JPH::Vec3 direction = SourceToJoltPosition( ray.m_Delta );

	if ( ray.m_IsRay || ray.m_Extents.LengthSqr() <= 1e-6f )
	{
		JPH::RRayCast jray( SourceToJoltRPosition( start ), direction );
		JPH::RayCastSettings settings;
		settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
		settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
		settings.mTreatConvexAsSolid = true;
		JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
		query.CastRay( jray, settings, collector, bpFilter, layerFilter, bodyFilter );
		if ( !collector.HadHit() )
			return;

		const JPH::RayCastResult &hit = collector.mHit;
		const JPH::Body *pBody = lockInterface.TryGetBody( hit.mBodyID );
		if ( !pBody )
			return;
		const JPH::RVec3 point = jray.GetPointOnRay( hit.mFraction );
		const JPH::Vec3 normal = pBody->GetWorldSpaceSurfaceNormal( hit.mSubShapeID2, point );
		CJoltObject *pObject = JoltObjectFromBody( *pBody );
		int surface = JoltGetSurfaceIndex( pBody->GetShape()->GetMaterial( hit.mSubShapeID2 ) );
		if ( surface < 0 && pObject )
			surface = pObject->GetMaterialIndexInternal();
		FillTraceHit( ray, hit.mFraction, JoltToSourceDirection( normal ), pObject, surface, hit.mFraction <= 0.0f, pTrace );
		return;
	}

	// swept box (axis aligned, Ray_t extents)
	JPH::Vec3 halfExtent = SourceToJoltPosition( ray.m_Extents );
	halfExtent = JPH::Vec3::sMax( halfExtent, JPH::Vec3::sReplicate( 0.001f ) );
	JPH::BoxShapeSettings boxSettings( halfExtent, 0.0f );
	JPH::ShapeSettings::ShapeResult boxResult = boxSettings.Create();
	if ( !boxResult.IsValid() )
		return;
	JPH::RefConst<JPH::Shape> box = boxResult.Get();

	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform( box, JPH::Vec3::sOne(), JPH::RMat44::sTranslation( SourceToJoltRPosition( start ) ), direction );
	JPH::ShapeCastSettings settings;
	settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
	settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
	settings.mReturnDeepestPoint = true;
	JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
	query.CastShape( cast, settings, JPH::RVec3::sZero(), collector, bpFilter, layerFilter, bodyFilter );
	if ( !collector.HadHit() )
		return;

	const JPH::ShapeCastResult &hit = collector.mHit;
	const JPH::Body *pBody = lockInterface.TryGetBody( hit.mBodyID2 );
	if ( !pBody )
		return;
	JPH::Vec3 normal = -hit.mPenetrationAxis;
	if ( normal.LengthSq() > 1e-12f )
		normal = normal.Normalized();
	else
		normal = -direction.NormalizedOr( JPH::Vec3::sAxisZ() );
	CJoltObject *pObject = JoltObjectFromBody( *pBody );
	int surface = JoltGetSurfaceIndex( pBody->GetShape()->GetMaterial( hit.mSubShapeID2 ) );
	if ( surface < 0 && pObject )
		surface = pObject->GetMaterialIndexInternal();
	const bool bStartSolid = hit.mFraction <= 0.0f && hit.mPenetrationDepth > kCollisionSweepEpsilonInches * kInchesToMeters;
	FillTraceHit( ray, hit.mFraction, JoltToSourceDirection( normal ), pObject, surface, bStartSolid, pTrace );
}

void CJoltEnvironment::SweepCollideable( const CPhysCollide *pCollide, const Vector &vecAbsStart, const Vector &vecAbsEnd,
	const QAngle &vecAngles, unsigned int fMask, IPhysicsTraceFilter *pTraceFilter, trace_t *pTrace )
{
	if ( !pTrace )
		return;

	Ray_t ray;
	ray.Init( vecAbsStart, vecAbsEnd );
	JoltFillTraceMiss( ray, pTrace );
	if ( !pCollide || !pCollide->GetShape() )
		return;

	const PhysicsTraceType_t type = pTraceFilter ? pTraceFilter->GetTraceType() : VPHYSICS_TRACE_EVERYTHING;
	CJoltTraceBroadPhaseFilter bpFilter( type );
	CJoltTraceLayerFilter layerFilter( type );
	CJoltTraceBodyFilter bodyFilter( pTraceFilter, fMask );

	const JPH::Vec3 direction = SourceToJoltPosition( vecAbsEnd - vecAbsStart );
	const JPH::RMat44 transform = JPH::RMat44::sRotationTranslation( SourceToJoltRotation( vecAngles ), SourceToJoltRPosition( vecAbsStart ) );
	JPH::RShapeCast cast = JPH::RShapeCast::sFromWorldTransform( pCollide->GetShape(), JPH::Vec3::sOne(), transform, direction );

	JPH::ShapeCastSettings settings;
	settings.mBackFaceModeTriangles = JPH::EBackFaceMode::IgnoreBackFaces;
	settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
	settings.mReturnDeepestPoint = true;
	JPH::ClosestHitCollisionCollector<JPH::CastShapeCollector> collector;
	m_physicsSystem.GetNarrowPhaseQueryNoLock().CastShape( cast, settings, JPH::RVec3::sZero(), collector, bpFilter, layerFilter, bodyFilter );
	if ( !collector.HadHit() )
		return;

	const JPH::ShapeCastResult &hit = collector.mHit;
	const JPH::Body *pBody = m_physicsSystem.GetBodyLockInterfaceNoLock().TryGetBody( hit.mBodyID2 );
	if ( !pBody )
		return;
	JPH::Vec3 normal = -hit.mPenetrationAxis;
	if ( normal.LengthSq() > 1e-12f )
		normal = normal.Normalized();
	else
		normal = -direction.NormalizedOr( JPH::Vec3::sAxisZ() );
	CJoltObject *pObject = JoltObjectFromBody( *pBody );
	int surface = JoltGetSurfaceIndex( pBody->GetShape()->GetMaterial( hit.mSubShapeID2 ) );
	if ( surface < 0 && pObject )
		surface = pObject->GetMaterialIndexInternal();
	const bool bStartSolid = hit.mFraction <= 0.0f && hit.mPenetrationDepth > kCollisionSweepEpsilonInches * kInchesToMeters;
	FillTraceHit( ray, hit.mFraction, JoltToSourceDirection( normal ), pObject, surface, bStartSolid, pTrace );
}

//=============================================================================
// Performance / stats / debug
//=============================================================================

void CJoltEnvironment::GetPerformanceSettings( physics_performanceparams_t *pOutput ) const
{
	if ( pOutput )
		*pOutput = m_performanceParams;
}

void CJoltEnvironment::SetPerformanceSettings( const physics_performanceparams_t *pSettings )
{
	if ( !pSettings )
		return;
	if ( pSettings != &m_performanceParams )
		m_performanceParams = *pSettings;
	m_performanceParams.minFrictionMass = Clamp( m_performanceParams.minFrictionMass, 1.0f, VPHYSICS_MAX_MASS );
	m_performanceParams.maxFrictionMass = Clamp( m_performanceParams.maxFrictionMass, 1.0f, VPHYSICS_MAX_MASS );
	// maxCollisionsPerObjectPerTimestep / maxCollisionChecksPerTimestep /
	// lookAhead* have no Jolt equivalent (continuous detection is per body,
	// solver work is bounded by kJoltMaxBodyPairs); they are stored and reported.
}

void CJoltEnvironment::ReadStats( physics_stats_t *pOutput )
{
	if ( !pOutput )
		return;
	*pOutput = m_stats;
	pOutput->impactSysNum = m_activeObjects.Count();
	pOutput->collisionPairsTotal = m_stats.collisionPairsTotal;
}

void CJoltEnvironment::ClearStats()
{
	memset( &m_stats, 0, sizeof( m_stats ) );
}

void CJoltEnvironment::DebugCheckContacts( void )
{
	if ( !m_pCollisionSolver )
		return;
	CUtlVector<JoltContactPoint_t *> contacts;
	for ( int i = 0; i < m_activeObjects.Count(); ++i )
	{
		CJoltObject *pObject = m_activeObjects[i];
		m_contactListener.GetContactsForObject( pObject, contacts );
		for ( int j = 0; j < contacts.Count(); ++j )
		{
			CJoltObject *p0 = contacts[j]->pObject0;
			CJoltObject *p1 = contacts[j]->pObject1;
			if ( !p0 || !p1 || p0 != pObject )	// report each pair once
				continue;
			if ( !m_pCollisionSolver->ShouldCollide( p0, p1, p0->GetGameData(), p1->GetGameData() ) )
			{
				Msg( "Changed collision rules for %s vs. %s without calling recheck!\n", p0->GetName(), p1->GetName() );
			}
		}
	}
}
