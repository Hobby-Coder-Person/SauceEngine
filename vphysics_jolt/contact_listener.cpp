//=============================================================================
// vphysics_jolt - contact / activation listeners.
//
//   Jolt calls CJoltContactListener / CJoltActivationListener on WORKER
//   threads during PhysicsSystem::Update. Those callbacks only:
//     * filter body pairs (OnContactValidate -> disabled pairs, game
//       IPhysicsCollisionSolver::ShouldCollide under m_SolverMutex),
//     * set friction / restitution from the surfaceprops of both sides,
//     * record raw events (plus the pre-solve body velocities) under a mutex.
//   Everything that reaches game code happens later, on the main thread, in
//   DispatchEvents() (called from CJoltEnvironment::PostStep):
//     * per sub-shape contact cache (friction snapshots, GetContactPoint),
//     * PreCollision/PostCollision (matched pairs, IVP vcollisionevent_t
//       semantics; the bodies temporarily carry their pre-solve velocities
//       during PreCollision so the game sees a real velocity change),
//     * StartTouch/EndTouch per OBJECT pair (reference counted over the
//       sub-shape contacts, like an IVP friction system per object pair),
//     * trigger / fluid enter + leave (sensor contacts, reference counted),
//     * Friction (scrape) events for persistent sliding contacts,
//     * ObjectWake / ObjectSleep.
//=============================================================================

#include "jolt_internal.h"

namespace
{
	// A brand-new contact raises collision events if it approaches faster than
	// this (or if it is the first contact between the two objects).
	constexpr float kMinImpactSpeed			= 0.05f;	// m/s (~2 in/s)
	// A persisting contact raises a new impact when the pair goes from
	// resting/separating to approaching (see DispatchEvents), or when it is
	// hit again this hard regardless of the previous step.
	constexpr float kReimpactSpeed			= 0.3f;		// m/s (~12 in/s)
	constexpr float kReimpactMinInterval	= 0.03f;	// s (~2 steps)
	// IVP only reported scrapes above this (energy per unit mass per second, SI).
	constexpr float kFrictionEnergyMin		= 0.05f;

	//-------------------------------------------------------------------------
	// Object pair key (order independent)
	//-------------------------------------------------------------------------
	struct ObjectPair
	{
		CJoltObject *p0;
		CJoltObject *p1;
		bool operator==( const ObjectPair &o ) const { return p0 == o.p0 && p1 == o.p1; }
	};

	inline ObjectPair MakeObjectPair( CJoltObject *a, CJoltObject *b )
	{
		return ( a < b ) ? ObjectPair{ a, b } : ObjectPair{ b, a };
	}

	struct ObjectPairHasher
	{
		size_t operator()( const ObjectPair &p ) const
		{
			const JPH::uint64 a = (JPH::uint64)(uintptr_t)p.p0;
			const JPH::uint64 b = (JPH::uint64)(uintptr_t)p.p1;
			return (size_t)( ( a * 0x9E3779B97F4A7C15ull ) ^ ( b + 0x7F4A7C159E3779B9ull + ( a << 6 ) + ( a >> 2 ) ) );
		}
	};

	struct SubShapePairHasher
	{
		size_t operator()( const JPH::SubShapeIDPair &p ) const { return (size_t)p.GetHash(); }
	};

	struct PairState
	{
		int		contactCount	= 0;		// solid sub-shape contacts in the cache
		int		sensorCount		= 0;		// sensor (trigger/fluid) sub-shape overlaps
		float	lastImpactTime	= -1000.0f;	// simulation time of the last collision event
		// max approach speed over the pair's contacts, this and the previous step
		float	stepTime		= -1000.0f;
		float	stepApproach	= 0.0f;
		float	prevApproach	= 0.0f;
	};

	// Pre-solve velocities of both bodies of a contact event (world, Jolt units).
	struct VelocitySnapshot
	{
		JPH::Vec3 linear[2];
		JPH::Vec3 angular[2];
	};

	// Per-listener state that does not live in the shared header.
	struct ListenerExtra
	{
		std::vector<VelocitySnapshot>	eventVelocities;	// parallel to m_events (guarded by m_eventMutex)
		std::unordered_map<ObjectPair, PairState, ObjectPairHasher>					pairs;		// main thread
		std::unordered_map<JPH::SubShapeIDPair, ObjectPair, SubShapePairHasher>	sensors;	// main thread

		// scratch buffers (main thread), reused between steps
		std::vector<JoltContactEvent_t>	dispatchEvents;
		std::vector<VelocitySnapshot>	dispatchVelocities;
	};

	std::mutex											g_ExtraMutex;
	std::unordered_map<const void *, ListenerExtra *>	g_ListenerExtras;

	ListenerExtra &GetListenerExtra( const void *pListener )
	{
		std::lock_guard<std::mutex> lock( g_ExtraMutex );
		ListenerExtra *&pExtra = g_ListenerExtras[ pListener ];
		if ( !pExtra )
			pExtra = new ListenerExtra;
		return *pExtra;
	}

	void FreeListenerExtra( const void *pListener )
	{
		std::lock_guard<std::mutex> lock( g_ExtraMutex );
		auto it = g_ListenerExtras.find( pListener );
		if ( it != g_ListenerExtras.end() )
		{
			delete it->second;
			g_ListenerExtras.erase( it );
		}
	}

	//-------------------------------------------------------------------------
	// Helpers
	//-------------------------------------------------------------------------

	// Surfaceprop of one side of a contact: per sub-shape (world triangles /
	// per-ledge .phy materials) if present, else the object's material.
	int SurfaceIndexForSubShape( const JPH::Body &body, const JPH::SubShapeID &subShape, const CJoltObject *pObject )
	{
		int index = JoltGetSurfaceIndex( body.GetShape()->GetMaterial( subShape ) );
		if ( index < 0 )
			index = pObject ? pObject->GetMaterialIndexInternal() : 0;
		return index;
	}

	inline bool IsLive( const CJoltObject *pObject )
	{
		return pObject && !pObject->IsMarkedForDelete();
	}

	// Rough normal impulse of a contact over the last step (kg*in/s): the
	// approach momentum plus the share of weight pressing along the normal.
	// (Jolt does not expose the solver lambdas to the listener without
	// OnContactSolved, which the shared header does not use.)
	float EstimateNormalImpulse( const CJoltObject *p0, const CJoltObject *p1, JPH::Vec3Arg normal, float approachSpeed, float dt, JPH::Vec3Arg gravity )
	{
		const float m0 = p0->IsMoveable() ? p0->GetMass() : 0.0f;
		const float m1 = p1->IsMoveable() ? p1->GetMass() : 0.0f;
		if ( m0 <= 0.0f && m1 <= 0.0f )
			return 0.0f;

		float mEff;
		if ( m0 > 0.0f && m1 > 0.0f )
			mEff = ( m0 * m1 ) / ( m0 + m1 );
		else
			mEff = ( m0 > 0.0f ) ? m0 : m1;

		const float gn = gravity.Dot( normal );	// normal points 0 -> 1
		float support = 0.0f;
		if ( m1 > 0.0f && gn < 0.0f ) support += m1 * -gn;	// object 1 rests on object 0
		if ( m0 > 0.0f && gn > 0.0f ) support += m0 * gn;	// object 0 rests on object 1

		const float impulse = mEff * JPH::max( approachSpeed, 0.0f ) + support * dt;	// kg*m/s
		return impulse * kMetersToInches;
	}

	//-------------------------------------------------------------------------
	// Pre-solve velocity swap for PreCollision
	//-------------------------------------------------------------------------
	struct SwappedVelocity
	{
		JPH::Body	*pBody = nullptr;
		JPH::Vec3	postLinear;
		JPH::Vec3	postAngular;
	};

	void SwapInVelocity( CJoltObject *pObject, JPH::Vec3Arg linear, JPH::Vec3Arg angular, SwappedVelocity &out )
	{
		out.pBody = nullptr;
		if ( !IsLive( pObject ) )
			return;
		JPH::Body *pBody = pObject->GetBody();
		if ( !pBody || !pBody->IsDynamic() )
			return;
		out.pBody = pBody;
		out.postLinear = pBody->GetLinearVelocity();
		out.postAngular = pBody->GetAngularVelocity();
		pBody->SetLinearVelocity( linear );
		pBody->SetAngularVelocity( angular );
	}

	void RestoreVelocity( CJoltObject *pObject, const SwappedVelocity &swapped )
	{
		// The game may have destroyed the object inside PreCollision; its body is gone then.
		if ( !swapped.pBody || !IsLive( pObject ) || pObject->GetBody() != swapped.pBody )
			return;
		swapped.pBody->SetLinearVelocity( swapped.postLinear );
		swapped.pBody->SetAngularVelocity( swapped.postAngular );
	}

	//-------------------------------------------------------------------------
	// Game event helpers (main thread)
	//-------------------------------------------------------------------------
	struct ImpactData
	{
		CJoltObject	*pObjects[2];
		int			surfaceProps[2];
		Vector		point;			// inches
		Vector		normal;			// toward object 1
		Vector		relVelocity;	// in/s, object 1 relative to object 0
		float		approachSpeed;	// in/s
		float		deltaTime;		// since the last impact of this pair
		VelocitySnapshot preVelocity;
		bool		bHasPreVelocity;
	};

	void FireCollision( CJoltEnvironment *pEnv, const ImpactData &impact )
	{
		IPhysicsCollisionEvent *pHandler = pEnv->GetCollisionEventHandler();
		if ( !pHandler )
			return;

		CJoltObject *p0 = impact.pObjects[0];
		CJoltObject *p1 = impact.pObjects[1];
		if ( !IsLive( p0 ) || !IsLive( p1 ) )
			return;

		const unsigned int flags0 = p0->CallbackFlags();
		const unsigned int flags1 = p1->CallbackFlags();

		bool isCollision = ( flags0 & flags1 & CALLBACK_GLOBAL_COLLISION ) != 0;
		// only shadow collisions if exactly one of them is a shadow (IVP rule)
		const bool isShadowCollision = ( ( flags0 ^ flags1 ) & CALLBACK_SHADOW_COLLISION ) != 0;

		// collisions with unmoveable objects only if the other one asks for them
		if ( !p0->IsMoveable() && !( flags1 & CALLBACK_GLOBAL_COLLIDE_STATIC ) )
			isCollision = false;
		if ( !p1->IsMoveable() && !( flags0 & CALLBACK_GLOBAL_COLLIDE_STATIC ) )
			isCollision = false;

		if ( !isCollision && !isShadowCollision )
			return;

		CJoltCollisionData data;
		data.m_surfaceNormal = impact.normal;
		data.m_contactPoint = impact.point;
		data.m_contactSpeed = impact.relVelocity;

		vcollisionevent_t event;
		event.pObjects[0] = p0;
		event.pObjects[1] = p1;
		event.surfaceProps[0] = impact.surfaceProps[0];
		event.surfaceProps[1] = impact.surfaceProps[1];
		event.isCollision = isCollision;
		event.isShadowCollision = isShadowCollision;
		event.deltaCollisionTime = impact.deltaTime;
		event.collisionSpeed = 0.0f;
		event.pInternalData = &data;

		// During PreCollision the bodies carry their pre-solve velocities (IVP
		// called it before the impulse was applied); the game stores them and
		// compares against the post-solve velocities in PostCollision.
		SwappedVelocity swapped[2];
		if ( impact.bHasPreVelocity )
		{
			SwapInVelocity( p0, impact.preVelocity.linear[0], impact.preVelocity.angular[0], swapped[0] );
			SwapInVelocity( p1, impact.preVelocity.linear[1], impact.preVelocity.angular[1], swapped[1] );
		}

		pHandler->PreCollision( &event );

		RestoreVelocity( p0, swapped[0] );
		RestoreVelocity( p1, swapped[1] );

		// PreCollision / PostCollision always come in matched pairs.
		event.collisionSpeed = impact.approachSpeed;
		event.pInternalData = &data;
		pHandler->PostCollision( &event );
	}

	void UpdateTouchedDynamic( CJoltObject *p0, CJoltObject *p1 )
	{
		if ( !p0->IsStatic() || !p1->IsStatic() )
		{
			if ( !p0->HasTouchedDynamic() && p1->IsMoveable() )
				p0->SetTouchedDynamic();
			if ( !p1->HasTouchedDynamic() && p0->IsMoveable() )
				p1->SetTouchedDynamic();
		}
	}

	bool ShouldCallTouch( const CJoltObject *p0, const CJoltObject *p1 )
	{
		const unsigned int allFlags = p0->CallbackFlags() | p1->CallbackFlags();
		if ( !( allFlags & CALLBACK_GLOBAL_TOUCH ) )
			return false;
		if ( ( p0->IsStatic() || p1->IsStatic() ) && !( allFlags & CALLBACK_GLOBAL_TOUCH_STATIC ) )
			return false;
		return true;
	}

	void FireTouch( CJoltEnvironment *pEnv, bool bStart, CJoltObject *p0, CJoltObject *p1, const Vector &point, const Vector &normal, const Vector &speed )
	{
		if ( !IsLive( p0 ) || !IsLive( p1 ) )
			return;
		if ( bStart )
			UpdateTouchedDynamic( p0, p1 );

		IPhysicsCollisionEvent *pHandler = pEnv->GetCollisionEventHandler();
		if ( !pHandler || !ShouldCallTouch( p0, p1 ) )
			return;

		CJoltCollisionData data;
		data.m_surfaceNormal = normal;
		data.m_contactPoint = point;
		data.m_contactSpeed = speed;
		if ( bStart )
			pHandler->StartTouch( p0, p1, &data );
		else
			pHandler->EndTouch( p0, p1, &data );
	}

	void FireSensor( CJoltEnvironment *pEnv, bool bEnter, CJoltObject *pA, CJoltObject *pB )
	{
		if ( !IsLive( pA ) || !IsLive( pB ) )
			return;

		CJoltObject *pTrigger = pA->IsTrigger() ? pA : pB;
		CJoltObject *pOther = ( pTrigger == pA ) ? pB : pA;
		if ( !pTrigger->IsTrigger() || pOther->IsTrigger() )
			return;		// trigger vs trigger: nothing (IVP phantoms never saw each other)

		CJoltFluidController *pFluid = pTrigger->GetFluidController();
		if ( !pFluid )
			pFluid = pEnv->FindFluidController( pTrigger );

		IPhysicsCollisionEvent *pHandler = pEnv->GetCollisionEventHandler();
		if ( pFluid )
		{
			if ( bEnter )
				pFluid->OnObjectEnter( pOther );
			else
				pFluid->OnObjectLeave( pOther );

			if ( pHandler && IsLive( pOther ) && ( pOther->CallbackFlags() & CALLBACK_FLUID_TOUCH ) )
			{
				if ( bEnter )
					pHandler->FluidStartTouch( pOther, pFluid );
				else
					pHandler->FluidEndTouch( pOther, pFluid );
			}
		}
		else if ( pHandler )
		{
			if ( bEnter )
				pHandler->ObjectEnterTrigger( pTrigger, pOther );
			else
				pHandler->ObjectLeaveTrigger( pTrigger, pOther );
		}
	}

	// Manifold -> event fields (point = average of the contact points).
	void FillEventFromManifold( JoltContactEvent_t &ev, const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, bool bSensor )
	{
		ev.pair = JPH::SubShapeIDPair( inBody1.GetID(), inManifold.mSubShapeID1, inBody2.GetID(), inManifold.mSubShapeID2 );

		const JPH::uint numPoints = inManifold.mRelativeContactPointsOn1.size();
		JPH::Vec3 sum = JPH::Vec3::sZero();
		if ( numPoints > 0 )
		{
			for ( JPH::uint i = 0; i < numPoints; ++i )
			{
				const JPH::uint j = JPH::min( i, (JPH::uint)inManifold.mRelativeContactPointsOn2.size() - 1 );
				sum += 0.5f * ( inManifold.mRelativeContactPointsOn1[i] + inManifold.mRelativeContactPointsOn2[j] );
			}
			sum /= (float)numPoints;
		}
		const JPH::RVec3 point = inManifold.mBaseOffset + sum;

		ev.point = JPH::Vec3( point );
		ev.normal = inManifold.mWorldSpaceNormal;
		ev.relVelocity = inBody2.GetPointVelocity( point ) - inBody1.GetPointVelocity( point );
		ev.penetration = inManifold.mPenetrationDepth;
		ev.bSensor = bSensor;
	}
} // namespace

//=============================================================================
// CJoltContactListener - worker thread side
//=============================================================================

JPH::ValidateResult CJoltContactListener::OnContactValidate( const JPH::Body &inBody1, const JPH::Body &inBody2, JPH::RVec3Arg inBaseOffset, const JPH::CollideShapeResult &inCollisionResult )
{
	(void)inBaseOffset;
	(void)inCollisionResult;

	CJoltObject *p0 = JoltObjectFromBody( inBody1 );
	CJoltObject *p1 = JoltObjectFromBody( inBody2 );
	if ( !p0 || !p1 )
		return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;	// internal helper body

	// a. objects being deleted never collide (covers the IVP
	//    ENABLING_COLLISION vs MARKED_FOR_DELETE rule as well)
	if ( ( p0->CallbackFlags() | p1->CallbackFlags() ) & CALLBACK_MARKED_FOR_DELETE )
		return JPH::ValidateResult::RejectAllContactsForThisBodyPair;

	// b. per-pair disables (constraints without collision, ...)
	if ( m_pEnv->IsCollisionPairDisabled( p0, p1 ) )
		return JPH::ValidateResult::RejectAllContactsForThisBodyPair;

	// c. game filter (serialized under the solver mutex)
	if ( !m_pEnv->ShouldCollide( p0, p1 ) )
		return JPH::ValidateResult::RejectAllContactsForThisBodyPair;

	return JPH::ValidateResult::AcceptAllContactsForThisBodyPair;
}

void CJoltContactListener::ApplyMaterialSettings( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings )
{
	const CJoltObject *p0 = JoltObjectFromBody( inBody1 );
	const CJoltObject *p1 = JoltObjectFromBody( inBody2 );
	if ( !p0 || !p1 )
		return;

	const int surface0 = SurfaceIndexForSubShape( inBody1, inManifold.mSubShapeID1, p0 );
	const int surface1 = SurfaceIndexForSubShape( inBody2, inManifold.mSubShapeID2, p1 );

	ioSettings.mCombinedFriction = g_JoltSurfaceProps.GetCombinedFriction( surface0, surface1 );
	ioSettings.mCombinedRestitution = g_JoltSurfaceProps.GetCombinedElasticity( surface0, surface1 );

	// Vehicle wheels only grip ground-like surfaces (IVP override).
	if ( ( p0->CallbackFlags() | p1->CallbackFlags() ) & CALLBACK_IS_VEHICLE_WHEEL )
	{
		float friction;
		const Vector normal = JoltToSourceDirection( inManifold.mWorldSpaceNormal );
		if ( JoltShouldOverrideWheelContactFriction( &friction, p0, p1, normal ) )
			ioSettings.mCombinedFriction = friction;
	}
}

void CJoltContactListener::OnContactAdded( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings )
{
	const CJoltObject *p0 = JoltObjectFromBody( inBody1 );
	const CJoltObject *p1 = JoltObjectFromBody( inBody2 );
	if ( !p0 || !p1 )
		return;

	if ( !ioSettings.mIsSensor )
		ApplyMaterialSettings( inBody1, inBody2, inManifold, ioSettings );

	JoltContactEvent_t ev;
	ev.type = JoltContactEvent_t::CONTACT_ADDED;
	FillEventFromManifold( ev, inBody1, inBody2, inManifold, ioSettings.mIsSensor );

	VelocitySnapshot vel;
	vel.linear[0] = inBody1.GetLinearVelocity();
	vel.angular[0] = inBody1.GetAngularVelocity();
	vel.linear[1] = inBody2.GetLinearVelocity();
	vel.angular[1] = inBody2.GetAngularVelocity();

	ListenerExtra &extra = GetListenerExtra( this );
	std::lock_guard<std::mutex> lock( m_eventMutex );
	m_events.push_back( ev );
	extra.eventVelocities.push_back( vel );
}

void CJoltContactListener::OnContactPersisted( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings )
{
	const CJoltObject *p0 = JoltObjectFromBody( inBody1 );
	const CJoltObject *p1 = JoltObjectFromBody( inBody2 );
	if ( !p0 || !p1 )
		return;

	// Sensor overlaps are tracked by added/removed only.
	if ( ioSettings.mIsSensor )
		return;

	ApplyMaterialSettings( inBody1, inBody2, inManifold, ioSettings );

	JoltContactEvent_t ev;
	ev.type = JoltContactEvent_t::CONTACT_PERSISTED;
	FillEventFromManifold( ev, inBody1, inBody2, inManifold, false );

	VelocitySnapshot vel;
	vel.linear[0] = inBody1.GetLinearVelocity();
	vel.angular[0] = inBody1.GetAngularVelocity();
	vel.linear[1] = inBody2.GetLinearVelocity();
	vel.angular[1] = inBody2.GetAngularVelocity();

	ListenerExtra &extra = GetListenerExtra( this );
	std::lock_guard<std::mutex> lock( m_eventMutex );
	m_events.push_back( ev );
	extra.eventVelocities.push_back( vel );
}

void CJoltContactListener::OnContactRemoved( const JPH::SubShapeIDPair &inSubShapePair )
{
	JoltContactEvent_t ev;
	ev.type = JoltContactEvent_t::CONTACT_REMOVED;
	ev.pair = inSubShapePair;
	ev.point = JPH::Vec3::sZero();
	ev.normal = JPH::Vec3::sZero();
	ev.relVelocity = JPH::Vec3::sZero();
	ev.penetration = 0.0f;
	ev.bSensor = false;

	VelocitySnapshot vel;
	vel.linear[0] = vel.linear[1] = vel.angular[0] = vel.angular[1] = JPH::Vec3::sZero();

	ListenerExtra &extra = GetListenerExtra( this );
	std::lock_guard<std::mutex> lock( m_eventMutex );
	m_events.push_back( ev );
	extra.eventVelocities.push_back( vel );
}

//=============================================================================
// CJoltContactListener - main thread side
//=============================================================================

void CJoltContactListener::DispatchEvents( float dt )
{
	VPROF( "CJoltContactListener::DispatchEvents" );

	ListenerExtra &extra = GetListenerExtra( this );
	std::vector<JoltContactEvent_t> &events = extra.dispatchEvents;
	std::vector<VelocitySnapshot> &velocities = extra.dispatchVelocities;
	events.clear();
	velocities.clear();
	{
		std::lock_guard<std::mutex> lock( m_eventMutex );
		events.swap( m_events );
		velocities.swap( extra.eventVelocities );
	}
	const bool bHaveVelocities = ( velocities.size() == events.size() );

	JPH::PhysicsSystem &system = m_pEnv->GetPhysicsSystem();
	const JPH::BodyLockInterfaceNoLock &lockInterface = system.GetBodyLockInterfaceNoLock();
	physics_stats_t &stats = m_pEnv->GetStatsInternal();
	const JPH::Vec3 gravity = system.GetGravity();
	const float gravityLength = gravity.Length();
	const float now = m_pEnv->GetSimulationTime();

	for ( size_t i = 0; i < events.size(); ++i )
	{
		const JoltContactEvent_t &ev = events[i];

		if ( ev.type == JoltContactEvent_t::CONTACT_REMOVED )
		{
			// sensor overlap ended?
			auto sit = extra.sensors.find( ev.pair );
			if ( sit != extra.sensors.end() )
			{
				const ObjectPair op = sit->second;
				extra.sensors.erase( sit );
				bool bLeave = false;
				auto pit = extra.pairs.find( op );
				if ( pit != extra.pairs.end() )
				{
					if ( --pit->second.sensorCount <= 0 )
					{
						pit->second.sensorCount = 0;
						bLeave = true;
						if ( pit->second.contactCount <= 0 )
							extra.pairs.erase( pit );
					}
				}
				if ( bLeave )
					FireSensor( m_pEnv, false, op.p0, op.p1 );
				continue;
			}

			auto it = m_contacts.find( ev.pair );
			if ( it == m_contacts.end() )
				continue;

			CJoltObject *p0 = it->second.pObject0;
			CJoltObject *p1 = it->second.pObject1;
			const Vector point = it->second.point;
			const Vector normal = it->second.normal;
			m_contacts.erase( it );
			stats.collisionPairsDestroyed++;

			bool bEndTouch = false;
			auto pit = extra.pairs.find( MakeObjectPair( p0, p1 ) );
			if ( pit != extra.pairs.end() )
			{
				if ( --pit->second.contactCount <= 0 )
				{
					pit->second.contactCount = 0;
					bEndTouch = true;
					if ( pit->second.sensorCount <= 0 )
						extra.pairs.erase( pit );
				}
			}
			if ( bEndTouch )
				FireTouch( m_pEnv, false, p0, p1, point, normal, vec3_origin );
			continue;
		}

		// ADDED / PERSISTED: resolve the bodies (they may have been removed by
		// game code reacting to an earlier event of this batch).
		const JPH::Body *pBody1 = lockInterface.TryGetBody( ev.pair.GetBody1ID() );
		const JPH::Body *pBody2 = lockInterface.TryGetBody( ev.pair.GetBody2ID() );
		if ( !pBody1 || !pBody2 )
			continue;
		CJoltObject *p0 = JoltObjectFromBody( *pBody1 );
		CJoltObject *p1 = JoltObjectFromBody( *pBody2 );
		if ( !IsLive( p0 ) || !IsLive( p1 ) )
			continue;

		if ( ev.bSensor )
		{
			if ( ev.type != JoltContactEvent_t::CONTACT_ADDED || extra.sensors.count( ev.pair ) )
				continue;
			const ObjectPair op = MakeObjectPair( p0, p1 );
			extra.sensors.emplace( ev.pair, op );
			PairState &ps = extra.pairs[ op ];
			if ( ps.sensorCount++ == 0 )
				FireSensor( m_pEnv, true, p0, p1 );
			continue;
		}

		auto it = m_contacts.find( ev.pair );
		const bool bNewContact = ( it == m_contacts.end() );
		if ( bNewContact )
		{
			it = m_contacts.emplace( ev.pair, JoltContactPoint_t() ).first;
			JoltContactPoint_t &c = it->second;
			c.body0 = ev.pair.GetBody1ID();
			c.body1 = ev.pair.GetBody2ID();
			c.subShape0 = ev.pair.GetSubShapeID1();
			c.subShape1 = ev.pair.GetSubShapeID2();
			c.pObject0 = p0;
			c.pObject1 = p1;
			c.surfaceProps[0] = SurfaceIndexForSubShape( *pBody1, c.subShape0, p0 );
			c.surfaceProps[1] = SurfaceIndexForSubShape( *pBody2, c.subShape1, p1 );
			c.bMarkedForDelete = false;
			stats.collisionPairsCreated++;
		}

		JoltContactPoint_t &c = it->second;
		const float vn = ev.relVelocity.Dot( ev.normal );
		const float approach = JPH::max( 0.0f, -vn );	// m/s

		c.bNew = bNewContact;
		c.point = JoltToSourcePosition( ev.point );
		c.normal = JoltToSourceDirection( ev.normal );
		c.frictionCoefficient = g_JoltSurfaceProps.GetCombinedFriction( c.surfaceProps[0], c.surfaceProps[1] );
		c.normalImpulse = EstimateNormalImpulse( p0, p1, ev.normal, approach, dt, gravity );
		c.energyAbsorbed = 0.0f;

		// object pair bookkeeping
		PairState &ps = extra.pairs[ MakeObjectPair( p0, p1 ) ];
		bool bStartTouch = false;
		if ( bNewContact && ps.contactCount++ == 0 )
			bStartTouch = true;

		// per-step approach history of the object pair
		if ( ps.stepTime != now )
		{
			const bool bConsecutive = ( now - ps.stepTime ) <= dt * 1.5f;
			ps.prevApproach = bConsecutive ? ps.stepApproach : 0.0f;
			ps.stepApproach = 0.0f;
			ps.stepTime = now;
		}
		const float prevApproach = ps.prevApproach;
		ps.stepApproach = JPH::max( ps.stepApproach, approach );

		bool bImpact;
		if ( ev.type == JoltContactEvent_t::CONTACT_ADDED )
		{
			bImpact = bStartTouch || approach > kMinImpactSpeed;
		}
		else
		{
			// Contact velocities are pre-solve, so a resting pair "approaches"
			// by about |g|*dt every step: anything at or below that is resting.
			const float restSpeed = JPH::max( kMinImpactSpeed, gravityLength * dt * 1.5f );
			const bool bNewlyApproaching = approach > restSpeed && prevApproach <= restSpeed;	// separating/resting -> approaching
			const bool bHard = approach > JPH::max( kReimpactSpeed, restSpeed );
			bImpact = ( bNewlyApproaching || bHard ) && ( now - ps.lastImpactTime ) > kReimpactMinInterval;
		}

		// copy everything the callbacks need: game code may destroy objects
		// (and thereby erase cache entries) from inside the callbacks.
		ImpactData impact;
		impact.pObjects[0] = p0;
		impact.pObjects[1] = p1;
		impact.surfaceProps[0] = c.surfaceProps[0];
		impact.surfaceProps[1] = c.surfaceProps[1];
		impact.point = c.point;
		impact.normal = c.normal;
		impact.relVelocity = JoltToSourceVelocity( ev.relVelocity );
		impact.approachSpeed = approach * kMetersToInches;
		impact.deltaTime = now - ps.lastImpactTime;
		if ( impact.deltaTime > 999.0f )
			impact.deltaTime = 1.0f;	// never collided before (IVP: timer reset -> 1s)
		impact.bHasPreVelocity = bHaveVelocities;
		if ( bHaveVelocities )
			impact.preVelocity = velocities[i];

		if ( bImpact )
		{
			ps.lastImpactTime = now;
			if ( approach > 0.0f || bStartTouch )
				c.energyAbsorbed = 0.5f * approach * approach * JoltToSourceEnergy( 1.0f );
			FireCollision( m_pEnv, impact );
		}

		if ( bStartTouch )
			FireTouch( m_pEnv, true, p0, p1, impact.point, impact.normal, impact.relVelocity );
	}

	events.clear();
	velocities.clear();

	//-------------------------------------------------------------------------
	// Friction (scrape) events, IVP CSleepObjects::ProcessActiveObjects style:
	// energy ~ mu * |g| * sliding speed (per unit mass and second).
	//-------------------------------------------------------------------------
	if ( m_pEnv->GetCollisionEventHandler() )
	{
		struct FrictionEvent_t
		{
			CJoltObject	*pObject;
			float		energy;
			int			surface;
			int			surfaceHit;
			Vector		point;
			Vector		normal;
			Vector		speed;
		};
		static thread_local std::vector<FrictionEvent_t> s_frictionEvents;
		s_frictionEvents.clear();

		for ( auto &kv : m_contacts )
		{
			const JoltContactPoint_t &c = kv.second;
			if ( c.bNew || c.bMarkedForDelete )
				continue;
			CJoltObject *p0 = c.pObject0;
			CJoltObject *p1 = c.pObject1;
			if ( !IsLive( p0 ) || !IsLive( p1 ) )
				continue;
			if ( !( p0->CallbackFlags() & CALLBACK_GLOBAL_FRICTION ) || !( p1->CallbackFlags() & CALLBACK_GLOBAL_FRICTION ) )
				continue;

			int active;
			if ( p0->IsMoveable() && !p0->IsAsleep() )
				active = 0;
			else if ( p1->IsMoveable() && !p1->IsAsleep() )
				active = 1;
			else
				continue;

			JPH::Body *pB0 = p0->GetBody();
			JPH::Body *pB1 = p1->GetBody();
			if ( !pB0 || !pB1 )
				continue;

			const JPH::RVec3 point = SourceToJoltRPosition( c.point );
			const JPH::Vec3 normal = SourceToJoltDirection( c.normal );
			const JPH::Vec3 rel = pB1->GetPointVelocity( point ) - pB0->GetPointVelocity( point );
			const JPH::Vec3 tangential = rel - normal * rel.Dot( normal );
			const float slide = tangential.Length();

			const float energy = c.frictionCoefficient * gravityLength * slide;
			if ( energy <= kFrictionEnergyMin )
				continue;

			FrictionEvent_t fe;
			CJoltObject *pActive = active ? p1 : p0;
			fe.pObject = pActive;
			fe.energy = JoltToSourceEnergy( energy );
			fe.surface = pActive->GetMaterialIndexInternal();
			fe.surfaceHit = c.surfaceProps[ active ? 0 : 1 ];
			fe.point = c.point;
			fe.normal = active ? -c.normal : c.normal;	// toward the other object
			fe.speed = JoltToSourceVelocity( active ? -rel : rel );
			s_frictionEvents.push_back( fe );
		}

		for ( const FrictionEvent_t &fe : s_frictionEvents )
		{
			IPhysicsCollisionEvent *pHandler = m_pEnv->GetCollisionEventHandler();
			if ( !pHandler )
				break;
			if ( !IsLive( fe.pObject ) )
				continue;
			CJoltCollisionData data;
			data.m_surfaceNormal = fe.normal;
			data.m_contactPoint = fe.point;
			data.m_contactSpeed = fe.speed;
			pHandler->Friction( fe.pObject, fe.energy, fe.surface, fe.surfaceHit, &data );
			stats.frictionEventsProcessed++;
		}
		s_frictionEvents.clear();
	}

	stats.collisionPairsTotal = (int)m_contacts.size();
}

void CJoltContactListener::OnObjectDestroyed( CJoltObject *pObject )
{
	if ( !pObject )
		return;

	for ( auto it = m_contacts.begin(); it != m_contacts.end(); )
	{
		if ( it->second.pObject0 == pObject || it->second.pObject1 == pObject )
			it = m_contacts.erase( it );
		else
			++it;
	}

	ListenerExtra &extra = GetListenerExtra( this );
	for ( auto it = extra.sensors.begin(); it != extra.sensors.end(); )
	{
		if ( it->second.p0 == pObject || it->second.p1 == pObject )
			it = extra.sensors.erase( it );
		else
			++it;
	}
	for ( auto it = extra.pairs.begin(); it != extra.pairs.end(); )
	{
		if ( it->first.p0 == pObject || it->first.p1 == pObject )
			it = extra.pairs.erase( it );
		else
			++it;
	}
	// Pending raw events of this object are dropped at dispatch time: its body
	// is gone, so TryGetBody() fails, and removed events no longer find a cache entry.
}

int CJoltContactListener::GetContactsForObject( const CJoltObject *pObject, CUtlVector<JoltContactPoint_t *> &out )
{
	out.RemoveAll();
	if ( !pObject )
		return 0;
	for ( auto &kv : m_contacts )
	{
		JoltContactPoint_t &c = kv.second;
		if ( c.pObject0 == pObject || c.pObject1 == pObject )
			out.AddToTail( &c );
	}
	return out.Count();
}

void CJoltContactListener::Clear()
{
	{
		std::lock_guard<std::mutex> lock( m_eventMutex );
		m_events.clear();
	}
	m_contacts.clear();
	FreeListenerExtra( this );
}

//=============================================================================
// CJoltActivationListener
//=============================================================================

void CJoltActivationListener::OnBodyActivated( const JPH::BodyID &inBodyID, JPH::uint64 inBodyUserData )
{
	if ( !inBodyUserData )
		return;
	JoltActivationEvent_t ev;
	ev.bodyID = inBodyID;
	ev.userData = inBodyUserData;
	ev.bActivated = true;
	std::lock_guard<std::mutex> lock( m_mutex );
	m_events.push_back( ev );
}

void CJoltActivationListener::OnBodyDeactivated( const JPH::BodyID &inBodyID, JPH::uint64 inBodyUserData )
{
	if ( !inBodyUserData )
		return;
	JoltActivationEvent_t ev;
	ev.bodyID = inBodyID;
	ev.userData = inBodyUserData;
	ev.bActivated = false;
	std::lock_guard<std::mutex> lock( m_mutex );
	m_events.push_back( ev );
}

void CJoltActivationListener::DispatchEvents()
{
	static thread_local std::vector<JoltActivationEvent_t> s_events;
	s_events.clear();
	{
		std::lock_guard<std::mutex> lock( m_mutex );
		if ( m_events.empty() )
			return;
		s_events.swap( m_events );
	}

	const JPH::BodyLockInterfaceNoLock &lockInterface = m_pEnv->GetPhysicsSystem().GetBodyLockInterfaceNoLock();
	for ( const JoltActivationEvent_t &ev : s_events )
	{
		// Validate through the body: events can be queued from main-thread
		// calls (ActivateBody, AddBody) and outlive the object if it was
		// destroyed before this dispatch. A destroyed body fails TryGetBody.
		const JPH::Body *pBody = lockInterface.TryGetBody( ev.bodyID );
		if ( !pBody || pBody->GetUserData() != ev.userData )
			continue;
		CJoltObject *pObject = JoltObjectFromUserData( ev.userData );
		if ( !IsLive( pObject ) )
			continue;

		if ( ev.bActivated )
			m_pEnv->OnObjectActivated( pObject );
		else
			m_pEnv->OnObjectDeactivated( pObject );
	}
	s_events.clear();
}
