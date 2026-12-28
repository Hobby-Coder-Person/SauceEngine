//=============================================================================
// vphysics_jolt - save / restore / serialize.
//
// Mirrors vphysics/vphysics_saverestore.cpp: IPhysicsEnvironment::Save writes
// the object's old pointer followed by a type-specific block; Restore reads
// the old pointer, rebuilds the object and records old -> new so later blocks
// (springs, constraints, controllers, vehicles) can fix up their references.
// The PIID enum order is the save/load order (objects first).
//
// Blocks are versioned binary records written with the unnamed ISave/IRestore
// primitives. World positions use Write/ReadPositionVector so level
// transitions apply the landmark offset (IVP used FIELD_POSITION_VECTOR).
// Materials are stored by name (surfaceprop indices are not stable).
//
// Fluid and player controllers are not saved (IVP returned false too: the game
// recreates them). Constraints are re-created from their creation parameters
// (recorded by the environment's Create*Constraint), with world-space data
// refreshed from the current object poses.
//=============================================================================

#include "jolt_internal.h"
#include "isaverestore.h"

namespace
{
	// v2: pointer-size independent layout (pointers as uint64, object block
	//     without in-memory pointers), raw (un-hinged) inertia.
	constexpr int kJoltSaveVersion = 2;

	//-------------------------------------------------------------------------
	// old -> new pointer association (PreRestore .. PostRestore)
	//-------------------------------------------------------------------------
	std::unordered_map<void *, void *>		g_PtrMap;
	std::vector<CJoltObject *>				g_PostRestoreEnableCollisions;
	std::vector<CJoltConstraintGroup *>		g_PostRestoreActivateGroups;

	void AddPtrAssociation( void *pOld, void *pNew )
	{
		if ( pOld )
			g_PtrMap[ pOld ] = pNew;
	}

	template <class T>
	T *FixupPtr( T *pOld )
	{
		if ( !pOld )
			return nullptr;
		auto it = g_PtrMap.find( (void *)pOld );
		return ( it != g_PtrMap.end() ) ? (T *)it->second : nullptr;
	}

	//-------------------------------------------------------------------------
	// primitive IO
	//-------------------------------------------------------------------------
	template <class T>
	void WriteRaw( ISave *pSave, const T &value )
	{
		pSave->WriteData( (const char *)&value, (int)sizeof( T ) );
	}

	template <class T>
	void ReadRaw( IRestore *pRestore, T &value )
	{
		pRestore->ReadData( (char *)&value, (int)sizeof( T ), (int)sizeof( T ) );
	}

	// Old pointers are only used as association keys: always stored as 64 bit
	// so 32- and 64-bit builds share the format.
	void WritePtr( ISave *pSave, const void *ptr )
	{
		const uint64_t value = (uint64_t)(uintptr_t)ptr;
		pSave->WriteData( (const char *)&value, (int)sizeof( value ) );
	}

	template <class T>
	T *ReadPtr( IRestore *pRestore )
	{
		uint64_t value = 0;
		pRestore->ReadData( (char *)&value, (int)sizeof( value ), (int)sizeof( value ) );
		return (T *)(uintptr_t)value;
	}

	void WritePosition( ISave *pSave, const Vector &v )
	{
		pSave->WritePositionVector( v );
	}

	void ReadPosition( IRestore *pRestore, Vector &v )
	{
		pRestore->ReadPositionVector( &v, 1, (int)sizeof( Vector ) );
	}

	void WriteMaterial( ISave *pSave, int materialIndex )
	{
		WriteRaw( pSave, materialIndex );
		const char *pName = nullptr;
		if ( !g_JoltSurfaceProps.IsReservedMaterialIndex( materialIndex ) )
			pName = g_JoltSurfaceProps.GetPropName( materialIndex );
		if ( !pName )
			pName = "";
		const int len = (int)strlen( pName ) + 1;
		WriteRaw( pSave, len );
		pSave->WriteData( pName, len );
	}

	int ReadMaterial( IRestore *pRestore )
	{
		int rawIndex = 0;
		int len = 0;
		ReadRaw( pRestore, rawIndex );
		ReadRaw( pRestore, len );

		char name[256];
		name[0] = 0;
		if ( len > 0 )
		{
			const int keep = Min( len, (int)sizeof( name ) );
			pRestore->ReadData( name, keep, keep );
			name[ sizeof( name ) - 1 ] = 0;
			int remaining = len - keep;
			char skip[64];
			while ( remaining > 0 )
			{
				const int chunk = Min( remaining, (int)sizeof( skip ) );
				pRestore->ReadData( skip, chunk, chunk );
				remaining -= chunk;
			}
		}

		if ( g_JoltSurfaceProps.IsReservedMaterialIndex( rawIndex ) )
			return rawIndex;
		if ( name[0] )
		{
			const int index = g_JoltSurfaceProps.GetSurfaceIndex( name );
			if ( index >= 0 )
				return index;
		}
		return ( rawIndex >= 0 && rawIndex < g_JoltSurfaceProps.SurfacePropCount() ) ? rawIndex : 0;
	}

	//-------------------------------------------------------------------------
	// Object template (also the SerializeObjectToBuffer / TransferObject format)
	//-------------------------------------------------------------------------
	enum
	{
		OBJF_STATIC					= 1 << 0,
		OBJF_COLLISION				= 1 << 1,
		OBJF_GRAVITY				= 1 << 2,
		OBJF_DRAG					= 1 << 3,
		OBJF_MOTION					= 1 << 4,
		OBJF_ASLEEP					= 1 << 5,
		OBJF_TRIGGER				= 1 << 6,
		OBJF_ASLEEP_SINCE_CREATION	= 1 << 7,
		OBJF_TOUCHED_DYNAMIC		= 1 << 8,
		OBJF_SHADOW					= 1 << 9,
		OBJF_MASSCENTER				= 1 << 10,
	};

	// On-disk part: fixed-size types only (int/float/Vector), no pointers.
	struct JoltSavedObjectDisk_t
	{
		int				version;
		int				flags;
		float			sphereRadius;		// > 0: sphere object (no collide needed)
		float			mass;
		Vector			inertia;
		float			speedDamping;
		float			rotSpeedDamping;
		Vector			massCenterOverride;
		int				callbacks;
		int				gameFlags;
		int				gameIndex;
		unsigned int	contentsMask;
		float			volume;
		float			dragCoefficient;
		float			angDragCoefficient;
		int				hingeAxis;			// -1 = not hinged
		int				materialIndex;
		Vector			origin;
		QAngle			angles;
		Vector			velocity;
		AngularImpulse	angVelocity;		// local space, deg/s (Get/SetVelocity convention)
	};

	// In-memory template (SerializeObjectToBuffer / TransferObject): adds pointers.
	struct JoltSavedObject_t : JoltSavedObjectDisk_t
	{
		const CPhysCollide		*pCollide;
		const char				*pName;
		CJoltShadowController	*pShadow;
	};

	// In-memory template IO for SaveJoltObject / RestoreJoltObject (the only
	// functions with friend access to CJoltObject's private state).
	JoltSavedObject_t	*g_pTemplateIO = nullptr;
	bool				g_bTemplateEnableCollisions = false;

	void FillObjectTemplate( CJoltObject *pObject, JoltSavedObject_t &t, float dragCoefficient, float angDragCoefficient, bool bAsleepSinceCreation )
	{
		memset( &t, 0, sizeof( t ) );
		t.version = kJoltSaveVersion;

		const CPhysCollide *pCollide = pObject->GetCollide();
		const bool bSphere = pCollide && pCollide->m_modelType == JOLT_COLLIDE_BALL;
		if ( bSphere )
		{
			t.sphereRadius = pObject->GetSphereRadius();
			if ( t.sphereRadius <= 0.0f )
				t.sphereRadius = pCollide->m_flSphereRadius;
			t.pCollide = nullptr;
		}
		else
		{
			t.sphereRadius = 0.0f;
			t.pCollide = pCollide;
		}

		int flags = 0;
		if ( pObject->IsStatic() )				flags |= OBJF_STATIC;
		if ( pObject->IsCollisionEnabled() )	flags |= OBJF_COLLISION;
		if ( pObject->IsGravityEnabled() )		flags |= OBJF_GRAVITY;
		if ( pObject->IsDragEnabled() )			flags |= OBJF_DRAG;
		if ( pObject->IsMotionEnabled() )		flags |= OBJF_MOTION;
		if ( pObject->IsAsleep() )				flags |= OBJF_ASLEEP;
		if ( pObject->IsTrigger() )				flags |= OBJF_TRIGGER;
		if ( bAsleepSinceCreation )				flags |= OBJF_ASLEEP_SINCE_CREATION;
		if ( pObject->HasTouchedDynamic() )		flags |= OBJF_TOUCHED_DYNAMIC;
		if ( pObject->GetShadowController() )	flags |= OBJF_SHADOW;
		if ( !pObject->IsMassCenterAtDefault() )
		{
			flags |= OBJF_MASSCENTER;
			t.massCenterOverride = pObject->GetMassCenterLocalSpace();
		}
		t.flags = flags;

		t.materialIndex = pObject->GetMaterialIndexInternal();
		t.mass = pObject->GetMass();
		t.inertia = pObject->GetInertia();
		pObject->GetDamping( &t.speedDamping, &t.rotSpeedDamping );
		t.callbacks = pObject->GetCallbackFlags();
		t.gameFlags = pObject->GetGameFlags();
		t.gameIndex = pObject->GetGameIndex();
		t.contentsMask = pObject->GetContents();
		t.volume = pObject->GetVolume();
		t.dragCoefficient = dragCoefficient;
		t.angDragCoefficient = angDragCoefficient;
		t.hingeAxis = pObject->GetHingedAxis();
		pObject->GetPosition( &t.origin, &t.angles );
		pObject->GetVelocity( &t.velocity, &t.angVelocity );
		t.pName = pObject->GetName();
		t.pShadow = static_cast<CJoltShadowController *>( pObject->GetShadowController() );
	}

	// Creates (or re-creates in pExisting) an object from a template.
	// With pExisting the memory always holds a constructed CJoltObject on return.
	CJoltObject *BuildObjectFromTemplate( CJoltEnvironment *pEnv, void *pGameData, const JoltSavedObject_t &t, CJoltObject *pExisting, bool bEnableCollisions )
	{
		objectparams_t op;
		memset( &op, 0, sizeof( op ) );
		Vector massCenter = t.massCenterOverride;
		op.massCenterOverride = ( t.flags & OBJF_MASSCENTER ) ? &massCenter : nullptr;
		op.mass = ( t.mass > 0.0f ) ? t.mass : 1.0f;
		op.inertia = 1.0f;
		op.damping = t.speedDamping;
		op.rotdamping = t.rotSpeedDamping;
		op.rotInertiaLimit = 0.05f;
		op.pName = t.pName ? t.pName : "";
		op.pGameData = pGameData;
		op.volume = t.volume;
		op.dragCoefficient = t.dragCoefficient;
		op.enableCollisions = false;	// enabled below / in PostRestore

		const bool isStatic = ( t.flags & OBJF_STATIC ) != 0;
		const bool bSphere = t.sphereRadius > 0.0f;

		CJoltObject *pObject = nullptr;
		if ( pExisting )
		{
			new ( pExisting ) CJoltObject();
			const CPhysCollide *pCollide = bSphere ? g_JoltCollision.CreateSphereCollide( t.sphereRadius ) : t.pCollide;
			if ( !pCollide || !pExisting->Init( pEnv, pCollide, t.materialIndex, t.origin, t.angles, &op, isStatic ) )
				return nullptr;
			pEnv->AddObject( pExisting );
			pObject = pExisting;
		}
		else if ( bSphere )
		{
			pObject = ToJoltObject( pEnv->CreateSphereObject( t.sphereRadius, t.materialIndex, t.origin, t.angles, &op, isStatic ) );
		}
		else
		{
			if ( !t.pCollide )
				return nullptr;
			IPhysicsObject *pNew = isStatic
				? pEnv->CreatePolyObjectStatic( t.pCollide, t.materialIndex, t.origin, t.angles, &op )
				: pEnv->CreatePolyObject( t.pCollide, t.materialIndex, t.origin, t.angles, &op );
			pObject = ToJoltObject( pNew );
		}
		if ( !pObject )
			return nullptr;

		if ( !isStatic && t.inertia.x > 0.0f && t.inertia.y > 0.0f && t.inertia.z > 0.0f )
			pObject->SetInertia( t.inertia );

		float drag = t.dragCoefficient;
		float angDrag = t.angDragCoefficient;
		pObject->SetDragCoefficient( &drag, &angDrag );

		pObject->SetCallbackFlags( (unsigned short)( t.callbacks & ~CALLBACK_MARKED_FOR_DELETE ) );
		pObject->SetGameFlags( (unsigned short)t.gameFlags );
		pObject->SetGameIndex( (unsigned short)t.gameIndex );
		pObject->SetGameData( pGameData );
		pObject->SetContents( t.contentsMask );

		if ( !isStatic )
		{
			pObject->EnableDrag( ( t.flags & OBJF_DRAG ) != 0 );
			if ( !( t.flags & OBJF_MOTION ) )
				pObject->EnableMotion( false );
		}
		if ( t.flags & OBJF_TRIGGER )
			pObject->BecomeTrigger();
		if ( !( t.flags & OBJF_GRAVITY ) )
			pObject->EnableGravity( false );
		if ( ( t.flags & OBJF_COLLISION ) && bEnableCollisions )
			pObject->EnableCollisions( true );

		if ( !isStatic )
		{
			if ( t.velocity.LengthSqr() != 0.0f || t.angVelocity.LengthSqr() != 0.0f )
				pObject->SetVelocityInstantaneous( &t.velocity, &t.angVelocity );	// wakes
			else if ( !( t.flags & OBJF_ASLEEP ) )
				pObject->Wake();
			if ( t.flags & OBJF_ASLEEP )
				pObject->Sleep();
		}

		if ( t.hingeAxis >= 0 )
			pObject->BecomeHinged( t.hingeAxis );
		if ( t.flags & OBJF_TOUCHED_DYNAMIC )
			pObject->SetTouchedDynamic();

		return pObject;
	}

	//-------------------------------------------------------------------------
	// Shadow controller block
	//-------------------------------------------------------------------------
	enum
	{
		SHADOWF_ENABLED			= 1 << 0,
		SHADOWF_TRANSLATION		= 1 << 1,
		SHADOWF_ROTATION		= 1 << 2,
		SHADOWF_PHYSICAL		= 1 << 3,
		SHADOWF_SHADOWMATERIAL	= 1 << 4,
	};

	struct JoltSavedShadow_t
	{
		int		version;
		int		flags;
		Vector	targetPosition;		// also written as a position vector
		QAngle	targetAngles;
		float	timeOffset;
		float	maxSpeed;
		float	maxAngularSpeed;
		float	teleportDistance;
		float	secondsToArrival;
		Vector	savedInertia;
	};

	//-------------------------------------------------------------------------
	// Constraint creation parameters (recorded by CJoltEnvironment::Create*Constraint)
	//-------------------------------------------------------------------------
	struct ConstraintRecord_t
	{
		EJoltConstraintType			type = JOLT_CONSTRAINT_UNKNOWN;
		std::vector<unsigned char>	params;
		Vector						hingeLocalPosition;		// hinge: reference-object space
		Vector						hingeLocalAxis;
		bool						bHingeLocal = false;
	};
	std::unordered_map<const CJoltConstraint *, ConstraintRecord_t>	g_ConstraintRecords;

	template <class T>
	bool GetRecordParams( const ConstraintRecord_t &record, T &out )
	{
		if ( record.params.size() != sizeof( T ) )
			return false;
		memcpy( &out, record.params.data(), sizeof( T ) );
		return true;
	}

	CJoltConstraint *MakeInertConstraint( CJoltEnvironment *pEnv )
	{
		return new CJoltConstraint( pEnv, nullptr, nullptr, nullptr, JOLT_CONSTRAINT_UNKNOWN );
	}
} // namespace

//=============================================================================
// Constraint parameter registry (physics_environment.cpp)
//=============================================================================

void JoltEnv_RegisterConstraintParams( CJoltConstraint *pConstraint, EJoltConstraintType type, const void *pParams, size_t size )
{
	if ( !pConstraint || !pParams )
		return;
	ConstraintRecord_t &record = g_ConstraintRecords[ pConstraint ];
	record.type = type;
	record.params.assign( (const unsigned char *)pParams, (const unsigned char *)pParams + size );
	record.bHingeLocal = false;

	if ( type == JOLT_CONSTRAINT_HINGE && size == sizeof( constraint_hingeparams_t ) )
	{
		// hinge positions are world space: keep them relative to the reference
		// object so a save later reflects where the hinge is now.
		const constraint_hingeparams_t &hinge = *(const constraint_hingeparams_t *)pParams;
		IPhysicsObject *pReference = pConstraint->GetReferenceObject();
		if ( pReference )
		{
			pReference->WorldToLocal( &record.hingeLocalPosition, hinge.worldPosition );
			pReference->WorldToLocalVector( &record.hingeLocalAxis, hinge.worldAxisDirection );
			record.bHingeLocal = true;
		}
	}
}

void JoltEnv_UnregisterConstraintParams( CJoltConstraint *pConstraint )
{
	g_ConstraintRecords.erase( pConstraint );
}

//=============================================================================
// Object serialize helpers (physics_environment.cpp: TransferObject)
//=============================================================================

unsigned int JoltEnv_GetObjectTemplateSize()
{
	return (unsigned int)sizeof( JoltSavedObject_t );
}

bool JoltEnv_WriteObjectTemplate( CJoltObject *pObject, unsigned char *pBuffer, unsigned int bufferSize )
{
	if ( !pObject || !pBuffer || bufferSize < sizeof( JoltSavedObject_t ) )
		return false;

	JoltSavedObject_t t;
	memset( &t, 0, sizeof( t ) );
	g_pTemplateIO = &t;
	physsaveparams_t params;
	params.pSave = nullptr;		// in-memory mode
	params.pObject = static_cast<IPhysicsObject *>( pObject );
	params.type = PIID_IPHYSICSOBJECT;
	const bool ok = SaveJoltObject( params, pObject );
	g_pTemplateIO = nullptr;
	if ( !ok )
		return false;
	memcpy( pBuffer, &t, sizeof( t ) );
	return true;
}

CJoltObject *JoltEnv_CreateObjectFromTemplate( CJoltEnvironment *pEnv, void *pGameData, const unsigned char *pBuffer, unsigned int bufferSize, bool enableCollisions, CJoltObject *pExistingMemory )
{
	if ( !pEnv || !pBuffer || bufferSize < sizeof( JoltSavedObject_t ) )
	{
		if ( pExistingMemory )
			new ( pExistingMemory ) CJoltObject();
		return nullptr;
	}

	JoltSavedObject_t t;
	memcpy( &t, pBuffer, sizeof( t ) );
	// the shadow controller is not part of the buffer (same as IVP)
	t.flags &= ~OBJF_SHADOW;
	t.pShadow = nullptr;

	g_pTemplateIO = &t;
	g_bTemplateEnableCollisions = enableCollisions;

	CJoltObject *pObject = pExistingMemory;
	physrestoreparams_t params;
	memset( &params, 0, sizeof( params ) );
	params.pRestore = nullptr;	// in-memory mode
	params.ppObject = (void **)&pObject;
	params.type = PIID_IPHYSICSOBJECT;
	params.pGameData = pGameData;
	params.pName = t.pName;
	params.pCollisionModel = t.pCollide;
	params.pEnvironment = pEnv;
	const bool ok = RestoreJoltObject( params, &pObject );

	g_pTemplateIO = nullptr;
	g_bTemplateEnableCollisions = false;
	return ok ? pObject : nullptr;
}

//=============================================================================
// Per-type save / restore
//=============================================================================

bool SaveJoltObject( const physsaveparams_t &params, CJoltObject *pObject )
{
	if ( !pObject )
		return false;

	JoltSavedObject_t t;
	FillObjectTemplate( pObject, t, pObject->m_flDragCoefficient, pObject->m_flAngDragCoefficient, pObject->m_bAsleepSinceCreation );
	// raw inertia: GetInertia() is the hinge-adjusted effective value and the
	// restore applies BecomeHinged() again
	t.inertia = pObject->m_inertia;

	if ( !params.pSave )
	{
		// in-memory template (SerializeObjectToBuffer / TransferObject)
		if ( !g_pTemplateIO )
			return false;
		*g_pTemplateIO = t;
		return true;
	}

	ISave *pSave = params.pSave;
	WriteRaw( pSave, static_cast<const JoltSavedObjectDisk_t &>( t ) );
	WritePosition( pSave, t.origin );
	WriteMaterial( pSave, t.materialIndex );

	if ( ( t.flags & OBJF_SHADOW ) && t.pShadow )
		return SaveJoltShadowController( params, t.pShadow );
	return true;
}

bool RestoreJoltObject( const physrestoreparams_t &params, CJoltObject **ppObject )
{
	if ( !ppObject )
		return false;
	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( !pEnv )
		return false;

	JoltSavedObject_t t;
	memset( &t, 0, sizeof( t ) );
	CJoltObject *pExisting = nullptr;
	const bool bInMemory = ( params.pRestore == nullptr );
	bool bEnableNow = false;

	if ( bInMemory )
	{
		if ( !g_pTemplateIO )
			return false;
		t = *g_pTemplateIO;
		pExisting = *ppObject;
		bEnableNow = g_bTemplateEnableCollisions;
	}
	else
	{
		IRestore *pRestore = params.pRestore;
		ReadRaw( pRestore, static_cast<JoltSavedObjectDisk_t &>( t ) );
		ReadPosition( pRestore, t.origin );
		t.materialIndex = ReadMaterial( pRestore );
		t.pCollide = params.pCollisionModel;
		t.pName = params.pName;
		t.pShadow = nullptr;
		if ( t.version != kJoltSaveVersion )
			DevWarning( "vphysics_jolt: restoring object block version %d (expected %d)\n", t.version, kJoltSaveVersion );
	}
	Assert( t.origin.IsValid() );

	*ppObject = nullptr;
	CJoltObject *pObject = BuildObjectFromTemplate( pEnv, params.pGameData, t, pExisting, bEnableNow );
	if ( !pObject )
	{
		DevWarning( "vphysics_jolt: failed to restore physics object %s\n", t.pName ? t.pName : "" );
		return false;
	}
	pObject->m_bAsleepSinceCreation = ( t.flags & OBJF_ASLEEP_SINCE_CREATION ) != 0;
	*ppObject = pObject;

	if ( bInMemory )
		return true;

	// Enable collisions after everything is restored: entities may have
	// dependent physics handlers (controllers) that must exist before the
	// first contact callbacks (IVP did the same).
	if ( t.flags & OBJF_COLLISION )
		g_PostRestoreEnableCollisions.push_back( pObject );

	if ( t.flags & OBJF_SHADOW )
	{
		CJoltShadowController *pShadow = nullptr;
		const bool bRestored = RestoreJoltShadowController( params, &pShadow, pObject );
		pObject->SetShadowControllerInternal( pShadow );
		return bRestored;
	}
	return true;
}

bool SaveJoltShadowController( const physsaveparams_t &params, CJoltShadowController *pShadow )
{
	if ( !params.pSave || !pShadow )
		return false;

	JoltSavedShadow_t t;
	memset( &t, 0, sizeof( t ) );
	t.version = kJoltSaveVersion;
	int flags = 0;
	if ( pShadow->m_bEnabled )				flags |= SHADOWF_ENABLED;
	if ( pShadow->m_bAllowTranslation )		flags |= SHADOWF_TRANSLATION;
	if ( pShadow->m_bAllowRotation )		flags |= SHADOWF_ROTATION;
	if ( pShadow->m_bPhysicallyControlled )	flags |= SHADOWF_PHYSICAL;
	if ( pShadow->m_bUseShadowMaterial )	flags |= SHADOWF_SHADOWMATERIAL;
	t.flags = flags;
	t.timeOffset = pShadow->GetTargetPosition( &t.targetPosition, &t.targetAngles );
	pShadow->GetMaxSpeed( &t.maxSpeed, &t.maxAngularSpeed );
	t.teleportDistance = pShadow->GetTeleportDistance();
	t.secondsToArrival = pShadow->m_flSecondsToArrival;
	t.savedInertia.Init( pShadow->m_savedInertia.GetX(), pShadow->m_savedInertia.GetY(), pShadow->m_savedInertia.GetZ() );

	WriteRaw( params.pSave, t );
	WritePosition( params.pSave, t.targetPosition );
	WriteMaterial( params.pSave, pShadow->m_savedMaterialIndex );
	return true;
}

bool RestoreJoltShadowController( const physrestoreparams_t &params, CJoltShadowController **ppShadow, CJoltObject *pObject )
{
	if ( !ppShadow )
		return false;
	*ppShadow = nullptr;
	if ( !params.pRestore )
		return false;

	JoltSavedShadow_t t;
	memset( &t, 0, sizeof( t ) );
	ReadRaw( params.pRestore, t );
	ReadPosition( params.pRestore, t.targetPosition );
	const int savedMaterial = ReadMaterial( params.pRestore );

	if ( !pObject )
		return false;

	CJoltShadowController *pShadow = new CJoltShadowController( pObject, ( t.flags & SHADOWF_TRANSLATION ) != 0, ( t.flags & SHADOWF_ROTATION ) != 0 );
	pShadow->MaxSpeed( t.maxSpeed, t.maxAngularSpeed );
	pShadow->SetTeleportDistance( t.teleportDistance );
	pShadow->SetPhysicallyControlled( ( t.flags & SHADOWF_PHYSICAL ) != 0 );
	pShadow->UseShadowMaterial( ( t.flags & SHADOWF_SHADOWMATERIAL ) != 0 );
	// the constructor sampled the restored object's state (which may already
	// be the shadow material / modified inertia): use the saved originals
	pShadow->m_savedMaterialIndex = savedMaterial;
	pShadow->m_savedInertia = JPH::Vec3( t.savedInertia.x, t.savedInertia.y, t.savedInertia.z );
	if ( t.flags & SHADOWF_ENABLED )
		pShadow->Update( t.targetPosition, t.targetAngles, t.timeOffset );
	pShadow->m_flSecondsToArrival = t.secondsToArrival;

	*ppShadow = pShadow;
	return true;
}

bool SaveJoltFluidController( const physsaveparams_t &params, CJoltFluidController *pFluid )
{
	// IVP: fluids are recreated by the game
	(void)params;
	(void)pFluid;
	return false;
}

bool RestoreJoltFluidController( const physrestoreparams_t &params, CJoltFluidController **ppFluid )
{
	(void)params;
	if ( ppFluid )
		*ppFluid = nullptr;
	return false;
}

bool SaveJoltPlayerController( const physsaveparams_t &params, CJoltPlayerController *pController )
{
	// IVP: player controllers are recreated by the game
	(void)params;
	(void)pController;
	return false;
}

bool RestoreJoltPlayerController( const physrestoreparams_t &params, CJoltPlayerController **ppController )
{
	(void)params;
	if ( ppController )
		*ppController = nullptr;
	return false;
}

namespace
{
	struct JoltSavedSpring_t
	{
		int		version;
		Vector	localStart;		// start object space (not landmark relative)
		Vector	localEnd;
		float	constant;
		float	naturalLength;
		float	damping;
		float	relativeDamping;
		int		onlyStretch;
	};
}

bool SaveJoltSpring( const physsaveparams_t &params, CJoltSpring *pSpring )
{
	if ( !params.pSave || !pSpring )
		return false;
	JoltSavedSpring_t t;
	memset( &t, 0, sizeof( t ) );
	t.version = kJoltSaveVersion;
	t.localStart = pSpring->m_localStart;
	t.localEnd = pSpring->m_localEnd;
	t.constant = pSpring->m_flConstant;
	t.naturalLength = pSpring->m_flNaturalLength;
	t.damping = pSpring->m_flDamping;
	t.relativeDamping = pSpring->m_flRelativeDamping;
	t.onlyStretch = pSpring->m_bOnlyStretch ? 1 : 0;

	WritePtr( params.pSave, pSpring->m_pStart ? static_cast<IPhysicsObject *>( pSpring->m_pStart ) : nullptr );
	WritePtr( params.pSave, pSpring->m_pEnd ? static_cast<IPhysicsObject *>( pSpring->m_pEnd ) : nullptr );
	WriteRaw( params.pSave, t );
	return true;
}

bool RestoreJoltSpring( const physrestoreparams_t &params, CJoltSpring **ppSpring )
{
	if ( !ppSpring || !params.pRestore )
		return false;
	*ppSpring = nullptr;

	IPhysicsObject *pStart = FixupPtr( ReadPtr<IPhysicsObject>( params.pRestore ) );
	IPhysicsObject *pEnd = FixupPtr( ReadPtr<IPhysicsObject>( params.pRestore ) );
	JoltSavedSpring_t t;
	memset( &t, 0, sizeof( t ) );
	ReadRaw( params.pRestore, t );

	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( pEnv && pStart && pEnd )
	{
		springparams_t sp;
		memset( &sp, 0, sizeof( sp ) );
		sp.constant = t.constant;
		sp.naturalLength = t.naturalLength;
		sp.damping = t.damping;
		sp.relativeDamping = t.relativeDamping;
		sp.startPosition = t.localStart;
		sp.endPosition = t.localEnd;
		sp.useLocalPositions = true;
		sp.onlyStretch = t.onlyStretch != 0;
		*ppSpring = static_cast<CJoltSpring *>( pEnv->CreateSpring( pStart, pEnd, &sp ) );
	}
	else
	{
		DevMsg( "Failed to restore spring endpoints\n" );
	}
	return true;	// (IVP) the block was consumed either way
}

namespace
{
	struct JoltSavedGroup_t
	{
		int							version;
		constraint_groupparams_t	params;
		int							active;
	};
}

bool SaveJoltConstraintGroup( const physsaveparams_t &params, CJoltConstraintGroup *pGroup )
{
	if ( !params.pSave || !pGroup )
		return false;
	JoltSavedGroup_t t;
	memset( &t, 0, sizeof( t ) );
	t.version = kJoltSaveVersion;
	pGroup->GetErrorParams( &t.params );
	t.active = pGroup->IsActive() ? 1 : 0;
	WriteRaw( params.pSave, t );
	return true;
}

bool RestoreJoltConstraintGroup( const physrestoreparams_t &params, CJoltConstraintGroup **ppGroup )
{
	if ( !ppGroup || !params.pRestore )
		return false;
	*ppGroup = nullptr;

	JoltSavedGroup_t t;
	memset( &t, 0, sizeof( t ) );
	ReadRaw( params.pRestore, t );
	if ( t.params.errorTolerance == 0.0f && t.params.minErrorTicks == 0 )
	{
		constraint_groupparams_t defaults;
		defaults.Defaults();
		t.params.minErrorTicks = defaults.minErrorTicks;
		t.params.errorTolerance = defaults.errorTolerance;
	}

	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( !pEnv )
		return false;
	CJoltConstraintGroup *pGroup = static_cast<CJoltConstraintGroup *>( pEnv->CreateConstraintGroup( t.params ) );
	if ( pGroup && t.active )
		g_PostRestoreActivateGroups.push_back( pGroup );
	*ppGroup = pGroup;
	return true;
}

bool SaveJoltConstraint( const physsaveparams_t &params, CJoltConstraint *pConstraint )
{
	if ( !params.pSave || !pConstraint )
		return false;
	ISave *pSave = params.pSave;

	WriteRaw( pSave, kJoltSaveVersion );

	auto it = g_ConstraintRecords.find( pConstraint );
	IPhysicsObject *pReference = pConstraint->GetReferenceObject();
	IPhysicsObject *pAttached = pConstraint->GetAttachedObject();
	int type = ( it != g_ConstraintRecords.end() ) ? (int)it->second.type : (int)JOLT_CONSTRAINT_UNKNOWN;
	if ( !pReference || !pAttached )
		type = JOLT_CONSTRAINT_UNKNOWN;	// inert (an attached object was destroyed)
	WriteRaw( pSave, type );
	if ( type == JOLT_CONSTRAINT_UNKNOWN )
		return true;

	const ConstraintRecord_t &record = it->second;
	const bool bActive = pConstraint->IsActive();
	const int active = bActive ? 1 : 0;

	WritePtr( pSave, pReference );
	WritePtr( pSave, pAttached );
	IPhysicsConstraintGroup *pGroup = pConstraint->GetGroup();
	WritePtr( pSave, pGroup );
	WriteRaw( pSave, active );

	switch ( type )
	{
	case JOLT_CONSTRAINT_RAGDOLL:
		{
			constraint_ragdollparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			pConstraint->GetConstraintTransform( &p.constraintToReference, &p.constraintToAttached );
			p.constraint.isActive = bActive;
			p.isActive = bActive;
			WriteRaw( pSave, p );
		}
		break;
	case JOLT_CONSTRAINT_HINGE:
		{
			constraint_hingeparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			if ( record.bHingeLocal )
			{
				pReference->LocalToWorld( &p.worldPosition, record.hingeLocalPosition );
				pReference->LocalToWorldVector( &p.worldAxisDirection, record.hingeLocalAxis );
			}
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
			WritePosition( pSave, p.worldPosition );
		}
		break;
	case JOLT_CONSTRAINT_FIXED:
		{
			constraint_fixedparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
		}
		break;
	case JOLT_CONSTRAINT_SLIDING:
		{
			constraint_slidingparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
		}
		break;
	case JOLT_CONSTRAINT_BALLSOCKET:
		{
			constraint_ballsocketparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
		}
		break;
	case JOLT_CONSTRAINT_PULLEY:
		{
			constraint_pulleyparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
			WritePosition( pSave, p.pulleyPosition[0] );
			WritePosition( pSave, p.pulleyPosition[1] );
		}
		break;
	case JOLT_CONSTRAINT_LENGTH:
		{
			constraint_lengthparams_t p;
			if ( !GetRecordParams( record, p ) ) return false;
			p.constraint.isActive = bActive;
			WriteRaw( pSave, p );
		}
		break;
	default:
		return false;
	}
	return true;
}

bool RestoreJoltConstraint( const physrestoreparams_t &params, CJoltConstraint **ppConstraint )
{
	if ( !ppConstraint || !params.pRestore )
		return false;
	*ppConstraint = nullptr;
	IRestore *pRestore = params.pRestore;
	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( !pEnv )
		return false;

	int version = 0;
	int type = JOLT_CONSTRAINT_UNKNOWN;
	ReadRaw( pRestore, version );
	ReadRaw( pRestore, type );
	if ( type == JOLT_CONSTRAINT_UNKNOWN )
	{
		*ppConstraint = MakeInertConstraint( pEnv );
		return true;
	}

	IPhysicsObject *pReference = FixupPtr( ReadPtr<IPhysicsObject>( pRestore ) );
	IPhysicsObject *pAttached = FixupPtr( ReadPtr<IPhysicsObject>( pRestore ) );
	IPhysicsConstraintGroup *pGroup = FixupPtr( ReadPtr<IPhysicsConstraintGroup>( pRestore ) );
	int active = 1;
	ReadRaw( pRestore, active );

	IPhysicsConstraint *pNew = nullptr;
	const bool bHaveObjects = pReference && pAttached;
	switch ( type )
	{
	case JOLT_CONSTRAINT_RAGDOLL:
		{
			constraint_ragdollparams_t p;
			ReadRaw( pRestore, p );
			if ( bHaveObjects ) pNew = pEnv->CreateRagdollConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_HINGE:
		{
			constraint_hingeparams_t p;
			ReadRaw( pRestore, p );
			ReadPosition( pRestore, p.worldPosition );
			if ( bHaveObjects ) pNew = pEnv->CreateHingeConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_FIXED:
		{
			constraint_fixedparams_t p;
			ReadRaw( pRestore, p );
			if ( bHaveObjects ) pNew = pEnv->CreateFixedConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_SLIDING:
		{
			constraint_slidingparams_t p;
			ReadRaw( pRestore, p );
			if ( bHaveObjects ) pNew = pEnv->CreateSlidingConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_BALLSOCKET:
		{
			constraint_ballsocketparams_t p;
			ReadRaw( pRestore, p );
			if ( bHaveObjects ) pNew = pEnv->CreateBallsocketConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_PULLEY:
		{
			constraint_pulleyparams_t p;
			ReadRaw( pRestore, p );
			ReadPosition( pRestore, p.pulleyPosition[0] );
			ReadPosition( pRestore, p.pulleyPosition[1] );
			if ( bHaveObjects ) pNew = pEnv->CreatePulleyConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	case JOLT_CONSTRAINT_LENGTH:
		{
			constraint_lengthparams_t p;
			ReadRaw( pRestore, p );
			if ( bHaveObjects ) pNew = pEnv->CreateLengthConstraint( pReference, pAttached, pGroup, p );
		}
		break;
	default:
		AssertMsg( 0, "vphysics_jolt: unknown constraint type in save" );
		return false;
	}

	CJoltConstraint *pConstraint = static_cast<CJoltConstraint *>( pNew );
	if ( !pConstraint )
	{
		// endpoints missing / creation failed: an empty shell like IVP
		pConstraint = MakeInertConstraint( pEnv );
	}
	else if ( !active && pConstraint->IsActive() )
	{
		pConstraint->Deactivate();
	}
	pConstraint->SetGameData( params.pGameData );
	*ppConstraint = pConstraint;
	return true;
}

bool SaveJoltMotionController( const physsaveparams_t &params, CJoltMotionController *pController )
{
	if ( !params.pSave || !pController )
		return false;
	WriteRaw( params.pSave, kJoltSaveVersion );
	const int priority = (int)pController->m_priority;
	WriteRaw( params.pSave, priority );
	const int count = pController->m_objects.Count();
	WriteRaw( params.pSave, count );
	for ( int i = 0; i < count; ++i )
		WritePtr( params.pSave, static_cast<IPhysicsObject *>( pController->m_objects[i] ) );
	return true;
}

bool RestoreJoltMotionController( const physrestoreparams_t &params, CJoltMotionController **ppController )
{
	if ( !ppController || !params.pRestore )
		return false;
	*ppController = nullptr;
	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( !pEnv )
		return false;

	int version = 0, priority = IPhysicsMotionController::MEDIUM_PRIORITY, count = 0;
	ReadRaw( params.pRestore, version );
	ReadRaw( params.pRestore, priority );
	ReadRaw( params.pRestore, count );

	// handler is restored by the game (SetEventHandler), as with IVP
	CJoltMotionController *pController = new CJoltMotionController( pEnv, nullptr );
	for ( int i = 0; i < count; ++i )
	{
		IPhysicsObject *pObject = FixupPtr( ReadPtr<IPhysicsObject>( params.pRestore ) );
		if ( pObject )
			pController->AttachObject( pObject, true );
	}
	pController->SetPriority( (IPhysicsMotionController::priority_t)priority );
	*ppController = pController;
	return true;
}

bool SaveJoltVehicleController( const physsaveparams_t &params, CJoltVehicleController *pController )
{
	if ( !params.pSave || !pController )
		return false;
	ISave *pSave = params.pSave;

	WriteRaw( pSave, kJoltSaveVersion );
	WritePtr( pSave, pController->m_pBody ? static_cast<IPhysicsObject *>( pController->m_pBody ) : nullptr );
	const unsigned int type = pController->m_nVehicleType;
	WriteRaw( pSave, type );
	WriteRaw( pSave, pController->m_vehicleParams );
	WriteRaw( pSave, pController->m_operatingParams );
	const int wheelCount = pController->m_wheelCount;
	WriteRaw( pSave, wheelCount );
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
	{
		CJoltObject *pWheel = ( i < wheelCount ) ? pController->m_pWheels[i] : nullptr;
		WritePtr( pSave, pWheel ? static_cast<IPhysicsObject *>( pWheel ) : nullptr );
	}
	const int flags = ( pController->m_bOccupied ? 1 : 0 ) | ( pController->m_bEngineDisabled ? 2 : 0 );
	WriteRaw( pSave, flags );
	return true;
}

bool RestoreJoltVehicleController( const physrestoreparams_t &params, CJoltVehicleController **ppController )
{
	if ( !ppController || !params.pRestore )
		return false;
	*ppController = nullptr;
	IRestore *pRestore = params.pRestore;
	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( params.pEnvironment );
	if ( !pEnv )
		return false;

	int version = 0;
	ReadRaw( pRestore, version );
	IPhysicsObject *pBody = FixupPtr( ReadPtr<IPhysicsObject>( pRestore ) );
	unsigned int type = 0;
	ReadRaw( pRestore, type );
	vehicleparams_t vehicleParams;
	ReadRaw( pRestore, vehicleParams );
	vehicle_operatingparams_t operatingParams;
	ReadRaw( pRestore, operatingParams );
	int wheelCount = 0;
	ReadRaw( pRestore, wheelCount );
	CJoltObject *pSavedWheels[VEHICLE_MAX_WHEEL_COUNT];
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
	{
		IPhysicsObject *pWheel = FixupPtr( ReadPtr<IPhysicsObject>( pRestore ) );
		pSavedWheels[i] = pWheel ? ToJoltObject( pWheel ) : nullptr;
	}
	int flags = 0;
	ReadRaw( pRestore, flags );

	if ( !pBody )
		return false;

	CJoltVehicleController *pController = static_cast<CJoltVehicleController *>( pEnv->CreateVehicleController( pBody, vehicleParams, type, params.pGameTrace ) );
	if ( !pController )
		return false;

	// The game restored the wheel objects itself (it holds PHYSPTRs to them).
	// Keep those objects and drop the proxies the controller just created.
	const int count = Min( wheelCount, pController->m_wheelCount );
	for ( int i = 0; i < count; ++i )
	{
		CJoltObject *pRestored = pSavedWheels[i];
		CJoltObject *pProxy = pController->m_pWheels[i];
		if ( !pRestored || pRestored == pProxy || pRestored->IsMarkedForDelete() )
			continue;
		if ( !pProxy )
		{
			// controller has no wheel object here: make the orphan inert
			pRestored->EnableCollisions( false );
			pRestored->EnableMotion( false );
			continue;
		}

		matrix3x4_t xform;
		pProxy->GetPositionMatrix( &xform );
		pRestored->EnableCollisions( false );
		pRestored->EnableGravity( false );
		pRestored->SetCallbackFlags( pProxy->GetCallbackFlags() );
		if ( pRestored->GetBody() )
		{
			const JPH::EMotionType motionType = pProxy->GetBody() ? pProxy->GetBody()->GetMotionType() : JPH::EMotionType::Kinematic;
			pEnv->GetBodyInterface().SetMotionType( pRestored->GetBodyID(), motionType, JPH::EActivation::DontActivate );
		}
		pRestored->SetPositionMatrix( xform, true );
		pController->m_pWheels[i] = pRestored;
		pEnv->DestroyObject( pProxy );
	}

	pController->m_operatingParams = operatingParams;
	pController->m_bOccupied = ( flags & 1 ) != 0;
	pController->m_bEngineDisabled = ( flags & 2 ) != 0;
	*ppController = pController;
	return true;
}

//=============================================================================
// Pre/Post restore
//=============================================================================

void JoltSaveRestorePreRestore( const physprerestoreparams_t &params )
{
	g_PtrMap.clear();
	g_PostRestoreEnableCollisions.clear();
	g_PostRestoreActivateGroups.clear();
	for ( int i = 0; i < params.recreatedObjectCount; ++i )
		AddPtrAssociation( params.recreatedObjectList[i].pOldObject, params.recreatedObjectList[i].pNewObject );
}

void JoltSaveRestorePostRestore()
{
	for ( CJoltObject *pObject : g_PostRestoreEnableCollisions )
	{
		if ( pObject && !pObject->IsMarkedForDelete() )
			pObject->EnableCollisions( true );
	}
	for ( CJoltConstraintGroup *pGroup : g_PostRestoreActivateGroups )
	{
		if ( pGroup )
			pGroup->Activate();
	}
	g_PostRestoreEnableCollisions.clear();
	g_PostRestoreActivateGroups.clear();
	g_PtrMap.clear();
}

//=============================================================================
// CJoltEnvironment save/restore entry points
//=============================================================================

bool CJoltEnvironment::Save( const physsaveparams_t &params )
{
	const PhysInterfaceId_t type = params.type;
	if ( !params.pSave || type <= PIID_UNKNOWN || type >= PIID_NUM_TYPES )
	{
		AssertMsg( 0, "Physics cannot save the specified type" );
		return false;
	}

	WritePtr( params.pSave, params.pObject );

	switch ( type )
	{
	case PIID_IPHYSICSOBJECT:
		return SaveJoltObject( params, ToJoltObject( (IPhysicsObject *)params.pObject ) );
	case PIID_IPHYSICSFLUIDCONTROLLER:
		return SaveJoltFluidController( params, static_cast<CJoltFluidController *>( (IPhysicsFluidController *)params.pObject ) );
	case PIID_IPHYSICSSPRING:
		return SaveJoltSpring( params, static_cast<CJoltSpring *>( (IPhysicsSpring *)params.pObject ) );
	case PIID_IPHYSICSCONSTRAINTGROUP:
		return SaveJoltConstraintGroup( params, static_cast<CJoltConstraintGroup *>( (IPhysicsConstraintGroup *)params.pObject ) );
	case PIID_IPHYSICSCONSTRAINT:
		return SaveJoltConstraint( params, static_cast<CJoltConstraint *>( (IPhysicsConstraint *)params.pObject ) );
	case PIID_IPHYSICSSHADOWCONTROLLER:
		return SaveJoltShadowController( params, static_cast<CJoltShadowController *>( (IPhysicsShadowController *)params.pObject ) );
	case PIID_IPHYSICSPLAYERCONTROLLER:
		return SaveJoltPlayerController( params, static_cast<CJoltPlayerController *>( (IPhysicsPlayerController *)params.pObject ) );
	case PIID_IPHYSICSMOTIONCONTROLLER:
		return SaveJoltMotionController( params, static_cast<CJoltMotionController *>( (IPhysicsMotionController *)params.pObject ) );
	case PIID_IPHYSICSVEHICLECONTROLLER:
		return SaveJoltVehicleController( params, static_cast<CJoltVehicleController *>( (IPhysicsVehicleController *)params.pObject ) );
	default:
		AssertMsg( 0, "Physics cannot save the specified type" );
		return false;
	}
}

void CJoltEnvironment::PreRestore( const physprerestoreparams_t &params )
{
	JoltSaveRestorePreRestore( params );
}

bool CJoltEnvironment::Restore( const physrestoreparams_t &inParams )
{
	const PhysInterfaceId_t type = inParams.type;
	if ( !inParams.pRestore || !inParams.ppObject || type <= PIID_UNKNOWN || type >= PIID_NUM_TYPES )
	{
		AssertMsg( 0, "Physics cannot restore the specified type" );
		return false;
	}

	physrestoreparams_t params = inParams;
	params.pEnvironment = this;

	void *pOldObject = ReadPtr<void>( params.pRestore );

	bool ok = false;
	void *pNew = nullptr;
	switch ( type )
	{
	case PIID_IPHYSICSOBJECT:
		{
			CJoltObject *p = nullptr;
			ok = RestoreJoltObject( params, &p );
			if ( p )
			{
				AddObject( p );
				CJoltShadowController *pShadow = static_cast<CJoltShadowController *>( p->GetShadowController() );
				if ( pShadow && m_shadowControllers.Find( pShadow ) < 0 )
					m_shadowControllers.AddToTail( pShadow );
				pNew = static_cast<IPhysicsObject *>( p );
			}
		}
		break;
	case PIID_IPHYSICSFLUIDCONTROLLER:
		{
			CJoltFluidController *p = nullptr;
			ok = RestoreJoltFluidController( params, &p );
			if ( p && m_fluids.Find( p ) < 0 )
				m_fluids.AddToTail( p );
			pNew = p ? static_cast<IPhysicsFluidController *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSSPRING:
		{
			CJoltSpring *p = nullptr;
			ok = RestoreJoltSpring( params, &p );
			if ( p && m_springs.Find( p ) < 0 )
				m_springs.AddToTail( p );
			pNew = p ? static_cast<IPhysicsSpring *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSCONSTRAINTGROUP:
		{
			CJoltConstraintGroup *p = nullptr;
			ok = RestoreJoltConstraintGroup( params, &p );
			if ( p && m_constraintGroups.Find( p ) < 0 )
				m_constraintGroups.AddToTail( p );
			pNew = p ? static_cast<IPhysicsConstraintGroup *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSCONSTRAINT:
		{
			CJoltConstraint *p = nullptr;
			ok = RestoreJoltConstraint( params, &p );
			if ( p && m_constraints.Find( p ) < 0 )
				m_constraints.AddToTail( p );
			pNew = p ? static_cast<IPhysicsConstraint *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSSHADOWCONTROLLER:
		// shadow controllers are saved inside their object's block (IVP)
		ok = false;
		break;
	case PIID_IPHYSICSPLAYERCONTROLLER:
		{
			CJoltPlayerController *p = nullptr;
			ok = RestoreJoltPlayerController( params, &p );
			if ( p && m_playerControllers.Find( p ) < 0 )
				m_playerControllers.AddToTail( p );
			pNew = p ? static_cast<IPhysicsPlayerController *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSMOTIONCONTROLLER:
		{
			CJoltMotionController *p = nullptr;
			ok = RestoreJoltMotionController( params, &p );
			if ( p && m_motionControllers.Find( p ) < 0 )
				m_motionControllers.AddToTail( p );
			pNew = p ? static_cast<IPhysicsMotionController *>( p ) : nullptr;
		}
		break;
	case PIID_IPHYSICSVEHICLECONTROLLER:
		{
			CJoltVehicleController *p = nullptr;
			ok = RestoreJoltVehicleController( params, &p );
			if ( p && m_vehicles.Find( p ) < 0 )
				m_vehicles.AddToTail( p );
			pNew = p ? static_cast<IPhysicsVehicleController *>( p ) : nullptr;
		}
		break;
	default:
		AssertMsg( 0, "Physics cannot restore the specified type" );
		ok = false;
		break;
	}

	*params.ppObject = pNew;
	if ( ok )
		AddPtrAssociation( pOldObject, pNew );
	return ok;
}

void CJoltEnvironment::PostRestore()
{
	JoltSaveRestorePostRestore();
}

//=============================================================================
// Object serialization (IPhysicsEnvironment)
//=============================================================================

unsigned int CJoltEnvironment::GetObjectSerializeSize( IPhysicsObject *pObject ) const
{
	(void)pObject;
	return JoltEnv_GetObjectTemplateSize();
}

void CJoltEnvironment::SerializeObjectToBuffer( IPhysicsObject *pObject, unsigned char *pBuffer, unsigned int bufferSize )
{
	if ( !pObject || !pBuffer )
		return;
	JoltEnv_WriteObjectTemplate( ToJoltObject( pObject ), pBuffer, bufferSize );
}

IPhysicsObject *CJoltEnvironment::UnserializeObjectFromBuffer( void *pGameData, unsigned char *pBuffer, unsigned int bufferSize, bool enableCollisions )
{
	return JoltEnv_CreateObjectFromTemplate( this, pGameData, pBuffer, bufferSize, enableCollisions, nullptr );
}
