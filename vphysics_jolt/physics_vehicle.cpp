//=============================================================================
// vphysics_jolt - wheeled vehicles (IPhysicsVehicleController).
//
//   VEHICLE_TYPE_CAR_WHEELS / VEHICLE_TYPE_CAR_RAYCAST:
//     JPH::VehicleConstraint + JPH::WheeledVehicleController, registered as a
//     constraint AND a step listener of the environment's PhysicsSystem.
//     The game expects real IPhysicsObject wheels (pose parameters, contact
//     points, water checks), so every wheel gets a proxy CJoltObject sphere:
//     collisions disabled (LAYER_NO_COLLIDE), kinematic, flagged
//     CALLBACK_IS_VEHICLE_WHEEL, moved to the Jolt wheel transform in PostStep.
//   VEHICLE_TYPE_AIRBOAT_RAYCAST / VEHICLE_TYPE_JETSKI_RAYCAST:
//     CJoltAirboatController (physics_airboat.cpp).
//
// The driving model follows vphysics/physics_vehicle.cpp (IVP): the same
// steering curve, speed governor, autobrake, booster timers, handbrake rules,
// powerslide tire materials and extra body forces. IVP drove each wheel with a
// direct torque; here the engine torque that IVP would have produced at the
// wheels is fed into Jolt's engine/transmission/differential chain instead.
//
// Vehicle body frame (same as IVP / the HL2 vehicle models):
//   forward = local +Y, up = local +Z, right = local +X.
//
// Units: everything Source-facing is inches (speeds in/s, as IVP), the Jolt
// side is meters. Script speeds are mph and are converted in
// VehicleDataReload() exactly like IVP (MPH_TO_GAMEVEL).
//=============================================================================

#include "jolt_internal.h"
#include "isaverestore.h"

//=============================================================================
// Save/restore data descriptions of the public vehicle structs.
// IVP defines these in vphysics/physics_vehicle.cpp, so they live here too.
// Material index fields are saved by surfaceprop name like IVP's
// MaterialIndexDataOps (vphysics/physics_object.cpp), so saves survive a
// change of surfaceprop table order.
//=============================================================================
namespace
{
	class CJoltVehicleMaterialIndexOps : public CDefSaveRestoreOps
	{
	public:
		void Save( const SaveRestoreFieldInfo_t &fieldInfo, ISave *pSave ) override
		{
			const int materialIndex = *( (const int *)fieldInfo.pField );
			// -1 ("no brake/skid material") is kept as an empty name; IVP turned it into 0.
			const char *pMaterialName = materialIndex < 0 ? "" : g_JoltSurfaceProps.GetPropName( materialIndex );
			if ( !pMaterialName )
				pMaterialName = g_JoltSurfaceProps.GetPropName( 0 );
			if ( !pMaterialName )
				pMaterialName = "default";
			int len = (int)strlen( pMaterialName ) + 1;
			pSave->WriteInt( &len );
			pSave->WriteString( pMaterialName );
		}

		void Restore( const SaveRestoreFieldInfo_t &fieldInfo, IRestore *pRestore ) override
		{
			char nameBuf[1024];
			nameBuf[0] = 0;
			const int nameLen = pRestore->ReadInt();
			pRestore->ReadString( nameBuf, sizeof( nameBuf ), nameLen );
			int *pMaterialIndex = (int *)fieldInfo.pField;
			if ( !nameBuf[0] )
			{
				*pMaterialIndex = -1;
				return;
			}
			*pMaterialIndex = g_JoltSurfaceProps.GetSurfaceIndex( nameBuf );
			if ( *pMaterialIndex < 0 )
				*pMaterialIndex = 0;
		}

		bool IsEmpty( const SaveRestoreFieldInfo_t &fieldInfo ) override
		{
			return *( (const int *)fieldInfo.pField ) == 0;
		}

		void MakeEmpty( const SaveRestoreFieldInfo_t &fieldInfo ) override
		{
			*( (int *)fieldInfo.pField ) = 0;
		}
	};

	CJoltVehicleMaterialIndexOps s_VehicleMaterialIndexOps;
}

BEGIN_SIMPLE_DATADESC( vehicle_operatingparams_t )
	DEFINE_FIELD( speed,				FIELD_FLOAT ),
	DEFINE_FIELD( engineRPM,			FIELD_FLOAT ),
	DEFINE_FIELD( gear,					FIELD_INTEGER ),
	DEFINE_FIELD( boostDelay,			FIELD_FLOAT ),
	DEFINE_FIELD( boostTimeLeft,		FIELD_INTEGER ),
	DEFINE_FIELD( skidSpeed,			FIELD_FLOAT ),
	DEFINE_CUSTOM_FIELD( skidMaterial,	&s_VehicleMaterialIndexOps ),
	DEFINE_FIELD( steeringAngle,		FIELD_FLOAT ),
	DEFINE_FIELD( wheelsInContact,		FIELD_INTEGER ),
	DEFINE_FIELD( wheelsNotInContact,	FIELD_INTEGER ),
	DEFINE_FIELD( isTorqueBoosting,		FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_bodyparams_t )
	DEFINE_FIELD( massCenterOverride,	FIELD_VECTOR ),
	DEFINE_FIELD( massOverride,			FIELD_FLOAT ),
	DEFINE_FIELD( addGravity,			FIELD_FLOAT ),
	DEFINE_FIELD( maxAngularVelocity,	FIELD_FLOAT ),
	DEFINE_FIELD( tiltForce,			FIELD_FLOAT ),
	DEFINE_FIELD( tiltForceHeight,		FIELD_FLOAT ),
	DEFINE_FIELD( counterTorqueFactor,	FIELD_FLOAT ),
	DEFINE_FIELD( keepUprightTorque,	FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_wheelparams_t )
	DEFINE_FIELD( radius,					FIELD_FLOAT ),
	DEFINE_FIELD( mass,						FIELD_FLOAT ),
	DEFINE_FIELD( inertia,					FIELD_FLOAT ),
	DEFINE_FIELD( damping,					FIELD_FLOAT ),
	DEFINE_FIELD( rotdamping,				FIELD_FLOAT ),
	DEFINE_FIELD( frictionScale,			FIELD_FLOAT ),
	DEFINE_CUSTOM_FIELD( materialIndex,		&s_VehicleMaterialIndexOps ),
	DEFINE_CUSTOM_FIELD( brakeMaterialIndex,	&s_VehicleMaterialIndexOps ),
	DEFINE_CUSTOM_FIELD( skidMaterialIndex,	&s_VehicleMaterialIndexOps ),
	DEFINE_FIELD( springAdditionalLength,	FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_suspensionparams_t )
	DEFINE_FIELD( springConstant,			FIELD_FLOAT ),
	DEFINE_FIELD( springDamping,			FIELD_FLOAT ),
	DEFINE_FIELD( stabilizerConstant,		FIELD_FLOAT ),
	DEFINE_FIELD( springDampingCompression,	FIELD_FLOAT ),
	DEFINE_FIELD( maxBodyForce,				FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_axleparams_t )
	DEFINE_FIELD( offset,				FIELD_VECTOR ),
	DEFINE_FIELD( wheelOffset,			FIELD_VECTOR ),
	DEFINE_FIELD( raytraceCenterOffset,	FIELD_VECTOR ),
	DEFINE_FIELD( raytraceOffset,		FIELD_VECTOR ),
	DEFINE_EMBEDDED( wheels ),
	DEFINE_EMBEDDED( suspension ),
	DEFINE_FIELD( torqueFactor,			FIELD_FLOAT ),
	DEFINE_FIELD( brakeFactor,			FIELD_FLOAT ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_steeringparams_t )
	DEFINE_FIELD( degreesSlow,						FIELD_FLOAT ),
	DEFINE_FIELD( degreesFast,						FIELD_FLOAT ),
	DEFINE_FIELD( degreesBoost,						FIELD_FLOAT ),
	DEFINE_FIELD( steeringRateSlow,					FIELD_FLOAT ),
	DEFINE_FIELD( steeringRateFast,					FIELD_FLOAT ),
	DEFINE_FIELD( steeringRestRateSlow,				FIELD_FLOAT ),
	DEFINE_FIELD( steeringRestRateFast,				FIELD_FLOAT ),
	DEFINE_FIELD( throttleSteeringRestRateFactor,	FIELD_FLOAT ),
	DEFINE_FIELD( boostSteeringRestRateFactor,		FIELD_FLOAT ),
	DEFINE_FIELD( boostSteeringRateFactor,			FIELD_FLOAT ),
	DEFINE_FIELD( steeringExponent,					FIELD_FLOAT ),
	DEFINE_FIELD( speedSlow,						FIELD_FLOAT ),
	DEFINE_FIELD( speedFast,						FIELD_FLOAT ),
	DEFINE_FIELD( turnThrottleReduceSlow,			FIELD_FLOAT ),
	DEFINE_FIELD( turnThrottleReduceFast,			FIELD_FLOAT ),
	DEFINE_FIELD( powerSlideAccel,					FIELD_FLOAT ),
	DEFINE_FIELD( brakeSteeringRateFactor,			FIELD_FLOAT ),
	DEFINE_FIELD( isSkidAllowed,					FIELD_BOOLEAN ),
	DEFINE_FIELD( dustCloud,						FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicle_engineparams_t )
	DEFINE_FIELD( horsepower,			FIELD_FLOAT ),
	DEFINE_FIELD( maxSpeed,				FIELD_FLOAT ),
	DEFINE_FIELD( maxRevSpeed,			FIELD_FLOAT ),
	DEFINE_FIELD( maxRPM,				FIELD_FLOAT ),
	DEFINE_FIELD( axleRatio,			FIELD_FLOAT ),
	DEFINE_FIELD( throttleTime,			FIELD_FLOAT ),
	DEFINE_FIELD( isAutoTransmission,	FIELD_BOOLEAN ),
	DEFINE_FIELD( gearCount,			FIELD_INTEGER ),
	DEFINE_AUTO_ARRAY( gearRatio,		FIELD_FLOAT ),
	DEFINE_FIELD( shiftUpRPM,			FIELD_FLOAT ),
	DEFINE_FIELD( shiftDownRPM,			FIELD_FLOAT ),
	DEFINE_FIELD( boostForce,			FIELD_FLOAT ),
	DEFINE_FIELD( boostDuration,		FIELD_FLOAT ),
	DEFINE_FIELD( boostDelay,			FIELD_FLOAT ),
	DEFINE_FIELD( boostMaxSpeed,		FIELD_FLOAT ),
	DEFINE_FIELD( autobrakeSpeedGain,	FIELD_FLOAT ),
	DEFINE_FIELD( autobrakeSpeedFactor,	FIELD_FLOAT ),
	DEFINE_FIELD( torqueBoost,			FIELD_BOOLEAN ),
END_DATADESC()

BEGIN_SIMPLE_DATADESC( vehicleparams_t )
	DEFINE_FIELD( axleCount,		FIELD_INTEGER ),
	DEFINE_FIELD( wheelsPerAxle,	FIELD_INTEGER ),
	DEFINE_EMBEDDED( body ),
	DEFINE_EMBEDDED_AUTO_ARRAY( axles ),
	DEFINE_EMBEDDED( engine ),
	DEFINE_EMBEDDED( steering ),
END_DATADESC()

//=============================================================================
// Shared helpers (also used by physics_airboat.cpp through local extern
// declarations - not part of the shared headers).
//=============================================================================
static constexpr float kMphToMetersPerSecond	= 0.44707f;
static constexpr float kThrottleOpposingForceEpsilon = 5.0f;	// in/s (IVP THROTTLE_OPPOSING_FORCE_EPSILON)

static inline float MphToGameVel( float mph )	{ return mph * kMphToMetersPerSecond * kMetersToInches; }
static inline float GameVelToMph( float ins )	{ return ins * kInchesToMeters / kMphToMetersPerSecond; }

// IVP CVehicleController::CalcSteering. speedMph is the absolute speed in mph.
float JoltVehicleCalcSteering( const vehicleparams_t &params, float speedMph, float steering, bool bAnalog )
{
	const vehicle_steeringparams_t &s = params.steering;
	float degrees = RemapValClamped( speedMph, s.speedSlow, s.speedFast, s.degreesSlow, s.degreesFast );
	const float speedGame = MphToGameVel( speedMph );
	if ( speedGame > params.engine.maxSpeed )
	{
		degrees = RemapValClamped( speedGame, params.engine.maxSpeed, params.engine.boostMaxSpeed, s.degreesFast, s.degreesBoost );
	}
	if ( s.steeringExponent != 0 )
	{
		const float sign = steering < 0 ? -1.0f : 1.0f;
		const float absSteering = fabsf( steering );
		if ( bAnalog )
		{
			// analog steering is directly mapped (exponent hardcoded to 2 like IVP), clamped to the cone
			const float output = absSteering * absSteering * sign * s.degreesSlow;
			return clamp( output, -degrees, degrees );
		}
		return powf( absSteering, s.steeringExponent ) * sign * degrees;
	}
	return steering * degrees;
}

// Moves a wheel proxy object (kinematic, no collisions) to a pose.
void JoltVehicleSyncWheelProxy( CJoltEnvironment *pEnv, CJoltObject *pWheel, JPH::RVec3Arg position, JPH::QuatArg rotation,
	JPH::Vec3Arg linearVelocity, JPH::Vec3Arg angularVelocity, bool bVehicleActive )
{
	if ( !pEnv || !pWheel || pWheel->IsMarkedForDelete() || !pWheel->GetBody() )
		return;

	JPH::BodyInterface &bi = pEnv->GetBodyInterface();
	const JPH::BodyID id = pWheel->GetBodyID();

	// Game code may toggle EnableMotion on the wheels (CFourWheelVehiclePhysics
	// Enable/DisableMotion); a dynamic proxy would fall, so keep it kinematic.
	// A static (motion disabled) proxy is only teleported.
	const JPH::EMotionType motion = bi.GetMotionType( id );
	if ( motion == JPH::EMotionType::Dynamic )
	{
		bi.SetMotionType( id, JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate );
	}

	if ( motion == JPH::EMotionType::Static )
	{
		bi.SetPositionAndRotation( id, position, rotation.Normalized(), JPH::EActivation::DontActivate );
		return;
	}

	bi.SetPositionRotationAndVelocity( id, position, rotation.Normalized(),
		bVehicleActive ? linearVelocity : JPH::Vec3::sZero(),
		bVehicleActive ? angularVelocity : JPH::Vec3::sZero() );

	// Mirror the sleep state of the vehicle body so VPhysicsUpdate runs on the
	// wheels exactly while the vehicle moves (pose parameters).
	const bool bWheelActive = bi.IsActive( id );
	if ( bVehicleActive && !bWheelActive )
		bi.ActivateBody( id );
	else if ( !bVehicleActive && bWheelActive )
		bi.DeactivateBody( id );
}

namespace
{
	enum
	{
		FVEHICLE_THROTTLE_STOPPED	= 0x00000001,
		FVEHICLE_HANDBRAKE_ON		= 0x00000002,
	};

	struct WheelCache_t
	{
		bool	bContact = false;
		Vector	contactPoint = vec3_origin;		// world, inches
		Vector	wheelCenter = vec3_origin;		// world, inches
		int		surfaceProps = 0;
		float	slipSpeed = 0.0f;				// in/s, wheel surface vs ground at the contact
	};

	// Ground filter for the wheel collision tester. Runs on Jolt worker
	// threads during PhysicsSystem::Update (VehicleConstraint::OnStep).
	class CJoltVehicleBodyFilter final : public JPH::BodyFilter
	{
	public:
		CJoltVehicleBodyFilter( CJoltEnvironment *pEnv, CJoltObject *pVehicle ) : m_pEnv( pEnv ), m_pVehicle( pVehicle ) {}

		bool ShouldCollide( const JPH::BodyID &inBodyID ) const override
		{
			return !m_pVehicle || inBodyID != m_pVehicle->GetBodyID();
		}

		bool ShouldCollideLocked( const JPH::Body &inBody ) const override
		{
			if ( inBody.IsSensor() )
				return false;
			CJoltObject *pOther = JoltObjectFromBody( inBody );
			if ( !pOther || !m_pVehicle || !m_pEnv )
				return true;
			if ( pOther == m_pVehicle || pOther->IsMarkedForDelete() )
				return false;
			if ( pOther->CallbackFlags() & CALLBACK_IS_VEHICLE_WHEEL )
				return false;
			if ( m_pEnv->IsCollisionPairDisabled( m_pVehicle, pOther ) )
				return false;
			// Game collision rules (passengers, debris, ...). Takes the solver mutex.
			return m_pEnv->ShouldCollide( m_pVehicle, pOther );
		}

		CJoltEnvironment	*m_pEnv;
		CJoltObject			*m_pVehicle;
	};

	// Per-controller state that has no slot in the shared class declaration.
	struct CarState_t
	{
		// Derived from params / body (Init)
		float	torqueScale = 1.0f;
		float	wheelRadius = 0.0f;			// m, largest wheel
		float	bodyMass = 1.0f;			// kg
		float	totalWheelMass = 0.0f;		// kg
		float	gravity = 9.81f;			// m/s^2
		float	baseEngineTorque = 0.0f;	// Nm (IVP equivalent at boostFactor 0.5)
		float	maxSteerDeg = 0.0f;
		float	suspensionMinLength[VEHICLE_MAX_WHEEL_COUNT] = {};	// m

		// Driver state computed in Update, applied in PreStep
		float	forwardInput = 0.0f;
		float	rightInput = 0.0f;
		float	brakeInput = 0.0f;
		float	handBrakeInput = 0.0f;
		float	frontSlideAccel = 0.0f;		// m/s^2
		float	rearSlideAccel = 0.0f;
		float	boosterThrust = 0.0f;		// g multiples, 0 = no force booster
		bool	bTiltDownforce = false;
		int		vehicleFlags = 0;
		unsigned int tireType = VEHICLE_TIRE_NORMAL;

		float			wheelFriction[VEHICLE_MAX_WHEEL_COUNT];	// IVP friction_of_wheel (raycast cars)
		WheelCache_t	wheels[VEHICLE_MAX_WHEEL_COUNT];

		CJoltVehicleBodyFilter	*pBodyFilter = nullptr;	// owned

		CarState_t()
		{
			for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
				wheelFriction[i] = 1.0f;
		}
		~CarState_t()	{ ResetBodyFilter(); }
		void ResetBodyFilter( CJoltVehicleBodyFilter *pNew = nullptr )	{ delete pBodyFilter; pBodyFilter = pNew; }
	};

	// Main thread only (all IPhysicsVehicleController entry points are).
	std::unordered_map< const CJoltVehicleController *, CarState_t * > s_carStates;

	CarState_t &GetCarState( const CJoltVehicleController *pController )
	{
		CarState_t *&p = s_carStates[pController];
		if ( !p )
			p = new CarState_t;
		return *p;
	}

	void ReleaseCarState( const CJoltVehicleController *pController )
	{
		auto it = s_carStates.find( pController );
		if ( it == s_carStates.end() )
			return;
		delete it->second;
		s_carStates.erase( it );
	}

	void RemoveVehicleConstraint( CJoltEnvironment *pEnv, JPH::Ref<JPH::VehicleConstraint> &pConstraint )
	{
		if ( !pConstraint )
			return;
		if ( pEnv )
		{
			JPH::PhysicsSystem &ps = pEnv->GetPhysicsSystem();
			ps.RemoveStepListener( pConstraint.GetPtr() );
			ps.RemoveConstraint( pConstraint.GetPtr() );
		}
		pConstraint = nullptr;
	}

	inline bool IsAirboatType( unsigned int nType )
	{
		return nType == VEHICLE_TYPE_AIRBOAT_RAYCAST || nType == VEHICLE_TYPE_JETSKI_RAYCAST;
	}

	inline JPH::WheeledVehicleController *GetWheeledController( JPH::VehicleConstraint *pConstraint )
	{
		return pConstraint ? static_cast<JPH::WheeledVehicleController *>( pConstraint->GetController() ) : nullptr;
	}

	// Surfaceprop at a Jolt contact (sub-shape material first, then the object's material).
	int SurfacePropsForContact( CJoltEnvironment *pEnv, const JPH::BodyID &bodyID, const JPH::SubShapeID &subShape )
	{
		int surface = 0;
		JPH::BodyLockRead lock( pEnv->GetPhysicsSystem().GetBodyLockInterfaceNoLock(), bodyID );
		if ( lock.Succeeded() )
		{
			const JPH::Body &body = lock.GetBody();
			surface = JoltGetSurfaceIndex( body.GetShape()->GetMaterial( subShape ) );
			if ( surface < 0 )
			{
				const CJoltObject *pObject = JoltObjectFromBody( body );
				surface = pObject ? pObject->GetMaterialIndexInternal() : 0;
			}
		}
		if ( surface == MATERIAL_INDEX_SHADOW )
			surface = g_JoltSurfaceProps.GetReservedFallBack( surface );
		return surface < 0 ? 0 : surface;
	}
}

//=============================================================================
// Factory
//=============================================================================
IPhysicsVehicleController *CreateJoltVehicleController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace )
{
	if ( !pEnv || !pBody )
		return nullptr;

	CJoltVehicleController *pController;
	if ( IsAirboatType( nVehicleType ) )
		pController = new CJoltAirboatController( pEnv, pBody, params, nVehicleType, pGameTrace );
	else
		pController = new CJoltVehicleController( pEnv, pBody, params, nVehicleType, pGameTrace );

	if ( !pController->Init() )
	{
		Warning( "vphysics_jolt: failed to create vehicle controller (type %u)\n", nVehicleType );
		delete pController;
		return nullptr;
	}
	return pController;
}

// IVP ShouldOverrideWheelContactFriction: a wheel only gets friction inside a
// 15 degree cone around its rolling surface (not on its side faces).
bool JoltShouldOverrideWheelContactFriction( float *pFrictionOut, const CJoltObject *pObject0, const CJoltObject *pObject1, const Vector &surfaceNormal )
{
	const CJoltObject *pWheel = nullptr;
	if ( pObject0 && ( pObject0->CallbackFlags() & CALLBACK_IS_VEHICLE_WHEEL ) )
		pWheel = pObject0;
	else if ( pObject1 && ( pObject1->CallbackFlags() & CALLBACK_IS_VEHICLE_WHEEL ) )
		pWheel = pObject1;
	if ( !pWheel || !pWheel->GetBody() )
		return false;

	if ( surfaceNormal.LengthSqr() < 1e-4f )
		return false;

	// Body rotation is stable for the duration of the step (read only here).
	const JPH::Vec3 normalLocal = pWheel->GetBody()->GetRotation().InverseRotate( SourceToJoltDirection( surfaceNormal ) );
	if ( fabsf( normalLocal.GetX() ) > 0.2588f )	// 15 degree wheel cone (axle = local X)
	{
		if ( pFrictionOut )
			*pFrictionOut = 0.0f;
		return true;
	}
	return false;
}

//=============================================================================
// Construction / destruction
//=============================================================================
CJoltVehicleController::CJoltVehicleController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace )
	: m_pEnv( pEnv ), m_pBody( pBody ), m_pGameTrace( pGameTrace ), m_nVehicleType( nVehicleType ), m_vehicleParams( params )
{
	memset( &m_operatingParams, 0, sizeof( m_operatingParams ) );
	memset( &m_controls, 0, sizeof( m_controls ) );
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
		m_pWheels[i] = nullptr;

	m_vehicleParams.axleCount = clamp( m_vehicleParams.axleCount, 0, VEHICLE_MAX_AXLE_COUNT );
	m_vehicleParams.wheelsPerAxle = clamp( m_vehicleParams.wheelsPerAxle, 0, 2 );
	m_vehicleParams.engine.gearCount = clamp( m_vehicleParams.engine.gearCount, 0, VEHICLE_MAX_GEAR_COUNT );
	m_wheelCount = Min( m_vehicleParams.axleCount * m_vehicleParams.wheelsPerAxle, (int)VEHICLE_MAX_WHEEL_COUNT );

	GetCarState( this );
	// mph -> in/s and torque normalization (IVP InitVehicleData).
	VehicleDataReload();
}

CJoltVehicleController::~CJoltVehicleController()
{
	RemoveVehicleConstraint( m_pEnv, m_pVehicleConstraint );
	m_pCollisionTester = nullptr;
	DestroyWheelProxies();
	ReleaseCarState( this );
}

//=============================================================================
// Wheel proxies
//=============================================================================
void CJoltVehicleController::CreateWheelProxies()
{
	if ( !m_pEnv || !m_pBody )
		return;

	Vector bodyPosition;
	QAngle bodyAngles;
	m_pBody->GetPosition( &bodyPosition, &bodyAngles );
	matrix3x4_t bodyMatrix;
	AngleMatrix( bodyAngles, bodyPosition, bodyMatrix );

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();

	int wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		for ( int w = 0; w < m_vehicleParams.wheelsPerAxle; ++w, ++wheelIndex )
		{
			if ( wheelIndex >= VEHICLE_MAX_WHEEL_COUNT )
				return;

			// Restored / already created (IVP CreateWheel save-load hack).
			if ( m_pWheels[wheelIndex] )
			{
				m_pWheels[wheelIndex]->AddCallbackFlags( CALLBACK_IS_VEHICLE_WHEEL );
				continue;
			}

			// BUGBUG (IVP): only works with 2 wheels per axle. Odd = +wheelOffset (right).
			Vector position = axle.offset;
			if ( wheelIndex & 1 )
				position += axle.wheelOffset;
			else
				position -= axle.wheelOffset;

			Vector wheelPositionWorld;
			VectorTransform( position, bodyMatrix, wheelPositionWorld );

			const float radius = Max( axle.wheels.radius, 1.0f );

			objectparams_t params;
			memset( &params, 0, sizeof( params ) );
			params.damping = axle.wheels.damping;
			params.rotdamping = axle.wheels.rotdamping;
			params.dragCoefficient = 0;
			params.enableCollisions = false;
			params.inertia = axle.wheels.inertia > 0.0f ? axle.wheels.inertia : 1.0f;
			params.mass = axle.wheels.mass > 0.0f ? axle.wheels.mass : 1.0f;
			params.pGameData = m_pBody->GetGameData();
			params.pName = "VehicleWheel";
			params.rotInertiaLimit = 0;
			params.massCenterOverride = nullptr;
			params.volume = ( 4.0f / 3.0f ) * M_PI_F * radius * radius * radius;

			CJoltObject *pWheel = CreateJoltSphere( m_pEnv, radius, axle.wheels.materialIndex, wheelPositionWorld, bodyAngles, &params, false );
			if ( !pWheel )
				continue;

			// IVP cleared all callbacks of the wheels and copied the body's game flags.
			pWheel->SetCallbackFlags( 0 );
			pWheel->SetGameFlags( m_pBody->GetGameFlags() );
			pWheel->AddCallbackFlags( CALLBACK_IS_VEHICLE_WHEEL );

			// Proxy: never simulated, positioned from the Jolt wheel state.
			if ( pWheel->GetBody() )
			{
				bi.SetMotionType( pWheel->GetBodyID(), JPH::EMotionType::Kinematic, JPH::EActivation::DontActivate );
				bi.SetGravityFactor( pWheel->GetBodyID(), 0.0f );
			}

			m_pWheels[wheelIndex] = pWheel;
		}
	}
}

void CJoltVehicleController::DestroyWheelProxies()
{
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
	{
		CJoltObject *pWheel = m_pWheels[i];
		m_pWheels[i] = nullptr;		// before DestroyObject: it re-enters OnObjectDestroyed
		if ( pWheel && m_pEnv )
			m_pEnv->DestroyObject( pWheel );
	}
}

void CJoltVehicleController::OnObjectDestroyed( CJoltObject *pObject )
{
	if ( !pObject )
		return;

	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
	{
		if ( m_pWheels[i] == pObject )
			m_pWheels[i] = nullptr;
	}

	if ( pObject == m_pBody )
	{
		// IVP event_object_deleted -> ShutdownCarSystem. The constraint references
		// the Jolt body, so it must go before the body does.
		RemoveVehicleConstraint( m_pEnv, m_pVehicleConstraint );
		m_pCollisionTester = nullptr;
		m_pBody = nullptr;
		GetCarState( this ).ResetBodyFilter();
		DestroyWheelProxies();
	}
}

//=============================================================================
// Init: Jolt vehicle constraint from vehicleparams_t
//=============================================================================
bool CJoltVehicleController::Init()
{
	if ( !m_pEnv || !m_pBody || !m_pBody->GetBody() || m_wheelCount <= 0 )
		return false;

	CarState_t &st = GetCarState( this );
	JPH::PhysicsSystem &ps = m_pEnv->GetPhysicsSystem();
	JPH::Body *pJoltBody = m_pBody->GetBody();

	if ( pJoltBody->GetMotionType() != JPH::EMotionType::Dynamic && pJoltBody->CanBeKinematicOrDynamic() )
		m_pEnv->GetBodyInterface().SetMotionType( m_pBody->GetBodyID(), JPH::EMotionType::Dynamic, JPH::EActivation::DontActivate );
	if ( pJoltBody->IsStatic() )
		return false;

	// Body / environment constants (IVP InitCarSystem).
	st.bodyMass = Max( m_pBody->GetMass(), 1.0f );
	Vector gravity;
	m_pEnv->GetGravity( &gravity );
	st.gravity = SourceToJoltDistance( gravity.Length() );

	CreateWheelProxies();

	// Wheel radius / mass totals (IVP InitCarSystemWheels).
	st.wheelRadius = 0.0f;
	st.totalWheelMass = 0.0f;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		st.wheelRadius = Max( st.wheelRadius, SourceToJoltDistance( axle.wheels.radius ) );
		st.totalWheelMass += axle.wheels.mass * m_vehicleParams.wheelsPerAxle;
	}
	st.wheelRadius = Max( st.wheelRadius, 0.01f );

	const vehicle_engineparams_t &engine = m_vehicleParams.engine;
	st.maxSteerDeg = Max( Max( fabsf( m_vehicleParams.steering.degreesSlow ), fabsf( m_vehicleParams.steering.degreesFast ) ), fabsf( m_vehicleParams.steering.degreesBoost ) );
	st.maxSteerDeg = clamp( st.maxSteerDeg, 1.0f, 89.0f );

	// IVP: wheel_force = hp * 745 * 60 * gear * axle / ( maxRPM * r * 2pi ), each
	// wheel gets 0.5 * force * axleFactor * r. Summed over the wheels that is an
	// engine torque of hp * 745 * 60 / ( maxRPM * 2pi ) through gear * axleRatio.
	const float maxRPM = Max( engine.maxRPM, 100.0f );
	st.baseEngineTorque = Max( engine.horsepower, 0.0f ) * ( 745.0f * 60.0f ) / ( maxRPM * 2.0f * M_PI_F );

	//----------------------------------------------------------------------
	// Vehicle constraint settings
	//----------------------------------------------------------------------
	JPH::VehicleConstraintSettings settings;
	settings.mUp = JPH::Vec3( 0, 0, 1 );
	settings.mForward = JPH::Vec3( 0, 1, 0 );
	settings.mMaxPitchRollAngle = JPH::JPH_PI;

	const float brakeWeight = 0.5f * st.gravity * ( st.bodyMass + st.totalWheelMass );

	int wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		const float radius = Max( SourceToJoltDistance( axle.wheels.radius ), 0.01f );
		const float wheelMass = axle.wheels.mass > 0.0f ? axle.wheels.mass : 20.0f;
		const float inertiaScale = axle.wheels.inertia > 0.0f ? axle.wheels.inertia : 1.0f;

		// Pose parameter 0 (the attachment) is the top of the travel and
		// springAdditionalLength the droop (CFourWheelVehiclePhysics::ParseVehicleScript).
		const float travel = Max( SourceToJoltDistance( axle.wheels.springAdditionalLength ), SourceToJoltDistance( 2.0f ) );
		const float compressionRoom = 0.2f * travel;

		for ( int w = 0; w < m_vehicleParams.wheelsPerAxle; ++w, ++wheelIndex )
		{
			Vector position = axle.offset;
			if ( wheelIndex & 1 )
				position += axle.wheelOffset;
			else
				position -= axle.wheelOffset;

			JPH::WheelSettingsWV *pWheel = new JPH::WheelSettingsWV;
			pWheel->mPosition = SourceToJoltPosition( position ) + JPH::Vec3( 0, 0, compressionRoom );
			// IVP applied the spring force at the wheel hardpoint, not at the
			// raised ray start: use the resting wheel centre (lower roll moment).
			pWheel->mEnableSuspensionForcePoint = true;
			pWheel->mSuspensionForcePoint = SourceToJoltPosition( position );
			pWheel->mSuspensionDirection = JPH::Vec3( 0, 0, -1 );
			pWheel->mSteeringAxis = JPH::Vec3( 0, 0, 1 );
			pWheel->mWheelUp = JPH::Vec3( 0, 0, 1 );
			pWheel->mWheelForward = JPH::Vec3( 0, 1, 0 );
			pWheel->mSuspensionMinLength = 0.0f;
			pWheel->mSuspensionMaxLength = compressionRoom + travel;
			pWheel->mSuspensionPreloadLength = 0.0f;
			st.suspensionMinLength[wheelIndex] = 0.0f;

			// IVP spring/damper constants are per unit of body mass.
			const float damping = axle.suspension.springDampingCompression > 0.0f
				? 0.5f * ( axle.suspension.springDamping + axle.suspension.springDampingCompression )
				: axle.suspension.springDamping;
			pWheel->mSuspensionSpring.mMode = JPH::ESpringMode::StiffnessAndDamping;
			pWheel->mSuspensionSpring.mStiffness = Max( axle.suspension.springConstant * st.bodyMass, 1.0f );
			pWheel->mSuspensionSpring.mDamping = Max( damping * st.bodyMass, 0.0f );

			pWheel->mRadius = radius;
			pWheel->mWidth = Max( radius * 0.6f, 0.05f );
			pWheel->mInertia = Max( 0.5f * wheelMass * radius * radius * inertiaScale, 0.01f );
			pWheel->mAngularDamping = Max( axle.wheels.rotdamping, 0.0f );
			// IVP steers the first axle only.
			pWheel->mMaxSteerAngle = ( iAxle == 0 ) ? DEG2RAD( st.maxSteerDeg ) : 0.0f;

			// IVP brake torque per wheel at brake 1.0: 0.5 * g * (body + wheels) * brakeFactor * r.
			pWheel->mMaxBrakeTorque = Max( brakeWeight * axle.brakeFactor * radius, 0.0f );
			// IVP fix_wheel locks every wheel (handbrake, opposing throttle).
			pWheel->mMaxHandBrakeTorque = Max( 4.0f * st.gravity * ( st.bodyMass + st.totalWheelMass ) * radius / Max( m_wheelCount, 1 ), 100.0f );

			settings.mWheels.push_back( pWheel );
		}

		// Stabilizer -> anti-roll bar.
		if ( m_vehicleParams.wheelsPerAxle == 2 && axle.suspension.stabilizerConstant > 0.0f )
		{
			JPH::VehicleAntiRollBar bar;
			bar.mLeftWheel = wheelIndex - 2;
			bar.mRightWheel = wheelIndex - 1;
			bar.mStiffness = axle.suspension.stabilizerConstant * st.bodyMass;
			settings.mAntiRollBars.push_back( bar );
		}
	}

	//----------------------------------------------------------------------
	// Engine / transmission / differentials
	//----------------------------------------------------------------------
	JPH::WheeledVehicleControllerSettings *pControllerSettings = new JPH::WheeledVehicleControllerSettings;
	JPH::VehicleEngineSettings &es = pControllerSettings->mEngine;
	es.mMaxTorque = Max( st.baseEngineTorque, 1.0f );
	es.mMaxRPM = maxRPM;
	es.mMinRPM = Min( 1000.0f, 0.2f * maxRPM );
	es.mNormalizedTorque.Clear();	// IVP: flat torque up to the redline
	es.mNormalizedTorque.AddPoint( 0.0f, 1.0f );
	es.mNormalizedTorque.AddPoint( 1.0f, 1.0f );

	JPH::VehicleTransmissionSettings &ts = pControllerSettings->mTransmission;
	ts.mMode = engine.isAutoTransmission ? JPH::ETransmissionMode::Auto : JPH::ETransmissionMode::Manual;
	ts.mGearRatios.clear();
	for ( int g = 0; g < engine.gearCount; ++g )
		ts.mGearRatios.push_back( engine.gearRatio[g] > 0.0f ? engine.gearRatio[g] : 1.0f );
	if ( ts.mGearRatios.empty() )
		ts.mGearRatios.push_back( 1.0f );
	ts.mReverseGearRatios.clear();
	ts.mReverseGearRatios.push_back( -ts.mGearRatios[0] );
	// IVP shifts instantly at fixed RPM limits.
	ts.mShiftUpRPM = engine.shiftUpRPM > 0.0f ? engine.shiftUpRPM : 0.8f * maxRPM;
	ts.mShiftDownRPM = engine.shiftDownRPM > 0.0f ? engine.shiftDownRPM : 0.4f * maxRPM;
	if ( ts.mShiftDownRPM >= ts.mShiftUpRPM )
		ts.mShiftDownRPM = 0.5f * ts.mShiftUpRPM;
	ts.mSwitchTime = 0.05f;
	ts.mClutchReleaseTime = 0.05f;
	ts.mSwitchLatency = 0.1f;

	const float axleRatio = engine.axleRatio > 0.0f ? engine.axleRatio : 1.0f;
	pControllerSettings->mDifferentials.clear();
	wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		const float axleFactor = axle.torqueFactor * st.torqueScale;
		if ( axleFactor > 0.0f )
		{
			JPH::VehicleDifferentialSettings diff;
			diff.mLeftWheel = wheelIndex;
			diff.mRightWheel = ( m_vehicleParams.wheelsPerAxle > 1 ) ? wheelIndex + 1 : -1;
			diff.mDifferentialRatio = axleRatio;
			diff.mLeftRightSplit = 0.5f;
			diff.mEngineTorqueRatio = axleFactor;
			pControllerSettings->mDifferentials.push_back( diff );
		}
		wheelIndex += m_vehicleParams.wheelsPerAxle;
	}
	settings.mController = pControllerSettings;

	// Rebuild (VehicleDataReload) keeps the proxies.
	RemoveVehicleConstraint( m_pEnv, m_pVehicleConstraint );

	m_pVehicleConstraint = new JPH::VehicleConstraint( *pJoltBody, settings );

	// The old tester (rebuild) referenced the old filter: drop it first.
	m_pCollisionTester = nullptr;
	st.ResetBodyFilter( new CJoltVehicleBodyFilter( m_pEnv, m_pBody ) );
	JPH::VehicleCollisionTesterRay *pTester = new JPH::VehicleCollisionTesterRay( pJoltBody->GetObjectLayer(), JPH::Vec3( 0, 0, 1 ), DEG2RAD( 80.0f ) );
	pTester->SetBodyFilter( st.pBodyFilter );
	m_pCollisionTester = pTester;
	m_pVehicleConstraint->SetVehicleCollisionTester( m_pCollisionTester.GetPtr() );

	// Tire friction: surfaceprops product (IVP material rules), times the IVP
	// friction_of_wheel for raycast cars. Called on worker threads.
	const bool bRaycastCar = ( m_nVehicleType == VEHICLE_TYPE_CAR_RAYCAST );
	m_pVehicleConstraint->SetCombineFriction( [this, bRaycastCar]( JPH::uint inWheelIndex, float &ioLongitudinalFriction, float &ioLateralFriction, const JPH::Body &inBody2, const JPH::SubShapeID &inSubShapeID2 )
	{
		int ground = JoltGetSurfaceIndex( inBody2.GetShape()->GetMaterial( inSubShapeID2 ) );
		if ( ground < 0 )
		{
			const CJoltObject *pGround = JoltObjectFromBody( inBody2 );
			ground = pGround ? pGround->GetMaterialIndexInternal() : 0;
		}
		int tire = 0;
		const CJoltObject *pWheel = ( inWheelIndex < (JPH::uint)VEHICLE_MAX_WHEEL_COUNT ) ? m_pWheels[inWheelIndex] : nullptr;
		if ( pWheel )
			tire = pWheel->GetMaterialIndexInternal();
		float friction = g_JoltSurfaceProps.GetCombinedFriction( tire, ground );
		if ( bRaycastCar )
		{
			auto it = s_carStates.find( this );
			if ( it != s_carStates.end() && it->second && inWheelIndex < (JPH::uint)VEHICLE_MAX_WHEEL_COUNT )
				friction *= it->second->wheelFriction[inWheelIndex];
		}
		ioLongitudinalFriction *= friction;
		ioLateralFriction *= friction;
	} );

	ps.AddConstraint( m_pVehicleConstraint.GetPtr() );
	ps.AddStepListener( m_pVehicleConstraint.GetPtr() );

	// Initial friction scale per wheel (IVP friction_of_wheel).
	wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		for ( int w = 0; w < m_vehicleParams.wheelsPerAxle && wheelIndex < VEHICLE_MAX_WHEEL_COUNT; ++w, ++wheelIndex )
			st.wheelFriction[wheelIndex] = m_vehicleParams.axles[iAxle].wheels.frictionScale > 0.0f ? m_vehicleParams.axles[iAxle].wheels.frictionScale : 1.0f;
	}

	// Place the proxies right away.
	PostStep( 0.0f );
	return true;
}

void CJoltVehicleController::VehicleDataReload()
{
	CarState_t &st = GetCarState( this );

	// compute torque normalization factor
	st.torqueScale = 1.0f;
	float totalTorqueDistribution = 0.0f;
	for ( int i = 0; i < m_vehicleParams.axleCount; ++i )
		totalTorqueDistribution += m_vehicleParams.axles[i].torqueFactor;
	if ( totalTorqueDistribution > 0.0f )
		st.torqueScale /= totalTorqueDistribution;

	// input speed is in miles/hour. Convert to in/s
	m_vehicleParams.engine.maxSpeed = MphToGameVel( m_vehicleParams.engine.maxSpeed );
	m_vehicleParams.engine.maxRevSpeed = MphToGameVel( m_vehicleParams.engine.maxRevSpeed );
	m_vehicleParams.engine.boostMaxSpeed = MphToGameVel( m_vehicleParams.engine.boostMaxSpeed );

	// Already built (debug script reload): rebuild the Jolt side from the new data.
	bool bBuilt = ( m_pVehicleConstraint != nullptr );
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT && !bBuilt; ++i )
		bBuilt = ( m_pWheels[i] != nullptr );
	if ( bBuilt && m_pBody )
		Init();
}

//=============================================================================
// Accessors
//=============================================================================
IPhysicsObject *CJoltVehicleController::GetWheel( int index )
{
	if ( index < 0 || index >= m_wheelCount || index >= VEHICLE_MAX_WHEEL_COUNT )
		return nullptr;
	return m_pWheels[index];
}

bool CJoltVehicleController::GetWheelContactPoint( int index, Vector *pContactPoint, int *pSurfaceProps )
{
	if ( index < 0 || index >= m_wheelCount )
	{
		if ( pContactPoint )
			pContactPoint->Init();
		if ( pSurfaceProps )
			*pSurfaceProps = 0;
		return false;
	}

	const WheelCache_t &wheel = GetCarState( this ).wheels[index];
	if ( pContactPoint )
	{
		if ( wheel.bContact )
			*pContactPoint = wheel.contactPoint;
		else if ( m_pWheels[index] )
			m_pWheels[index]->GetPosition( pContactPoint, nullptr );
		else
			*pContactPoint = wheel.wheelCenter;
	}
	if ( wheel.bContact && pSurfaceProps )
		*pSurfaceProps = wheel.surfaceProps;
	return wheel.bContact;
}

void CJoltVehicleController::SetSpringLength( int wheelIndex, float length )
{
	// IVP change_spring_length: spring length in IVP units (meters).
	if ( !m_pVehicleConstraint || wheelIndex < 0 || wheelIndex >= (int)m_pVehicleConstraint->GetWheels().size() )
		return;
	JPH::WheelSettings *pSettings = const_cast<JPH::WheelSettings *>( m_pVehicleConstraint->GetWheel( wheelIndex )->GetSettings() );
	const float minLength = GetCarState( this ).suspensionMinLength[wheelIndex];
	pSettings->mSuspensionMaxLength = Max( length, minLength + 0.001f );
	if ( m_pBody )
		m_pEnv->GetBodyInterface().ActivateBody( m_pBody->GetBodyID() );
}

void CJoltVehicleController::SetWheelFriction( int wheelIndex, float friction )
{
	// IVP only implemented this for the airboat/raycast systems (friction_of_wheel).
	if ( wheelIndex < 0 || wheelIndex >= VEHICLE_MAX_WHEEL_COUNT )
		return;
	GetCarState( this ).wheelFriction[wheelIndex] = friction;
}

//=============================================================================
// Booster (IVP IVP_Car_System_Real_Wheels::activate_booster/update_booster)
//=============================================================================
float CJoltVehicleController::UpdateBooster( float dt )
{
	if ( IsAirboatType( m_nVehicleType ) )
	{
		// CPhysics_Airboat has no booster.
		m_operatingParams.boostDelay = 0.0f;
		return 0.0f;
	}

	CarState_t &st = GetCarState( this );
	if ( m_flBoostDelay > 0.0f )
		m_flBoostDelay -= dt;

	if ( m_flBoostTimeLeft > 0.0f )
	{
		m_flBoostTimeLeft -= dt;
		if ( m_flBoostTimeLeft <= 0.0f )
			st.boosterThrust = 0.0f;	// booster shut down
	}

	m_operatingParams.boostDelay = m_flBoostDelay;
	return m_flBoostDelay;
}

//=============================================================================
// Update - IVP CVehicleController::Update (called by the game every frame)
//=============================================================================
void CJoltVehicleController::Update( float dt, vehicle_controlparams_t &controlsIn )
{
	m_controls = controlsIn;
	if ( !m_pBody || !m_pBody->GetBody() || !m_pVehicleConstraint )
		return;

	vehicle_controlparams_t controls = controlsIn;
	CarState_t &st = GetCarState( this );
	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	JPH::WheeledVehicleController *pController = GetWheeledController( m_pVehicleConstraint.GetPtr() );
	if ( !pController )
		return;

	const vehicle_engineparams_t &engine = m_vehicleParams.engine;
	const vehicle_steeringparams_t &steering = m_vehicleParams.steering;

	const JPH::Quat bodyRotation = bi.GetRotation( bodyID );
	const JPH::Vec3 forwardWS = bodyRotation * JPH::Vec3( 0, 1, 0 );
	const JPH::Vec3 upWS = bodyRotation * JPH::Vec3( 0, 0, 1 );

	// Speed (forward component, in/s).
	m_operatingParams.speed = JoltToSourceDistance( forwardWS.Dot( bi.GetLinearVelocity( bodyID ) ) );
	const float flSpeed = GameVelToMph( m_operatingParams.speed );
	const float flAbsSpeed = fabsf( flSpeed );

	// Calculate the throttle and brake values.
	float flThrottle = controls.throttle;
	bool bHandbrake = controls.handbrake;
	float flBrake = controls.brake;
	const bool bPowerslide = bHandbrake && ( flAbsSpeed > 18.0f );

	if ( bHandbrake )
		flThrottle = 0.0f;

	const bool bBoosting = m_flBoostTimeLeft > 0.0f;
	if ( bBoosting )
	{
		controls.boost = 1.0f;
		flThrottle = flThrottle < 0.0f ? -1.0f : 1.0f;
	}

	if ( flThrottle == 0.0f && flBrake == 0.0f && !bHandbrake )
		flBrake = 0.1f;

	//--------------------------------------------------------------
	// Steering
	//--------------------------------------------------------------
	const float flSteeringAngle = JoltVehicleCalcSteering( m_vehicleParams, flAbsSpeed, controls.steering, controls.bAnalogSteering );
	m_operatingParams.steeringAngle = flSteeringAngle;
	const float prevRightInput = st.rightInput;
	st.rightInput = clamp( flSteeringAngle / st.maxSteerDeg, -1.0f, 1.0f );

	//--------------------------------------------------------------
	// Powerslide (tire materials + side push)
	//--------------------------------------------------------------
	st.frontSlideAccel = 0.0f;
	st.rearSlideAccel = 0.0f;
	if ( steering.isSkidAllowed && m_bOccupied )
	{
		const bool bPowerslideLeft = bPowerslide && controls.handbrakeLeft;
		const bool bPowerslideRight = bPowerslide && controls.handbrakeRight;

		unsigned int newTireType = VEHICLE_TIRE_NORMAL;
		if ( bPowerslideLeft || bPowerslideRight )
			newTireType = VEHICLE_TIRE_POWERSLIDE;
		else if ( bPowerslide )
			newTireType = VEHICLE_TIRE_BRAKING;

		if ( newTireType != st.tireType )
		{
			int iWheel = 0;
			for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
			{
				const vehicle_wheelparams_t &wheels = m_vehicleParams.axles[iAxle].wheels;
				int materialIndex = wheels.materialIndex;
				if ( newTireType == VEHICLE_TIRE_POWERSLIDE && wheels.skidMaterialIndex != -1 )
					materialIndex = wheels.skidMaterialIndex;
				else if ( newTireType == VEHICLE_TIRE_BRAKING && wheels.brakeMaterialIndex != -1 )
					materialIndex = wheels.brakeMaterialIndex;

				for ( int iAxleWheel = 0; iAxleWheel < m_vehicleParams.wheelsPerAxle; ++iAxleWheel, ++iWheel )
				{
					if ( iWheel < VEHICLE_MAX_WHEEL_COUNT && m_pWheels[iWheel] )
						m_pWheels[iWheel]->SetMaterialIndex( materialIndex );
				}
			}
			st.tireType = newTireType;
		}

		if ( flSpeed > 0 && ( bPowerslideLeft != bPowerslideRight ) )
		{
			const float powerSlide = RemapValClamped( flSpeed, steering.speedSlow, steering.speedFast, 0.0f, 1.0f );
			const float powerSlideAccel = SourceToJoltDistance( steering.powerSlideAccel );
			if ( bPowerslideLeft )
			{
				st.frontSlideAccel = powerSlideAccel * powerSlide;
				st.rearSlideAccel = -powerSlideAccel * powerSlide;
			}
			else
			{
				st.frontSlideAccel = -powerSlideAccel * powerSlide;
				st.rearSlideAccel = powerSlideAccel * powerSlide;
			}
		}
	}

	//--------------------------------------------------------------
	// Engine: turbo start
	//--------------------------------------------------------------
	bool bTorqueBoost = false;
	if ( controls.boost > 0 )
	{
		// IVP activate_booster: refuses while a force booster burns or the delay runs.
		const float thrust = engine.torqueBoost ? 0.0f : engine.boostForce * controls.boost;
		if ( engine.torqueBoost )
			bTorqueBoost = true;
		const bool bActuatorActive = ( st.boosterThrust != 0.0f && m_flBoostTimeLeft > 0.0f );
		if ( !bActuatorActive && !( m_flBoostDelay > 0.0f ) )
		{
			st.boosterThrust = thrust;
			m_flBoostTimeLeft = engine.boostDuration;
			m_flBoostDelay = engine.boostDuration + engine.boostDelay;
		}
	}
	UpdateBooster( dt );
	m_operatingParams.isTorqueBoosting = bTorqueBoost;

	//--------------------------------------------------------------
	// Engine: CalcEngine (governors -> Jolt driver input)
	//--------------------------------------------------------------
	float throttle = flThrottle;
	float brakeValue = flBrake;
	const float flAbsSpeedIns = fabsf( m_operatingParams.speed );
	{
		float maxSpeed = bTorqueBoost ? engine.boostMaxSpeed : engine.maxSpeed;
		maxSpeed = Max( 1.0f, maxSpeed );
		if ( throttle > 0 && flAbsSpeedIns > maxSpeed )
		{
			const float frac = flAbsSpeedIns / maxSpeed;
			if ( frac > engine.autobrakeSpeedGain )
			{
				throttle = 0;
				brakeValue = ( frac - 1.0f ) * engine.autobrakeSpeedFactor;
				if ( m_operatingParams.wheelsInContact == 0 )
					brakeValue = 0;
			}
			throttle *= 0.1f;
		}
	}
	if ( throttle < 0 && !bTorqueBoost && flAbsSpeedIns > engine.maxRevSpeed )
		throttle *= 0.1f;

	// Torque boost scales the engine (IVP boostFactor, 0.5 = normal).
	float boostFactor = 0.5f;
	if ( bTorqueBoost && m_flBoostTimeLeft > 0.0f )
	{
		const float speedFactor = RemapValClamped( flAbsSpeedIns, 0.0f, Max( engine.maxSpeed, 1.0f ), 0.1f, 1.0f );
		const float turnFactor = 1.0f - ( fabsf( controls.steering ) * 0.95f );
		const float dampedBoost = engine.boostForce * speedFactor * turnFactor;
		if ( dampedBoost > boostFactor )
			boostFactor = dampedBoost;
	}
	pController->GetEngine().mMaxTorque = Max( st.baseEngineTorque, 1.0f ) * ( boostFactor / 0.5f );

	if ( throttle != 0.0f )
	{
		st.vehicleFlags &= ~FVEHICLE_THROTTLE_STOPPED;
		st.forwardInput = clamp( throttle, -1.0f, 1.0f );
		st.brakeInput = 0.0f;
	}
	else if ( brakeValue != 0.0f )
	{
		st.vehicleFlags &= ~FVEHICLE_THROTTLE_STOPPED;
		st.forwardInput = 0.0f;
		st.brakeInput = clamp( brakeValue, 0.0f, 4.0f );
	}
	else
	{
		st.vehicleFlags |= FVEHICLE_THROTTLE_STOPPED;
		st.forwardInput = 0.0f;
		st.brakeInput = 0.0f;
	}

	// Engine: turbo finish
	if ( engine.boostDuration + engine.boostDelay > 0 )
	{
		if ( m_operatingParams.boostDelay > 0 )
			m_operatingParams.boostTimeLeft = (int)( 100 - 100 * ( m_operatingParams.boostDelay / ( engine.boostDuration + engine.boostDelay ) ) );
		else
			m_operatingParams.boostTimeLeft = 100;		// ready to go any time
	}

	//--------------------------------------------------------------
	// Handbrake
	//--------------------------------------------------------------
	if ( !bPowerslide )
	{
		// HACK (IVP): opposing throttle locks the wheels so gravity can be overcome.
		if ( ( flThrottle < 0.0f && m_operatingParams.speed > kThrottleOpposingForceEpsilon ) ||
			 ( flThrottle > 0.0f && m_operatingParams.speed < -kThrottleOpposingForceEpsilon ) )
		{
			bHandbrake = true;
		}
	}
	if ( bHandbrake )
	{
		// only allow the handbrake when the wheels have contact with something
		bHandbrake = false;
		for ( int iWheel = 0; iWheel < m_wheelCount; ++iWheel )
		{
			if ( st.wheels[iWheel].bContact )
			{
				bHandbrake = true;
				break;
			}
		}
	}
	if ( bHandbrake )
		st.vehicleFlags |= FVEHICLE_HANDBRAKE_ON;
	else
		st.vehicleFlags &= ~FVEHICLE_HANDBRAKE_ON;
	st.handBrakeInput = bHandbrake ? 1.0f : 0.0f;
	if ( bHandbrake )
		st.forwardInput = 0.0f;		// fixed wheels ignore the engine

	//--------------------------------------------------------------
	// Skidding
	//--------------------------------------------------------------
	m_operatingParams.skidSpeed = 0.0f;
	m_operatingParams.skidMaterial = 0;
	m_operatingParams.wheelsInContact = m_wheelCount;
	m_operatingParams.wheelsNotInContact = 0;
	if ( steering.isSkidAllowed )
	{
		m_operatingParams.wheelsInContact = 0;
		for ( int iWheel = 0; iWheel < m_wheelCount; ++iWheel )
		{
			const WheelCache_t &wheel = st.wheels[iWheel];
			if ( wheel.bContact )
			{
				if ( wheel.slipSpeed > m_operatingParams.skidSpeed || m_operatingParams.skidSpeed <= 0.0f )
				{
					m_operatingParams.skidSpeed = wheel.slipSpeed;
					m_operatingParams.skidMaterial = wheel.surfaceProps;
				}
				m_operatingParams.wheelsInContact++;
			}
			else
			{
				m_operatingParams.wheelsNotInContact++;
			}
		}
		// Check for locked wheels.
		if ( bHandbrake && ( flAbsSpeedIns > 30 ) )
			m_operatingParams.skidSpeed = flAbsSpeedIns;
	}

	//--------------------------------------------------------------
	// Extra forces (applied per step in PreStep)
	//--------------------------------------------------------------
	st.bTiltDownforce = fabsf( upWS.GetZ() ) < 0.05f;

	// Make sure the simulation is awake when there is input (IVP ensure_controller_in_simulation).
	if ( st.forwardInput != 0.0f || fabsf( st.rightInput - prevRightInput ) > 1e-4f || ( st.boosterThrust != 0.0f && m_flBoostTimeLeft > 0.0f ) )
		bi.ActivateBody( bodyID );
}

//=============================================================================
// PreStep - main thread, before every PhysicsSystem::Update
//=============================================================================
void CJoltVehicleController::PreStep( float dt )
{
	if ( !m_pBody || !m_pBody->GetBody() || !m_pVehicleConstraint )
		return;

	CarState_t &st = GetCarState( this );
	JPH::WheeledVehicleController *pController = GetWheeledController( m_pVehicleConstraint.GetPtr() );
	if ( !pController )
		return;

	float forward = st.forwardInput;
	if ( m_vehicleParams.engine.isAutoTransmission )
	{
		pController->SetDriverInput( forward, st.rightInput, st.brakeInput, st.handBrakeInput );
	}
	else
	{
		// IVP manual transmission: always the first gear, reverse by torque sign.
		JPH::VehicleTransmission &transmission = pController->GetTransmission();
		if ( forward > 0.0f )
			transmission.Set( 1, 1.0f );
		else if ( forward < 0.0f )
			transmission.Set( -1, 1.0f );
		pController->SetDriverInput( fabsf( forward ), st.rightInput, st.brakeInput, st.handBrakeInput );
	}

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	if ( !bi.IsActive( bodyID ) )
		return;

	const vehicle_bodyparams_t &body = m_vehicleParams.body;
	const float mass = st.bodyMass;
	const float g = st.gravity;
	const JPH::Quat rotation = bi.GetRotation( bodyID );
	const JPH::RVec3 com = bi.GetCenterOfMassPosition( bodyID );
	const JPH::Vec3 forwardWS = rotation * JPH::Vec3( 0, 1, 0 );
	const JPH::Vec3 rightWS = rotation * JPH::Vec3( 1, 0, 0 );
	const JPH::Vec3 upWS = rotation * JPH::Vec3( 0, 0, 1 );
	const JPH::Vec3 down( 0, 0, -1 );

	// Extra gravity (keeps the car down).
	if ( body.addGravity != 0.0f )
		bi.AddForce( bodyID, down * ( body.addGravity * g * mass ), JPH::EActivation::DontActivate );

	// Tilt downforce while lying on the side, applied off-center (IVP down_force actuator).
	if ( st.bTiltDownforce && body.tiltForce != 0.0f )
	{
		const JPH::RVec3 point = com - upWS * SourceToJoltDistance( body.tiltForceHeight );
		bi.AddForce( bodyID, down * ( body.tiltForce * g * mass ), point, JPH::EActivation::DontActivate );
	}

	// Body counter torque from the wheel drive torque (real-wheel cars only).
	if ( m_nVehicleType == VEHICLE_TYPE_CAR_WHEELS && body.counterTorqueFactor != 0.0f && st.forwardInput != 0.0f )
	{
		const JPH::VehicleEngine &engine = pController->GetEngine();
		const JPH::VehicleTransmission &transmission = pController->GetTransmission();
		const float axleRatio = m_vehicleParams.engine.axleRatio > 0.0f ? m_vehicleParams.engine.axleRatio : 1.0f;
		const float driveTorque = engine.GetTorque( fabsf( st.forwardInput ) ) * transmission.GetCurrentRatio() * transmission.GetClutchFriction() * axleRatio;
		bi.AddTorque( bodyID, rightWS * ( driveTorque * body.counterTorqueFactor ), JPH::EActivation::DontActivate );
	}

	// Powerslide side forces (IVP: "front" accel acts 2m behind, "rear" accel 2m ahead).
	if ( st.frontSlideAccel != 0.0f )
		bi.AddForce( bodyID, rightWS * ( mass * st.frontSlideAccel ), com - forwardWS * 2.0f, JPH::EActivation::DontActivate );
	if ( st.rearSlideAccel != 0.0f )
		bi.AddForce( bodyID, rightWS * ( mass * st.rearSlideAccel ), com + forwardWS * 2.0f, JPH::EActivation::DontActivate );

	// Force booster: forward thrust plus a gravity-sized down force.
	if ( st.boosterThrust != 0.0f && m_flBoostTimeLeft > 0.0f )
	{
		bi.AddForce( bodyID, forwardWS * ( st.boosterThrust * g * mass ), JPH::EActivation::DontActivate );
		bi.AddForce( bodyID, down * ( mass * g ), JPH::EActivation::DontActivate );
	}

	// Global angular velocity limit of the vehicle.
	if ( body.maxAngularVelocity > 0.0f )
	{
		const JPH::Vec3 angVel = bi.GetAngularVelocity( bodyID );
		const float degPerSec = angVel.Length() * kRadToDeg;
		if ( degPerSec > body.maxAngularVelocity )
			bi.SetAngularVelocity( bodyID, angVel * ( body.maxAngularVelocity / degPerSec ) );
	}

	(void)dt;
}

//=============================================================================
// PostStep - main thread, after every PhysicsSystem::Update
//=============================================================================
void CJoltVehicleController::PostStep( float dt )
{
	(void)dt;
	if ( !m_pBody || !m_pBody->GetBody() || !m_pVehicleConstraint )
		return;

	CarState_t &st = GetCarState( this );
	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	const bool bActive = bi.IsActive( bodyID );
	const JPH::Vec3 bodyAngVel = bi.GetAngularVelocity( bodyID );

	const int count = Min( m_wheelCount, (int)m_pVehicleConstraint->GetWheels().size() );
	for ( int i = 0; i < count; ++i )
	{
		const JPH::Wheel *pWheel = m_pVehicleConstraint->GetWheel( i );
		// Proxy local X = axle, local Z = up (same as the vehicle body).
		const JPH::RMat44 xf = m_pVehicleConstraint->GetWheelWorldTransform( i, JPH::Vec3::sAxisX(), JPH::Vec3::sAxisZ() );
		const JPH::RVec3 center = xf.GetTranslation();
		const JPH::Quat rotation = xf.GetQuaternion().Normalized();
		// Rolling forward spins around up x forward = -axle.
		const JPH::Vec3 spin = -xf.GetAxisX().NormalizedOr( JPH::Vec3::sAxisX() ) * pWheel->GetAngularVelocity();
		const JPH::Vec3 linVel = bi.GetPointVelocity( bodyID, center );

		WheelCache_t &cache = st.wheels[i];
		cache.wheelCenter = JoltToSourcePosition( JPH::Vec3( center ) );
		cache.bContact = pWheel->HasContact();
		if ( cache.bContact )
		{
			const JPH::RVec3 contact = pWheel->GetContactPosition();
			cache.contactPoint = JoltToSourcePosition( JPH::Vec3( contact ) );
			cache.surfaceProps = SurfacePropsForContact( m_pEnv, pWheel->GetContactBodyID(), pWheel->GetContactSubShapeID() );

			// IVP: velocity of the wheel at the contact (net zero while rolling).
			const JPH::Vec3 wheelSurfaceVel = bi.GetPointVelocity( bodyID, contact ) + spin.Cross( JPH::Vec3( contact - center ) );
			cache.slipSpeed = JoltToSourceDistance( ( wheelSurfaceVel - pWheel->GetContactPointVelocity() ).Length() );
		}
		else
		{
			cache.slipSpeed = 0.0f;
		}

		if ( i < VEHICLE_MAX_WHEEL_COUNT && m_pWheels[i] )
			JoltVehicleSyncWheelProxy( m_pEnv, m_pWheels[i], center, rotation, linVel, bodyAngVel + spin, bActive );
	}

	// Engine / transmission state (IVP estimated the RPM from the wheels).
	JPH::WheeledVehicleController *pController = GetWheeledController( m_pVehicleConstraint.GetPtr() );
	if ( pController )
	{
		m_operatingParams.engineRPM = pController->GetEngine().GetCurrentRPM();
		const int gear = pController->GetTransmission().GetCurrentGear();
		m_operatingParams.gear = gear > 0 ? gear - 1 : 0;
	}
}

//=============================================================================
// Enter / exit
//=============================================================================
void CJoltVehicleController::OnVehicleEnter( void )
{
	m_bOccupied = true;

	if ( m_pBody && IsAirboatType( m_nVehicleType ) )
	{
		float flDampSpeed = 0.0f;
		float flDampRotSpeed = 0.0f;
		m_pBody->SetDamping( &flDampSpeed, &flDampRotSpeed );
	}
}

void CJoltVehicleController::OnVehicleExit( void )
{
	m_bOccupied = false;
	CarState_t &st = GetCarState( this );

	// Reset the vehicle tires when exiting the vehicle.
	if ( m_vehicleParams.steering.isSkidAllowed )
	{
		int iWheel = 0;
		for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
		{
			for ( int iAxleWheel = 0; iAxleWheel < m_vehicleParams.wheelsPerAxle; ++iAxleWheel, ++iWheel )
			{
				if ( st.tireType != VEHICLE_TIRE_NORMAL && iWheel < VEHICLE_MAX_WHEEL_COUNT && m_pWheels[iWheel] )
					m_pWheels[iWheel]->SetMaterialIndex( m_vehicleParams.axles[iAxle].wheels.materialIndex );
			}
		}
		// IVP fix_wheel( all, true )
		st.handBrakeInput = 1.0f;
		st.forwardInput = 0.0f;
		st.vehicleFlags |= FVEHICLE_HANDBRAKE_ON;
		st.tireType = VEHICLE_TIRE_NORMAL;
		m_operatingParams.skidSpeed = 0.0f;
	}

	if ( m_pBody && IsAirboatType( m_nVehicleType ) )
	{
		float flDampSpeed = 1.0f;
		float flDampRotSpeed = 1.0f;
		m_pBody->SetDamping( &flDampSpeed, &flDampRotSpeed );
	}

	SetEngineDisabled( false );
}

//=============================================================================
// Debug
//=============================================================================
void CJoltVehicleController::GetCarSystemDebugData( vehicle_debugcarsystem_t &debugCarSystem )
{
	memset( &debugCarSystem, 0, sizeof( debugCarSystem ) );
	if ( !m_pBody || !m_pBody->GetBody() || !m_pVehicleConstraint )
		return;

	const JPH::RMat44 bodyXf = m_pEnv->GetBodyInterface().GetWorldTransform( m_pBody->GetBodyID() );
	const CarState_t &st = GetCarState( this );

	const int count = Min( Min( m_wheelCount, (int)m_pVehicleConstraint->GetWheels().size() ), (int)VEHICLE_DEBUGRENDERDATA_MAX_WHEELS );
	for ( int i = 0; i < count; ++i )
	{
		const JPH::Wheel *pWheel = m_pVehicleConstraint->GetWheel( i );
		const JPH::WheelSettings *pSettings = pWheel->GetSettings();
		const JPH::RVec3 start = bodyXf * pSettings->mPosition;
		const JPH::Vec3 dir = bodyXf.Multiply3x3( pSettings->mSuspensionDirection );
		const JPH::RVec3 end = start + dir * ( pSettings->mSuspensionMaxLength + pSettings->mRadius );

		debugCarSystem.vecWheelRaycasts[i][0] = JoltToSourcePosition( JPH::Vec3( start ) );
		debugCarSystem.vecWheelRaycasts[i][1] = JoltToSourcePosition( JPH::Vec3( end ) );
		debugCarSystem.vecWheelRaycastImpacts[i] = st.wheels[i].bContact ? st.wheels[i].contactPoint : debugCarSystem.vecWheelRaycasts[i][1];
		debugCarSystem.vecWheelPos[i] = st.wheels[i].wheelCenter;
	}

	const int axles = Min( m_vehicleParams.axleCount, (int)VEHICLE_DEBUGRENDERDATA_MAX_AXLES );
	for ( int i = 0; i < axles; ++i )
		debugCarSystem.vecAxlePos[i] = JoltToSourcePosition( JPH::Vec3( bodyXf * SourceToJoltPosition( m_vehicleParams.axles[i].offset ) ) );
}
