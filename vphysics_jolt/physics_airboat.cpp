//=============================================================================
// vphysics_jolt - raycast airboat / jetski (CJoltAirboatController).
//
// Port of vphysics/physics_airboat.cpp (CPhysics_Airboat, an IVP controller):
//   * four pontoon raycasts through IPhysicsGameTrace (water aware),
//   * spring/damper pontoons on ground, buoyancy on water,
//   * directional water and ground drag (+ game Friction() notification),
//   * turbine thrust with slope limiting, yaw steering torque with drag,
//   * airborne pitch / roll keep-upright PD controllers,
//   * private 9.81 m/s^2 gravity (the body's own gravity and the environment
//     fluid simulation are switched off, as IVP did).
// Everything runs on the main thread in PreStep (before each Jolt step), and
// is applied as impulses through the BodyInterface, like IVP's per-PSI
// controller. IVP worked in its Y-down space; here the math is written in
// Source axes (Z up) with meters for lengths, which is equivalent: the IVP ->
// Source axis map is a proper rotation, so cross products carry over.
//
// Vehicle body frame: forward = local +Y, up = local +Z, right = local +X.
//=============================================================================

#include "jolt_internal.h"

// physics_vehicle.cpp
float JoltVehicleCalcSteering( const vehicleparams_t &params, float speedMph, float steering, bool bAnalog );
void JoltVehicleSyncWheelProxy( CJoltEnvironment *pEnv, CJoltObject *pWheel, JPH::RVec3Arg position, JPH::QuatArg rotation,
	JPH::Vec3Arg linearVelocity, JPH::Vec3Arg angularVelocity, bool bVehicleActive );

//-----------------------------------------------------------------------------
// IVP tuning constants (physics_airboat.cpp)
//-----------------------------------------------------------------------------
#define AIRBOAT_STEERING_RATE_MIN			0.00045f
#define AIRBOAT_STEERING_RATE_MAX			( 5.0f * AIRBOAT_STEERING_RATE_MIN )
#define AIRBOAT_STEERING_INTERVAL			0.5f

#define AIRBOAT_ROT_DRAG					0.00004f
#define AIRBOAT_ROT_DAMPING					0.001f

#define AIRBOAT_THRUST_MAX					11.0f		// N / kg
#define AIRBOAT_THRUST_MAX_REVERSE			7.5f		// N / kg

#define AIRBOAT_WATER_DRAG_LEFT_RIGHT		0.6f
#define AIRBOAT_WATER_DRAG_FORWARD_BACK		0.005f
#define AIRBOAT_WATER_DRAG_UP_DOWN			0.0025f

#define AIRBOAT_GROUND_DRAG_LEFT_RIGHT		2.0f
#define AIRBOAT_GROUND_DRAG_FORWARD_BACK	1.0f
#define AIRBOAT_GROUND_DRAG_UP_DOWN			0.8f

#define AIRBOAT_DRY_FRICTION_SCALE			0.6f		// reduces our friction on all surfaces other than water

#define AIRBOAT_RAYCAST_DIST				0.35f		// m (~14in)
#define AIRBOAT_RAYCAST_DIST_WATER_LOW		0.1f		// m (~4in)
#define AIRBOAT_RAYCAST_DIST_WATER_HIGH		0.35f		// m (~16in)

#define AIRBOAT_WATER_NOISE_MIN				0.01f		// m (~0.4in)
#define AIRBOAT_WATER_NOISE_MAX				0.03f		// m (~1.2in)
#define AIRBOAT_WATER_FREQ_MIN				1.5f
#define AIRBOAT_WATER_FREQ_MAX				1.5f
#define AIRBOAT_WATER_PHASE_MIN				0.0f		// s
#define AIRBOAT_WATER_PHASE_MAX				1.5f		// s

#define AIRBOAT_GRAVITY						9.81f		// m/s2

#define AIRBOAT_BUOYANCY_SCALAR				1.6f
#define PONTOON_AREA_2D						2.8f		// 2 pontoons x 16 in x 136 in = 2.8 sq meters
#define PONTOON_HEIGHT						0.41f		// 16 inches high = 0.41 meters

static constexpr float kAirboatMphToMetersPerSecond = 0.44707f;

namespace
{
	// State that has no slot in the shared class declaration.
	struct AirboatState_t
	{
		// Pontoon (IVP_Raycast_Airboat_Wheel) data
		float	springConstant[VEHICLE_MAX_WHEEL_COUNT] = {};		// N/m
		float	springDampRelax[VEHICLE_MAX_WHEEL_COUNT] = {};		// N s/m
		float	springDampCompress[VEHICLE_MAX_WHEEL_COUNT] = {};
		float	springLength[VEHICLE_MAX_WHEEL_COUNT] = {};			// SetSpringLength (unused by the sim, like IVP)

		// Controller state
		bool	bSteeringReversed = false;
		bool	bAnalogSteering = false;
		float	flPrevSteeringAngle = 0.0f;
		float	flSteerTime = 0.0f;
		bool	bAirborne = false;
		float	flAirTime = 0.0f;
		bool	bWeakJump = false;
		float	flPitchErrorPrev = 0.0f;
		float	flRollErrorPrev = 0.0f;
		bool	bInitialized = false;

		// Debug (inches)
		Vector	rayStart[VEHICLE_MAX_WHEEL_COUNT];
		Vector	rayEnd[VEHICLE_MAX_WHEEL_COUNT];
		float	rayFraction[VEHICLE_MAX_WHEEL_COUNT] = {};
	};

	std::unordered_map< const CJoltAirboatController *, AirboatState_t * > s_airboatStates;

	AirboatState_t &GetAirboatState( const CJoltAirboatController *pController )
	{
		AirboatState_t *&p = s_airboatStates[pController];
		if ( !p )
			p = new AirboatState_t;
		return *p;
	}

	// Per-step impact data (IVP_Raycast_Airboat_Impact).
	struct PontoonImpact_t
	{
		JPH::Vec3	rayStart;				// world, m
		JPH::Vec3	rayDir;					// world, unit (points to the surface; up when the start is under water)
		float		rayLength;				// m
		float		rayDist;				// m, to impact or full length
		bool		bImpact;
		bool		bImpactWater;
		bool		bInWater;
		JPH::Vec3	impactPoint;			// world, m
		JPH::Vec3	impactNormal;			// world
		float		invNormalDotDir;
		float		flDepth;				// inches (IVP quirk: clamped against meters)
		float		flFriction;
		float		flDampening;
		int			nSurfaceProps;
		JPH::Vec3	surfaceSpeed;			// body velocity at the impact point, m/s
		JPH::Vec3	projectedSurfaceSpeed;	// part orthogonal to the impact normal
	};

	inline float GameVelToMph( float ins ) { return ins * kInchesToMeters / kAirboatMphToMetersPerSecond; }
}

//=============================================================================
// Construction
//=============================================================================
CJoltAirboatController::CJoltAirboatController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace )
	: CJoltVehicleController( pEnv, pBody, params, nVehicleType, pGameTrace )
{
	for ( int i = 0; i < VEHICLE_MAX_WHEEL_COUNT; ++i )
	{
		m_pontoons[i].localPosition.Init();
		m_pontoons[i].lastImpact.Init();
		m_pontoons[i].surfaceProps = 0;
		m_pontoons[i].bInContact = false;
		m_pontoons[i].bInWater = false;
	}
	GetAirboatState( this );
}

CJoltAirboatController::~CJoltAirboatController()
{
	auto it = s_airboatStates.find( this );
	if ( it != s_airboatStates.end() )
	{
		delete it->second;
		s_airboatStates.erase( it );
	}
}

bool CJoltAirboatController::Init()
{
	if ( !m_pEnv || !m_pBody || !m_pBody->GetBody() || m_wheelCount <= 0 )
		return false;
	if ( m_pBody->GetBody()->IsStatic() )
		return false;

	AirboatState_t &st = GetAirboatState( this );
	const float bodyMass = Max( m_pBody->GetMass(), 1.0f );

	// Wheels exist for the game (IVP created collision-less spheres too).
	CreateWheelProxies();

	// Pontoon raycast points (IVP CreateTraceData) and springs (InitCarSystemWheels).
	int wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		for ( int w = 0; w < m_vehicleParams.wheelsPerAxle && wheelIndex < VEHICLE_MAX_WHEEL_COUNT; ++w, ++wheelIndex )
		{
			Vector tracePosition = axle.raytraceCenterOffset;
			if ( wheelIndex & 1 )
				tracePosition += axle.raytraceOffset;
			else
				tracePosition -= axle.raytraceOffset;
			m_pontoons[wheelIndex].localPosition = tracePosition;

			// NOTE: IVP spring constants are multiplied by the body mass here, so the
			// simulation below is mass independent.
			st.springConstant[wheelIndex] = axle.suspension.springConstant * bodyMass;
			st.springDampRelax[wheelIndex] = axle.suspension.springDamping * bodyMass;
			st.springDampCompress[wheelIndex] = axle.suspension.springDampingCompression * bodyMass;
			st.springLength[wheelIndex] = SourceToJoltDistance( axle.wheels.springAdditionalLength );
		}
	}

	// We do our own gravity and buoyancy simulation (IVP InitAirboat).
	m_pBody->EnableGravity( false );
	m_pBody->SetCallbackFlags( m_pBody->GetCallbackFlags() & ~CALLBACK_DO_FLUID_SIMULATION );

	// Unoccupied airboats are heavily damped (IVP InitCarSystem / OnVehicleExit).
	const float flDamp = m_bOccupied ? 0.0f : 1.0f;
	m_pBody->SetDamping( &flDamp, &flDamp );

	if ( !st.bInitialized )
	{
		// IVP InitRaycastCarBody clears the body speed.
		const Vector zero( 0, 0, 0 );
		const AngularImpulse zeroAng( 0, 0, 0 );
		m_pBody->SetVelocity( &zero, &zeroAng );
		st.bInitialized = true;
	}

	m_flSteeringAngle = 0.0f;
	m_flThrust = 0.0f;
	PostStep( 0.0f );
	return true;
}

//=============================================================================
// Update - IVP CVehicleController::Update with the CPhysics_Airboat car system
//=============================================================================
void CJoltAirboatController::Update( float dt, vehicle_controlparams_t &controlsIn )
{
	(void)dt;
	m_controls = controlsIn;
	if ( !m_pBody || !m_pBody->GetBody() )
		return;

	AirboatState_t &st = GetAirboatState( this );
	vehicle_controlparams_t controls = controlsIn;
	const vehicle_engineparams_t &engine = m_vehicleParams.engine;

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	const JPH::Quat rotation = bi.GetRotation( bodyID );
	const JPH::Vec3 forwardWS = rotation * JPH::Vec3( 0, 1, 0 );

	// Speed.
	m_operatingParams.speed = JoltToSourceDistance( forwardWS.Dot( bi.GetLinearVelocity( bodyID ) ) );
	const float flSpeed = GameVelToMph( m_operatingParams.speed );
	const float flAbsSpeed = fabsf( flSpeed );

	float flThrottle = controls.throttle;
	const bool bHandbrake = controls.handbrake;
	float flBrake = controls.brake;
	if ( bHandbrake )
		flThrottle = 0.0f;
	// (The airboat car system has no booster: IsBoosting() is always false.)
	if ( flThrottle == 0.0f && flBrake == 0.0f && !bHandbrake )
		flBrake = 0.1f;

	// Steering (IVP do_steering: radians).
	const float flSteeringAngle = JoltVehicleCalcSteering( m_vehicleParams, flAbsSpeed, controls.steering, controls.bAnalogSteering );
	m_operatingParams.steeringAngle = flSteeringAngle;
	const float flSteeringRad = DEG2RAD( flSteeringAngle );
	bool bWake = false;
	if ( m_flSteeringAngle != flSteeringRad )
	{
		st.bAnalogSteering = controls.bAnalogSteering;
		m_flSteeringAngle = flSteeringRad;
		bWake = true;
	}

	// Engine: booster calls are no-ops on the airboat.
	m_operatingParams.boostDelay = 0.0f;
	m_operatingParams.isTorqueBoosting = ( controls.boost > 0 ) && engine.torqueBoost;
	const bool bTorqueBoost = m_operatingParams.isTorqueBoosting;

	// CalcEngineTransmission: airboat wheels never spin -> RPM 0, lowest gear.
	if ( engine.isAutoTransmission )
	{
		m_operatingParams.gear = 0;
		m_operatingParams.engineRPM = 0.0f;
	}

	// Governors.
	float throttle = flThrottle;
	const float flAbsSpeedIns = fabsf( m_operatingParams.speed );
	{
		float maxSpeed = bTorqueBoost ? engine.boostMaxSpeed : engine.maxSpeed;
		maxSpeed = Max( 1.0f, maxSpeed );
		if ( throttle > 0 && flAbsSpeedIns > maxSpeed )
		{
			const float frac = flAbsSpeedIns / maxSpeed;
			if ( frac > engine.autobrakeSpeedGain )
				throttle = 0;
			throttle *= 0.1f;
		}
	}
	if ( throttle < 0 && !bTorqueBoost && flAbsSpeedIns > engine.maxRevSpeed )
		throttle *= 0.1f;

	// update_throttle
	const float prevThrust = m_flThrust;
	if ( fabsf( throttle ) < 0.01f )
		m_flThrust = 0.0f;
	else if ( throttle > 0.0f )
		m_flThrust = AIRBOAT_THRUST_MAX * throttle;
	else
		m_flThrust = AIRBOAT_THRUST_MAX_REVERSE * throttle;
	if ( m_flThrust != 0.0f || prevThrust != m_flThrust )
		bWake = true;

	// Turbo finish.
	if ( engine.boostDuration + engine.boostDelay > 0 )
		m_operatingParams.boostTimeLeft = 100;

	// Skidding (pontoon contacts stand in for wheel contacts).
	m_operatingParams.skidSpeed = 0.0f;
	m_operatingParams.skidMaterial = 0;
	m_operatingParams.wheelsInContact = m_wheelCount;
	m_operatingParams.wheelsNotInContact = 0;
	if ( m_vehicleParams.steering.isSkidAllowed )
	{
		m_operatingParams.wheelsInContact = 0;
		for ( int i = 0; i < m_wheelCount; ++i )
		{
			if ( m_pontoons[i].bInContact )
			{
				const float speed = JoltToSourceDistance( bi.GetPointVelocity( bodyID, SourceToJoltRPosition( m_pontoons[i].lastImpact ) ).Length() );
				if ( speed > m_operatingParams.skidSpeed || m_operatingParams.skidSpeed <= 0.0f )
				{
					m_operatingParams.skidSpeed = speed;
					m_operatingParams.skidMaterial = m_pontoons[i].surfaceProps;
				}
				m_operatingParams.wheelsInContact++;
			}
			else
			{
				m_operatingParams.wheelsNotInContact++;
			}
		}
		if ( bHandbrake && flAbsSpeedIns > 30 )
			m_operatingParams.skidSpeed = flAbsSpeedIns;
	}

	if ( bWake )
		bi.ActivateBody( bodyID );

	(void)flBrake;
}

//=============================================================================
// PreStep - IVP CPhysics_Airboat::do_simulation_controller
//=============================================================================
void CJoltAirboatController::PreStep( float dt )
{
	if ( !m_pBody || !m_pBody->GetBody() || dt <= 0.0f )
		return;

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	if ( !bi.IsActive( bodyID ) )
		return;

	AirboatState_t &st = GetAirboatState( this );
	const float mass = Max( m_pBody->GetMass(), 1.0f );
	const float invDt = 1.0f / dt;
	const int nPontoons = Min( m_wheelCount, 4 );	// IVP_RAYCAST_AIRBOAT_MAX_WHEELS

	const JPH::RMat44 bodyXf = bi.GetWorldTransform( bodyID );
	const JPH::Quat rotation = bi.GetRotation( bodyID );
	const JPH::Quat invRotation = rotation.Conjugated();
	const JPH::Vec3 velocity = bi.GetLinearVelocity( bodyID );
	const JPH::Vec3 angVelWS = bi.GetAngularVelocity( bodyID );
	const float flSpeed = velocity.Length();					// m/s
	const JPH::Vec3 localVelocity = invRotation * velocity;	// x right, y forward, z up
	const JPH::Vec3 localAngVel = invRotation * angVelWS;
	const JPH::Vec3 upWS( 0, 0, 1 );

	void *pGameData = m_pBody->GetGameData();

	//------------------------------------------------------------------
	// Pre raycasts (+ pre_raycasts_gameside)
	//------------------------------------------------------------------
	PontoonImpact_t impacts[4];
	Ray_t gameRays[4];
	Vector vecStart[4], vecDir[4];
	const Vector vecZero( 0, 0, 0 );

	float flForwardSpeedRatio = clamp( localVelocity.GetY() / 10.0f, 0.0f, 1.0f );
	const float flSpeedRatio = clamp( flSpeed / 15.0f, 0.0f, 1.0f );
	if ( !m_flThrust )
		flForwardSpeedRatio *= 0.5f;

	const float simTime = m_pEnv->GetSimulationTime();
	auto waveNoise = [&]( int nPontoonIndex ) -> float
	{
		const float flNoiseScale = RemapValClamped( 1.0f - flSpeedRatio, 0.0f, 1.0f, AIRBOAT_WATER_NOISE_MIN, AIRBOAT_WATER_NOISE_MAX );
		float flPhaseShift = 0.0f;
		if ( flSpeedRatio < 0.3f )
			flPhaseShift = nPontoonIndex * AIRBOAT_WATER_PHASE_MAX;
		const float flFrequency = RemapValClamped( flSpeedRatio, 0.0f, 1.0f, AIRBOAT_WATER_FREQ_MIN, AIRBOAT_WATER_FREQ_MAX );
		return flNoiseScale * sinf( flFrequency * ( simTime + flPhaseShift ) );
	};

	const JPH::Vec3 downWS = rotation * JPH::Vec3( 0, 0, -1 );	// raycast_dir_cs (gravity side)
	int nFrontPontoonsInWater = 0;
	for ( int i = 0; i < nPontoons; ++i )
	{
		PontoonImpact_t &impact = impacts[i];
		memset( &impact, 0, sizeof( impact ) );

		const JPH::Vec3 startWS = JPH::Vec3( bodyXf * SourceToJoltPosition( m_pontoons[i].localPosition ) );
		impact.rayStart = startWS;
		impact.rayDir = downWS;
		impact.rayLength = AIRBOAT_RAYCAST_DIST;

		vecStart[i] = JoltToSourcePosition( startWS );
		vecDir[i] = JoltToSourceDirection( downWS );
		float flRayLength = JoltToSourceDistance( impact.rayLength );

		impact.bInWater = false;
		if ( m_pGameTrace && m_pGameTrace->VehiclePointInWater( vecStart[i] ) )
		{
			vecDir[i].Negate();
			impact.bInWater = true;
		}

		Vector vecEnd = vecStart[i] + vecDir[i] * flRayLength;
		if ( m_pGameTrace && m_pGameTrace->VehiclePointInWater( vecEnd ) )
		{
			// Reduce the ray length in the water.
			impact.rayLength = AIRBOAT_RAYCAST_DIST_WATER_LOW;
			if ( i < 2 )
			{
				nFrontPontoonsInWater++;
				impact.rayLength += waveNoise( i );		// (IVP keeps the full trace for the front pair here)
			}
			else
			{
				flRayLength = JoltToSourceDistance( impact.rayLength );
				vecEnd = vecStart[i] + vecDir[i] * flRayLength;
			}
		}
		gameRays[i].Init( vecStart[i], vecEnd, vecZero, vecZero );
	}

	// Both front pontoons in the water: lift proportional to the forward speed.
	if ( nFrontPontoonsInWater == 2 )
	{
		for ( int i = 0; i < 2 && i < nPontoons; ++i )
		{
			impacts[i].rayLength = RemapValClamped( flForwardSpeedRatio, 0.0f, 1.0f, AIRBOAT_RAYCAST_DIST_WATER_LOW, AIRBOAT_RAYCAST_DIST_WATER_HIGH );
			impacts[i].rayLength += waveNoise( i );
			const Vector vecEnd = vecStart[i] + vecDir[i] * JoltToSourceDistance( impacts[i].rayLength );
			gameRays[i].Init( vecStart[i], vecEnd, vecZero, vecZero );
		}
	}

	//------------------------------------------------------------------
	// do_raycasts_gameside
	//------------------------------------------------------------------
	for ( int i = 0; i < nPontoons; ++i )
	{
		PontoonImpact_t &impact = impacts[i];
		trace_t trace;
		memset( &trace, 0, sizeof( trace ) );
		trace.fraction = 1.0f;

		if ( m_pGameTrace )
		{
			if ( impact.bInWater )
			{
				// The start position is underwater: trace up to find the water surface.
				m_pGameTrace->VehicleTraceRay( gameRays[i], pGameData, &trace );

				trace_t waterTrace;
				memset( &waterTrace, 0, sizeof( waterTrace ) );
				Ray_t waterRay;
				const Vector vecUp( vecStart[i].x, vecStart[i].y, vecStart[i].z + 1000.0f );
				waterRay.Init( vecStart[i], vecUp, vecZero, vecZero );
				m_pGameTrace->VehicleTraceRayWithWater( waterRay, pGameData, &waterTrace );
				impact.flDepth = 1000.0f * waterTrace.fractionleftsolid;
			}
			else
			{
				// Trace down to find the ground or water.
				m_pGameTrace->VehicleTraceRayWithWater( gameRays[i], pGameData, &trace );
			}
		}

		st.rayStart[i] = gameRays[i].m_Start + gameRays[i].m_StartOffset;
		st.rayEnd[i] = st.rayStart[i] + gameRays[i].m_Delta;
		st.rayFraction[i] = trace.fraction;

		impact.bImpactWater = false;
		impact.bImpact = false;
		if ( trace.fraction != 1.0f )
		{
			impact.bImpact = true;
			impact.flDepth = 0.0f;
			if ( trace.contents & MASK_WATER )
				impact.bImpactWater = true;

			impact.impactPoint = SourceToJoltPosition( trace.endpos );
			impact.impactNormal = SourceToJoltDirection( trace.plane.normal );
			impact.nSurfaceProps = trace.surface.surfaceProps;

			const surfacedata_t *pSurfaceData = g_JoltSurfaceProps.GetSurfaceData( trace.surface.surfaceProps );
			impact.flDampening = pSurfaceData ? pSurfaceData->physics.dampening : 0.0f;
			impact.flFriction = pSurfaceData ? pSurfaceData->physics.friction : 0.8f;
		}
	}

	//------------------------------------------------------------------
	// PostRaycasts
	//------------------------------------------------------------------
	for ( int i = 0; i < nPontoons; ++i )
	{
		PontoonImpact_t &impact = impacts[i];

		// Inverted raycast direction while the start point is under water.
		if ( impact.bInWater )
			impact.rayDir = -impact.rayDir;

		if ( impact.bImpact )
		{
			impact.rayDist = ( impact.impactPoint - impact.rayStart ).Length();
			impact.invNormalDotDir = 1.1f / ( fabsf( impact.rayDir.Dot( impact.impactNormal ) ) + 0.1f );
		}
		else
		{
			impact.rayDist = impact.rayLength;
			impact.invNormalDotDir = 1.0f;
			impact.impactNormal = -impact.rayDir;
		}

		// The new pontoon point: the impact point or the full ray distance.
		impact.impactPoint = impact.rayStart + impact.rayDir * impact.rayDist;
		impact.surfaceSpeed = bi.GetPointVelocity( bodyID, impact.impactPoint );
		impact.projectedSurfaceSpeed = impact.surfaceSpeed - impact.impactNormal * impact.surfaceSpeed.Dot( impact.impactNormal );

		Pontoon_t &pontoon = m_pontoons[i];
		pontoon.bInContact = impact.bImpact;
		pontoon.bInWater = impact.bInWater || impact.bImpactWater;
		pontoon.lastImpact = JoltToSourcePosition( impact.impactPoint );
		pontoon.surfaceProps = impact.bImpact ? impact.nSurfaceProps : 0;
	}

	int nContacts = 0;
	for ( int i = 0; i < nPontoons; ++i )
		nContacts += impacts[i].bImpact ? 1 : 0;

	//------------------------------------------------------------------
	// UpdateAirborneState
	//------------------------------------------------------------------
	if ( !nContacts )
	{
		if ( !st.bAirborne )
		{
			st.bAirborne = true;
			st.flAirTime = 0;
			if ( flSpeed < 11.0f )
				st.bWeakJump = true;
		}
		else
		{
			st.flAirTime += dt;
		}
	}
	else
	{
		st.bAirborne = false;
		st.bWeakJump = false;
	}

	//------------------------------------------------------------------
	// Gravity (IVP_Standard_Gravity_Controller, 9.81 m/s^2)
	//------------------------------------------------------------------
	bi.AddImpulse( bodyID, JPH::Vec3( 0, 0, -AIRBOAT_GRAVITY * mass * dt ) );

	//------------------------------------------------------------------
	// Pontoons: ground springs or water buoyancy
	//------------------------------------------------------------------
	for ( int i = 0; i < nPontoons; ++i )
	{
		const PontoonImpact_t &impact = impacts[i];
		if ( impact.bImpact )
		{
			const float flDiff = impact.rayDist - impact.rayLength;
			if ( flDiff >= 0 )
				continue;

			float flForce = -flDiff * st.springConstant[i];
			flForce *= clamp( impact.invNormalDotDir, 0.0f, 3.0f );

			const JPH::Vec3 speedDelta = impact.projectedSurfaceSpeed - impact.surfaceSpeed;
			const float flSpeedAlongRay = speedDelta.Dot( impact.rayDir );
			if ( flSpeedAlongRay > 0 )
				flForce -= st.springDampRelax[i] * flSpeedAlongRay;
			else
				flForce -= st.springDampCompress[i] * flSpeedAlongRay;
			if ( flForce < 0 )
				flForce = 0.0f;

			bi.AddImpulse( bodyID, impact.impactNormal * ( flForce * dt ), impact.impactPoint );
		}
		else if ( impact.bInWater )
		{
			// IVP clamps the depth (inches) against the pontoon height in meters.
			const float flDepth = clamp( impact.flDepth, 0.0f, PONTOON_HEIGHT );
			const float flSubmergedVolume = PONTOON_AREA_2D * flDepth * 0.0254f;
			// 4 pontoon points, each one gets 1/4 of the buoyancy.
			const float flForce = AIRBOAT_BUOYANCY_SCALAR * 0.25f * mass * flSubmergedVolume * 1000.0f;
			bi.AddImpulse( bodyID, upWS * ( flForce * dt ), impact.impactPoint );
		}
	}

	//------------------------------------------------------------------
	// Drag (water + ground friction)
	//------------------------------------------------------------------
	{
		int nPointsInWater = 0;
		int nPointsOnGround = 0;
		float flGroundFriction = 0.0f;
		int surfaceProp[4] = { -1, -1, -1, -1 };
		int surfacePropCount[4] = { 0, 0, 0, 0 };
		int nSurfacePropCount = 0;
		int nMaxSurfacePropIdx = 0;
		CJoltCollisionData frictionData;
		frictionData.m_contactPoint.Init();
		frictionData.m_surfaceNormal.Init();
		frictionData.m_contactSpeed = JoltToSourceVelocity( velocity );

		for ( int i = 0; i < nPontoons; ++i )
		{
			const PontoonImpact_t &impact = impacts[i];
			if ( !impact.bImpact )
				continue;
			if ( impact.bImpactWater )
			{
				nPointsInWater++;
				continue;
			}

			flGroundFriction += impact.flFriction;
			nPointsOnGround++;

			// Which surface prop we hit the most.
			int s;
			for ( s = 0; s < nSurfacePropCount; ++s )
			{
				if ( surfaceProp[s] == impact.nSurfaceProps )
					break;
			}
			if ( s == nSurfacePropCount )
				++nSurfacePropCount;
			surfaceProp[s] = impact.nSurfaceProps;
			if ( ++surfacePropCount[s] > surfacePropCount[nMaxSurfacePropIdx] )
				nMaxSurfacePropIdx = s;

			frictionData.m_contactPoint += JoltToSourcePosition( impact.impactPoint );
			frictionData.m_surfaceNormal += JoltToSourceDirection( impact.impactNormal );
		}

		const int nSurfaceProp = surfaceProp[nMaxSurfacePropIdx];
		if ( nPointsOnGround > 0 )
		{
			frictionData.m_contactPoint /= (float)nPointsOnGround;
			frictionData.m_surfaceNormal /= (float)nPointsOnGround;
			VectorNormalize( frictionData.m_surfaceNormal );
		}

		const JPH::Vec3 negLocal = -localVelocity;
		if ( nPointsInWater )
		{
			// Water drag is directional: the pontoons resist left/right much more than forward/back.
			JPH::Vec3 dragLS( AIRBOAT_WATER_DRAG_LEFT_RIGHT * negLocal.GetX(),
							  AIRBOAT_WATER_DRAG_FORWARD_BACK * negLocal.GetY(),
							  AIRBOAT_WATER_DRAG_UP_DOWN * negLocal.GetZ() );
			dragLS *= flSpeed * mass * dt;
			bi.AddImpulse( bodyID, rotation * dragLS );
		}

		if ( nPointsOnGround && flSpeed > 0 )
		{
			flGroundFriction /= (float)nPointsOnGround;
			float flFrictionDrag = mass * AIRBOAT_GRAVITY * AIRBOAT_DRY_FRICTION_SCALE * flGroundFriction;
			flFrictionDrag /= flSpeed;

			float flEliminatedEnergy = m_pBody->GetEnergy();

			JPH::Vec3 dragLS( AIRBOAT_GROUND_DRAG_LEFT_RIGHT * negLocal.GetX(),
							  AIRBOAT_GROUND_DRAG_FORWARD_BACK * negLocal.GetY(),
							  AIRBOAT_GROUND_DRAG_UP_DOWN * negLocal.GetZ() );
			dragLS *= flFrictionDrag * dt;
			bi.AddImpulse( bodyID, rotation * dragLS );

			// PerformFrictionNotification (sliding sounds).
			flEliminatedEnergy -= m_pBody->GetEnergy();
			IPhysicsCollisionEvent *pEventHandler = m_pEnv->GetCollisionEventHandler();
			if ( pEventHandler && ( m_pBody->CallbackFlags() & CALLBACK_GLOBAL_FRICTION ) )
			{
				flEliminatedEnergy *= dt / mass;
				if ( flEliminatedEnergy > 0.05f )
					pEventHandler->Friction( m_pBody, flEliminatedEnergy, m_pBody->GetMaterialIndexInternal(), nSurfaceProp, &frictionData );
			}
		}
	}

	//------------------------------------------------------------------
	// Turbine (fan)
	//------------------------------------------------------------------
	{
		float flThrust = m_flThrust;
		// Reduce the turbine power during weak jumps and reverse thrust while airborne.
		if ( st.bWeakJump || ( st.bAirborne && flThrust < 0 ) )
			flThrust *= 0.5f;

		const JPH::Vec3 forwardWS = rotation * JPH::Vec3( 0, 1, 0 );
		const float fwdUp = forwardWS.GetZ();
		if ( fwdUp > 0.5f && flThrust > 0 )
			flThrust *= ( 1.0f - fwdUp );		// driving up a slope
		else if ( fwdUp < -0.5f && flThrust < 0 )
			flThrust *= ( 1.0f + fwdUp );		// reversing up a slope

		if ( flThrust != 0.0f )
			bi.AddImpulse( bodyID, forwardWS * ( flThrust * mass * dt ) );
	}

	//------------------------------------------------------------------
	// Steering
	//------------------------------------------------------------------
	{
		const float flLocalForward = localVelocity.GetY();
		if ( m_flSteeringAngle == 0 || m_flThrust != 0 )
		{
			if ( !st.bAnalogSteering )
			{
				if ( m_flThrust < 0 )
					st.bSteeringReversed = true;
				else if ( m_flThrust > 0 || flLocalForward > 0 )
					st.bSteeringReversed = false;
			}
			else
			{
				// Dead zone through the middle of the stick.
				if ( m_flThrust < -2.0f )
					st.bSteeringReversed = true;
				else if ( m_flThrust > 2.0f || flLocalForward > 0 )
					st.bSteeringReversed = false;
			}
		}

		float flForceSteering = 0.0f;
		if ( fabsf( m_flSteeringAngle ) > 0.01f )
		{
			float flSteeringSign = m_flSteeringAngle < 0.0f ? -1.0f : 1.0f;
			if ( st.bSteeringReversed )
				flSteeringSign *= -1.0f;

			const float flPrevSteeringSign = st.flPrevSteeringAngle < 0.0f ? -1.0f : 1.0f;
			if ( fabsf( st.flPrevSteeringAngle ) < 0.01f || flSteeringSign != flPrevSteeringSign )
				st.flSteerTime = 0;

			float flSteerScale;
			if ( !st.bAnalogSteering )
				flSteerScale = RemapValClamped( st.flSteerTime, 0.0f, AIRBOAT_STEERING_INTERVAL, AIRBOAT_STEERING_RATE_MIN, AIRBOAT_STEERING_RATE_MAX );
			else
				flSteerScale = RemapValClamped( fabsf( m_flSteeringAngle ), 0.0f, AIRBOAT_STEERING_INTERVAL, AIRBOAT_STEERING_RATE_MIN, AIRBOAT_STEERING_RATE_MAX );

			flForceSteering = flSteerScale * mass * invDt;
			flForceSteering *= -flSteeringSign;
			st.flSteerTime += dt;
		}

		st.flPrevSteeringAngle = m_flSteeringAngle * ( st.bSteeringReversed ? -1.0f : 1.0f );

		// IVP core-space rot_speed.k[1] is the yaw rate around IVP +y (down) = -local z.
		const float ivpYawRate = -localAngVel.GetZ();
		const float flRotSpeedSign = ivpYawRate < 0.0f ? -1.0f : 1.0f;
		const float flRotationalDrag = AIRBOAT_ROT_DRAG * ivpYawRate * ivpYawRate * mass * invDt * flRotSpeedSign;
		const float flRotationalDamping = AIRBOAT_ROT_DAMPING * fabsf( ivpYawRate ) * mass * invDt * flRotSpeedSign;
		const float flForceRotational = flForceSteering + flRotationalDrag + flRotationalDamping;

		// IVP rot impulse (0,-1,0) * F in core space == local +z * F.
		if ( flForceRotational != 0.0f )
			bi.AddAngularImpulse( bodyID, rotation * JPH::Vec3( 0, 0, flForceRotational ) );
	}

	//------------------------------------------------------------------
	// Keep upright: pitch, then roll (airborne only)
	//------------------------------------------------------------------
	{
		// Reference "up", pitched back by 10 degrees.
		const float c10 = cosf( DEG2RAD( 10.0f ) );
		const float s10 = sinf( DEG2RAD( 10.0f ) );
		const JPH::Vec3 upRef( 0.0f, s10, c10 );
		const JPH::Vec3 goalLocal = invRotation * upWS;

		auto computeCorrection = [&]( JPH::Vec3 goal, JPH::Vec3 &outAxis ) -> float
		{
			goal = goal.NormalizedOr( upRef );
			JPH::Vec3 axis = upRef.Cross( goal );
			const float cosine = upRef.Dot( goal );
			const float sine = axis.Length();
			outAxis = sine > 1e-6f ? axis / sine : JPH::Vec3::sZero();
			return atan2f( sine, cosine );
		};

		// Pitch (disabled during weak jumps).
		if ( !st.bWeakJump )
		{
			JPH::Vec3 goal = goalLocal;
			goal.SetX( upRef.GetX() );		// eliminate roll control
			JPH::Vec3 axis;
			const float angle = computeCorrection( goal, axis );
			if ( nContacts > 0 )
			{
				st.flPitchErrorPrev = angle;
			}
			else
			{
				JPH::Vec3 impulse = axis * ( mass * ( 0.1f * angle + 0.04f * invDt * ( angle - st.flPitchErrorPrev ) ) );
				st.flPitchErrorPrev = angle;
				const float len = impulse.Length();
				const float maxLen = DEG2RAD( 1.5f ) * mass;
				if ( len > maxLen )
					impulse *= maxLen / len;
				if ( len > 0.0f )
					bi.AddAngularImpulse( bodyID, rotation * impulse );
			}
		}

		// Roll.
		{
			JPH::Vec3 goal = goalLocal;
			goal.SetZ( upRef.GetZ() );		// eliminate pitch control
			JPH::Vec3 axis;
			const float angle = computeCorrection( goal, axis );
			if ( nContacts > 0 || fabsf( angle ) < DEG2RAD( 10.0f ) )
			{
				st.flRollErrorPrev = angle;
			}
			else
			{
				JPH::Vec3 impulse = axis * ( mass * ( 0.2f * angle + 0.3f * invDt * ( angle - st.flRollErrorPrev ) ) );
				st.flRollErrorPrev = angle;
				const float len = impulse.Length();
				const float maxLen = DEG2RAD( 2.0f ) * mass;
				if ( len > maxLen )
					impulse *= maxLen / len;
				if ( len > 0.0f )
					bi.AddAngularImpulse( bodyID, rotation * impulse );
			}
		}
	}

	//------------------------------------------------------------------
	// IVP UpdateExtraForces: global angular velocity limit.
	//------------------------------------------------------------------
	if ( m_vehicleParams.body.maxAngularVelocity > 0.0f )
	{
		const JPH::Vec3 angVel = bi.GetAngularVelocity( bodyID );
		const float degPerSec = angVel.Length() * kRadToDeg;
		if ( degPerSec > m_vehicleParams.body.maxAngularVelocity )
			bi.SetAngularVelocity( bodyID, angVel * ( m_vehicleParams.body.maxAngularVelocity / degPerSec ) );
	}
}

//=============================================================================
// PostStep - keep the wheel proxies on the hull, refresh speed
//=============================================================================
void CJoltAirboatController::PostStep( float dt )
{
	(void)dt;
	if ( !m_pBody || !m_pBody->GetBody() )
		return;

	JPH::BodyInterface &bi = m_pEnv->GetBodyInterface();
	const JPH::BodyID bodyID = m_pBody->GetBodyID();
	const bool bActive = bi.IsActive( bodyID );
	const JPH::RMat44 bodyXf = bi.GetWorldTransform( bodyID );
	const JPH::Quat rotation = bi.GetRotation( bodyID );
	const JPH::Vec3 angVel = bi.GetAngularVelocity( bodyID );

	int wheelIndex = 0;
	for ( int iAxle = 0; iAxle < m_vehicleParams.axleCount; ++iAxle )
	{
		const vehicle_axleparams_t &axle = m_vehicleParams.axles[iAxle];
		for ( int w = 0; w < m_vehicleParams.wheelsPerAxle && wheelIndex < VEHICLE_MAX_WHEEL_COUNT; ++w, ++wheelIndex )
		{
			if ( !m_pWheels[wheelIndex] )
				continue;
			Vector position = axle.offset;
			if ( wheelIndex & 1 )
				position += axle.wheelOffset;
			else
				position -= axle.wheelOffset;
			const JPH::RVec3 worldPos = bodyXf * SourceToJoltPosition( position );
			JoltVehicleSyncWheelProxy( m_pEnv, m_pWheels[wheelIndex], worldPos, rotation, bi.GetPointVelocity( bodyID, worldPos ), angVel, bActive );
		}
	}

	const JPH::Vec3 forwardWS = rotation * JPH::Vec3( 0, 1, 0 );
	m_operatingParams.speed = JoltToSourceDistance( forwardWS.Dot( bi.GetLinearVelocity( bodyID ) ) );
}

//=============================================================================
// Queries
//=============================================================================
bool CJoltAirboatController::GetWheelContactPoint( int index, Vector *pContactPoint, int *pSurfaceProps )
{
	if ( index < 0 || index >= m_wheelCount || index >= VEHICLE_MAX_WHEEL_COUNT )
	{
		if ( pContactPoint )
			pContactPoint->Init();
		if ( pSurfaceProps )
			*pSurfaceProps = 0;
		return false;
	}

	const Pontoon_t &pontoon = m_pontoons[index];
	if ( pContactPoint )
		*pContactPoint = pontoon.lastImpact;
	if ( pontoon.bInContact && pSurfaceProps )
		*pSurfaceProps = pontoon.surfaceProps;
	return pontoon.bInContact;
}

void CJoltAirboatController::GetCarSystemDebugData( vehicle_debugcarsystem_t &debugCarSystem )
{
	memset( &debugCarSystem, 0, sizeof( debugCarSystem ) );
	const AirboatState_t &st = GetAirboatState( this );

	// Raycast data only (IVP CPhysics_Airboat::GetCarSystemDebugData).
	const int count = Min( Min( m_wheelCount, 4 ), (int)VEHICLE_DEBUGRENDERDATA_MAX_WHEELS );
	for ( int i = 0; i < count; ++i )
	{
		debugCarSystem.vecWheelRaycasts[i][0] = st.rayStart[i];
		debugCarSystem.vecWheelRaycasts[i][1] = st.rayEnd[i];
		debugCarSystem.vecWheelRaycastImpacts[i] = st.rayStart[i] + ( st.rayEnd[i] - st.rayStart[i] ) * st.rayFraction[i];
		debugCarSystem.vecWheelPos[i] = m_pontoons[i].lastImpact;
	}
}
