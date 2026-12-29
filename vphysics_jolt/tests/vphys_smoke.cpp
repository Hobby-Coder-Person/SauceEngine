//========================================================================
// vphys_smoke.cpp - standalone smoke test for a Source vphysics.dll
//
// Loads "vphysics.dll" from the exe directory (stock IVP or vphysics_jolt),
// exercises IPhysics / IPhysicsCollision / IPhysicsSurfaceProps with no game
// content and prints deterministic PASS/FAIL lines plus numbers so that two
// DLLs can be compared by diffing the output (timings excepted).
//
// Not part of the vphysics_jolt module build (its wscript globs only *.cpp in
// the module's top-level folder). Build with build_smoke.bat.
//========================================================================

#include <windows.h>
#include <stdio.h>
#include <math.h>
#include <float.h>

#include "tier0/platform.h"
#include "tier0/dbg.h"
#include "tier1/interface.h"
#include "appframework/IAppSystem.h"
#include "icvar.h"
#include "mathlib/mathlib.h"
#include "mathlib/vector.h"
#include "cmodel.h"
#include "gametrace.h"
#include "vphysics_interface.h"
#include "vphysics/constraints.h"
#include "vphysics/virtualmesh.h"

//------------------------------------------------------------------------
// globals
//------------------------------------------------------------------------
static IPhysics				*g_pPhys = NULL;
static IPhysicsCollision	*g_pColl = NULL;
static IPhysicsSurfaceProps	*g_pProps = NULL;
static CreateInterfaceFn	g_fnVstdlib = NULL;
static CreateInterfaceFn	g_fnPhysics = NULL;
static int					g_matDefault = 0;
static int					g_nPass = 0, g_nFail = 0, g_nCrash = 0;

static const float	kDt = 0.015f;
static const Vector	kGravity( 0, 0, -600 );
static const unsigned short kAllCallbacks =
	CALLBACK_GLOBAL_COLLISION | CALLBACK_GLOBAL_FRICTION | CALLBACK_GLOBAL_TOUCH |
	CALLBACK_GLOBAL_TOUCH_STATIC | CALLBACK_GLOBAL_COLLIDE_STATIC | CALLBACK_DO_FLUID_SIMULATION;

// App-system factory handed to IPhysics::Connect: cvar comes from vstdlib,
// everything else (filesystem etc.) is reported missing. Neither IVP nor
// Jolt vphysics requires a filesystem in Connect.
static void *AppFactory( const char *pName, int *pRet )
{
	void *p = NULL;
	if ( g_fnVstdlib )
		p = g_fnVstdlib( pName, NULL );
	if ( !p && g_fnPhysics )
		p = g_fnPhysics( pName, NULL );
	if ( pRet )
		*pRet = p ? IFACE_OK : IFACE_FAILED;
	return p;
}

static double NowMs()
{
	static LARGE_INTEGER freq = { 0 };
	if ( !freq.QuadPart )
		QueryPerformanceFrequency( &freq );
	LARGE_INTEGER c;
	QueryPerformanceCounter( &c );
	return (double)c.QuadPart * 1000.0 / (double)freq.QuadPart;
}

static bool VecFinite( const Vector &v )
{
	return _finite( v.x ) && _finite( v.y ) && _finite( v.z );
}

static void Report( const char *name, bool ok, const char *fmt, ... )
{
	char buf[1024];
	va_list ap;
	va_start( ap, fmt );
	_vsnprintf( buf, sizeof( buf ) - 1, fmt, ap );
	buf[sizeof( buf ) - 1] = 0;
	va_end( ap );
	printf( "[%s] %-24s %s\n", ok ? "PASS" : "FAIL", name, buf );
	fflush( stdout );
	if ( ok ) g_nPass++; else g_nFail++;
}

//------------------------------------------------------------------------
// helpers
//------------------------------------------------------------------------
static objectparams_t MakeParams( float mass, float damping = 0.0f, float rotdamping = 0.0f )
{
	objectparams_t p;
	memset( &p, 0, sizeof( p ) );
	p.massCenterOverride = NULL;
	p.mass = mass;
	p.inertia = 1.0f;
	p.damping = damping;
	p.rotdamping = rotdamping;
	p.rotInertiaLimit = 0.05f;
	p.pName = "smoke";
	p.pGameData = NULL;
	p.volume = 0.0f;
	p.dragCoefficient = 1.0f;
	p.enableCollisions = true;
	return p;
}

static IPhysicsEnvironment *MakeEnv()
{
	IPhysicsEnvironment *env = g_pPhys->CreateEnvironment();
	if ( !env )
		return NULL;
	env->SetGravity( kGravity );
	env->SetAirDensity( 2.0f );
	env->SetSimulationTimestep( kDt );
	return env;
}

// floor: 2048x2048x32 box, top face at z=0
static CPhysCollide *MakeFloorCollide()
{
	return g_pColl->BBoxToCollide( Vector( -1024, -1024, -32 ), Vector( 1024, 1024, 0 ) );
}

static CPhysCollide *MakeCubeCollide( float half )
{
	CPhysConvex *pConvex = g_pColl->BBoxToConvex( Vector( -half, -half, -half ), Vector( half, half, half ) );
	if ( !pConvex )
		return NULL;
	return g_pColl->ConvertConvexToCollide( &pConvex, 1 );
}

static IPhysicsObject *MakeFloor( IPhysicsEnvironment *env, CPhysCollide *floorCollide )
{
	objectparams_t p = MakeParams( 1.0f );
	IPhysicsObject *o = env->CreatePolyObjectStatic( floorCollide, g_matDefault, vec3_origin, vec3_angle, &p );
	if ( o )
		o->SetCallbackFlags( kAllCallbacks );
	return o;
}

static IPhysicsObject *MakeBox( IPhysicsEnvironment *env, CPhysCollide *c, const Vector &pos, float mass )
{
	objectparams_t p = MakeParams( mass );
	IPhysicsObject *o = env->CreatePolyObject( c, g_matDefault, pos, vec3_angle, &p );
	if ( o )
	{
		o->SetCallbackFlags( kAllCallbacks );
		o->EnableMotion( true );
		o->EnableGravity( true );
		o->Wake();
	}
	return o;
}

static void Step( IPhysicsEnvironment *env, int n )
{
	for ( int i = 0; i < n; i++ )
		env->Simulate( kDt );
}

static int StepsFor( float seconds )
{
	return (int)( seconds / kDt + 0.5f );
}

//------------------------------------------------------------------------
// collision event counter
//------------------------------------------------------------------------
class CCountEvents : public IPhysicsCollisionEvent
{
public:
	int pre, post, friction, startTouch, endTouch, postSim;
	float maxSpeed;
	CCountEvents() { pre = post = friction = startTouch = endTouch = postSim = 0; maxSpeed = 0; }
	virtual void PreCollision( vcollisionevent_t * ) { pre++; }
	virtual void PostCollision( vcollisionevent_t *e ) { post++; if ( e && e->collisionSpeed > maxSpeed ) maxSpeed = e->collisionSpeed; }
	virtual void Friction( IPhysicsObject *, float, int, int, IPhysicsCollisionData * ) { friction++; }
	virtual void StartTouch( IPhysicsObject *, IPhysicsObject *, IPhysicsCollisionData * ) { startTouch++; }
	virtual void EndTouch( IPhysicsObject *, IPhysicsObject *, IPhysicsCollisionData * ) { endTouch++; }
	virtual void FluidStartTouch( IPhysicsObject *, IPhysicsFluidController * ) {}
	virtual void FluidEndTouch( IPhysicsObject *, IPhysicsFluidController * ) {}
	virtual void PostSimulationFrame() { postSim++; }
};

static CCountEvents g_restEvents;
static bool g_restEventsValid = false;

//------------------------------------------------------------------------
// 1. free fall
//------------------------------------------------------------------------
static int Test_FreeFall()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !cube ) { Report( "1.freefall", false, "setup failed env=%p cube=%p", env, cube ); return 0; }

	IPhysicsObject *box = MakeBox( env, cube, Vector( 0, 0, 500 ), 10.0f );
	box->EnableDrag( false );
	int n = StepsFor( 1.0f );
	Step( env, n );
	Vector pos, vel; QAngle ang;
	box->GetPosition( &pos, &ang );
	box->GetVelocity( &vel, NULL );
	// Use the backend's own simulated clock: a backend may run one more or
	// less internal step than n (IVP runs n+1 PSIs here).
	float tReq = n * kDt;
	float t = env->GetSimulationTime();
	if ( t <= 0.0f ) t = tReq;
	float expectZ = 500.0f - 0.5f * 600.0f * t * t;
	bool ok = VecFinite( pos ) && fabsf( pos.z - expectZ ) < 10.0f;
	Report( "1.freefall", ok, "steps=%d t_req=%.3f t_sim=%.3f z=%.2f expected=%.2f err=%.2f (vs 1s analytic 200: %.2f) vz=%.2f (expect %.2f) mass=%.2f",
		n, tReq, t, pos.z, expectZ, pos.z - expectZ, pos.z - 200.0f, vel.z, -600.0f * t, box->GetMass() );

	env->DestroyObject( box );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
	return 1;
}

//------------------------------------------------------------------------
// 2. resting contact (+ 6. event counts recorded here)
//------------------------------------------------------------------------
static int Test_Resting()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *floorC = MakeFloorCollide();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !floorC || !cube ) { Report( "2.resting", false, "setup failed" ); return 0; }

	g_restEvents = CCountEvents();
	env->SetCollisionEventHandler( &g_restEvents );

	IPhysicsObject *floor = MakeFloor( env, floorC );
	IPhysicsObject *box = MakeBox( env, cube, Vector( 0, 0, 100 ), 10.0f );
	Step( env, StepsFor( 3.0f ) );

	Vector pos, vel; AngularImpulse angVel; QAngle ang;
	box->GetPosition( &pos, &ang );
	box->GetVelocity( &vel, &angVel );
	float bottom = pos.z - 8.0f;
	bool asleep = box->IsAsleep();
	float speed = vel.Length();
	bool ok = VecFinite( pos ) && fabsf( bottom ) < 1.5f && ( asleep || speed < 1.0f );
	Report( "2.resting", ok, "center z=%.3f bottom=%.3f speed=%.4f angspeed=%.4f asleep=%d ang=(%.2f %.2f %.2f)",
		pos.z, bottom, speed, angVel.Length(), asleep ? 1 : 0, ang.x, ang.y, ang.z );
	g_restEventsValid = true;

	env->SetCollisionEventHandler( NULL );
	env->DestroyObject( box );
	env->DestroyObject( floor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
	g_pColl->DestroyCollide( floorC );
	return 1;
}

//------------------------------------------------------------------------
// 3. sphere roll / friction
//------------------------------------------------------------------------
static int Test_SphereRoll()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *floorC = MakeFloorCollide();
	if ( !env || !floorC ) { Report( "3.sphere_roll", false, "setup failed" ); return 0; }
	IPhysicsObject *floor = MakeFloor( env, floorC );

	objectparams_t p = MakeParams( 10.0f );
	const float r = 8.0f;
	IPhysicsObject *ball = env->CreateSphereObject( r, g_matDefault, Vector( 0, 0, r + 0.1f ), vec3_angle, &p, false );
	if ( !ball ) { Report( "3.sphere_roll", false, "CreateSphereObject returned NULL" ); return 0; }
	ball->SetCallbackFlags( kAllCallbacks );
	ball->Wake();
	Vector v0( 200, 0, 0 );
	ball->SetVelocity( &v0, NULL );

	Step( env, StepsFor( 3.0f ) );
	Vector pos, vel; QAngle ang; AngularImpulse av;
	ball->GetPosition( &pos, &ang );
	ball->GetVelocity( &vel, &av );
	float dist = pos.x;
	// must have moved forward, not tunnelled/flown, and stayed on the floor
	bool ok = VecFinite( pos ) && dist > 50.0f && dist < 200.0f * 3.0f + 1.0f && fabsf( pos.z - r ) < 2.0f && fabsf( pos.y ) < 5.0f;
	Report( "3.sphere_roll", ok, "dist=%.2f z=%.3f y=%.3f vx=%.2f angvel_y=%.2f deg/s (rolling expects %.2f)",
		dist, pos.z, pos.y, vel.x, av.y, vel.x / r * ( 180.0f / M_PI_F ) );

	env->DestroyObject( ball );
	env->DestroyObject( floor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( floorC );
	return 1;
}

//------------------------------------------------------------------------
// 4. collision trace
//------------------------------------------------------------------------
static int Test_Trace()
{
	CPhysCollide *floorC = MakeFloorCollide();
	if ( !floorC ) { Report( "4.trace_ray", false, "setup failed" ); return 0; }

	trace_t tr;
	memset( &tr, 0, sizeof( tr ) );
	g_pColl->TraceBox( Vector( 10, 20, 100 ), Vector( 10, 20, -100 ), vec3_origin, vec3_origin, floorC, vec3_origin, vec3_angle, &tr );
	bool ok = fabsf( tr.fraction - 0.5f ) < 0.01f && fabsf( tr.endpos.z ) < 0.5f && tr.plane.normal.z > 0.99f && !tr.startsolid;
	Report( "4.trace_ray", ok, "frac=%.4f end=(%.2f %.2f %.3f) n=(%.3f %.3f %.3f) startsolid=%d allsolid=%d",
		tr.fraction, tr.endpos.x, tr.endpos.y, tr.endpos.z, tr.plane.normal.x, tr.plane.normal.y, tr.plane.normal.z, tr.startsolid, tr.allsolid );

	memset( &tr, 0, sizeof( tr ) );
	g_pColl->TraceBox( Vector( 0, 0, 100 ), Vector( 0, 0, -100 ), Vector( -4, -4, -4 ), Vector( 4, 4, 4 ), floorC, vec3_origin, vec3_angle, &tr );
	ok = fabsf( tr.fraction - 0.48f ) < 0.01f && fabsf( tr.endpos.z - 4.0f ) < 0.5f && tr.plane.normal.z > 0.99f;
	Report( "4.trace_box", ok, "frac=%.4f (expect 0.48) end z=%.3f n.z=%.3f", tr.fraction, tr.endpos.z, tr.plane.normal.z );

	// miss: ray that ends above the floor
	memset( &tr, 0, sizeof( tr ) );
	g_pColl->TraceBox( Vector( 0, 0, 100 ), Vector( 0, 0, 10 ), vec3_origin, vec3_origin, floorC, vec3_origin, vec3_angle, &tr );
	ok = tr.fraction > 0.999f;
	Report( "4.trace_miss", ok, "frac=%.4f", tr.fraction );

	g_pColl->DestroyCollide( floorC );
	return 1;
}

//------------------------------------------------------------------------
// 5. ballsocket pendulum
//------------------------------------------------------------------------
static int Test_Pendulum()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !cube ) { Report( "5.pendulum", false, "setup failed" ); return 0; }

	const Vector anchorPos( 0, 0, 300 );
	objectparams_t pa = MakeParams( 1.0f );
	IPhysicsObject *anchor = env->CreateSphereObject( 2.0f, g_matDefault, anchorPos, vec3_angle, &pa, true );
	IPhysicsObject *box = MakeBox( env, cube, Vector( 100, 0, 300 ), 10.0f );
	box->EnableDrag( false );

	constraint_ballsocketparams_t bs;
	bs.Defaults();
	bs.InitWithCurrentObjectState( anchor, box, anchorPos );
	IPhysicsConstraint *c = env->CreateBallsocketConstraint( anchor, box, NULL, bs );
	if ( !c ) { Report( "5.pendulum", false, "CreateBallsocketConstraint returned NULL" ); return 0; }

	float minD = 1e9f, maxD = -1e9f, minZ = 1e9f;
	int n = StepsFor( 2.0f );
	for ( int i = 0; i < n; i++ )
	{
		env->Simulate( kDt );
		Vector pos; box->GetPosition( &pos, NULL );
		float d = ( pos - anchorPos ).Length();
		minD = MIN( minD, d ); maxD = MAX( maxD, d ); minZ = MIN( minZ, pos.z );
	}
	Vector pos; box->GetPosition( &pos, NULL );
	float swingDeg = RAD2DEG( atan2f( pos.x, anchorPos.z - pos.z ) );	// 0 = hanging straight down
	bool ok = VecFinite( pos ) && ( maxD - minD ) < 3.0f && minZ < 300.0f - 50.0f;
	Report( "5.pendulum", ok, "after 2s pos=(%.2f %.2f %.2f) swing=%.1f deg from vertical, lowest z=%.2f, dist min=%.2f max=%.2f drift=%.3f",
		pos.x, pos.y, pos.z, swingDeg, minZ, minD, maxD, maxD - minD );

	env->DestroyConstraint( c );
	env->DestroyObject( box );
	env->DestroyObject( anchor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
	return 1;
}

//------------------------------------------------------------------------
// 6. collision events (recorded during test 2)
//------------------------------------------------------------------------
static int Test_Events()
{
	if ( !g_restEventsValid ) { Report( "6.collision_events", false, "test 2 did not complete" ); return 0; }
	const CCountEvents &e = g_restEvents;
	bool ok = e.post >= 1 && e.pre == e.post && e.startTouch >= 1;
	Report( "6.collision_events", ok, "pre=%d post=%d startTouch=%d endTouch=%d friction=%d postSimFrame=%d maxImpactSpeed=%.1f",
		e.pre, e.post, e.startTouch, e.endTouch, e.friction, e.postSim, e.maxSpeed );
	return 1;
}

//------------------------------------------------------------------------
// 7. stress: 200 boxes
//------------------------------------------------------------------------
static int Test_Stress()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *floorC = MakeFloorCollide();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !floorC || !cube ) { Report( "7.stress_200", false, "setup failed" ); return 0; }
	IPhysicsObject *floor = MakeFloor( env, floorC );

	const int N = 200;
	IPhysicsObject *boxes[N];
	// 10x10 grid, 2 layers, 4-inch gaps; second layer offset so boxes land on boxes
	for ( int i = 0; i < N; i++ )
	{
		int layer = i / 100, gx = ( i % 100 ) % 10, gy = ( i % 100 ) / 10;
		Vector p( ( gx - 4.5f ) * 20.0f + layer * 4.0f, ( gy - 4.5f ) * 20.0f, 20.0f + layer * 40.0f );
		boxes[i] = MakeBox( env, cube, p, 10.0f );
	}

	int n = StepsFor( 5.0f );
	double total = 0, worst = 0;
	for ( int s = 0; s < n; s++ )
	{
		double t0 = NowMs();
		env->Simulate( kDt );
		double dt = NowMs() - t0;
		total += dt; if ( dt > worst ) worst = dt;
	}

	int nan = 0, fell = 0, asleep = 0;
	float minZ = 1e9f, maxZ = -1e9f;
	for ( int i = 0; i < N; i++ )
	{
		Vector pos; boxes[i]->GetPosition( &pos, NULL );
		if ( !VecFinite( pos ) ) { nan++; continue; }
		if ( pos.z < 0.0f ) fell++;
		if ( boxes[i]->IsAsleep() ) asleep++;
		minZ = MIN( minZ, pos.z ); maxZ = MAX( maxZ, pos.z );
	}
	bool ok = nan == 0 && fell == 0;
	Report( "7.stress_200", ok, "steps=%d avg=%.3f ms/step worst=%.3f ms total=%.1f ms nan=%d fell=%d asleep=%d/%d z[min=%.2f max=%.2f] active=%d",
		n, total / n, worst, total, nan, fell, asleep, N, minZ, maxZ, env->GetActiveObjectCount() );

	for ( int i = 0; i < N; i++ )
		env->DestroyObject( boxes[i] );
	env->DestroyObject( floor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
	g_pColl->DestroyCollide( floorC );
	return 1;
}

//------------------------------------------------------------------------
// 8. teardown: destroy a populated environment (objects, constraint,
//    event handler still set) without destroying objects first
//------------------------------------------------------------------------
static int Test_Teardown()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *floorC = MakeFloorCollide();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !floorC || !cube ) { Report( "8.teardown", false, "setup failed" ); return 0; }

	static CCountEvents ev;
	env->SetCollisionEventHandler( &ev );
	IPhysicsObject *floor = MakeFloor( env, floorC );
	IPhysicsObject *a = MakeBox( env, cube, Vector( 0, 0, 40 ), 10.0f );
	IPhysicsObject *b = MakeBox( env, cube, Vector( 0, 0, 80 ), 10.0f );
	constraint_ballsocketparams_t bs;
	bs.Defaults();
	bs.InitWithCurrentObjectState( a, b, Vector( 0, 0, 60 ) );
	IPhysicsConstraint *c = env->CreateBallsocketConstraint( a, b, NULL, bs );
	Step( env, 20 );

	// explicit teardown in game order: constraint, objects, environment
	if ( c ) env->DestroyConstraint( c );
	env->DestroyObject( b );
	env->DestroyObject( a );
	env->DestroyObject( floor );
	env->SetCollisionEventHandler( NULL );
	g_pPhys->DestroyEnvironment( env );

	// second env: destroy with live objects (engine does this on map change via quick delete)
	IPhysicsEnvironment *env2 = MakeEnv();
	env2->SetQuickDelete( true );
	for ( int i = 0; i < 10; i++ )
		MakeBox( env2, cube, Vector( 0, 0, 20.0f + i * 20.0f ), 5.0f );
	MakeFloor( env2, floorC );
	Step( env2, 10 );
	g_pPhys->DestroyEnvironment( env2 );

	g_pColl->DestroyCollide( cube );
	g_pColl->DestroyCollide( floorC );
	Report( "8.teardown", true, "constraint=%s destroyed env x2 (explicit + quick-delete with 11 live objects)", c ? "yes" : "NULL" );
	return 1;
}

//------------------------------------------------------------------------
// 10. displacement-style floors: CLOCKWISE triangles (seen from above, the
//     way CDispCollTri stores them: normal = (v2-v0) x (v1-v0)), built as a
//     polysoup and as a virtual mesh. A dropped box must rest on top.
//------------------------------------------------------------------------
static const int	kDispCells = 4;			// cells per side
static const float	kDispHalf = 512.0f;		// floor spans [-512, 512]^2 at z = 0
static Vector		g_dispVerts[( kDispCells + 1 ) * ( kDispCells + 1 )];
static unsigned short g_dispIndices[kDispCells * kDispCells * 6];
static int			g_dispTriCount = 0;

static void BuildDispGrid()
{
	const float step = 2.0f * kDispHalf / kDispCells;
	for ( int y = 0; y <= kDispCells; y++ )
		for ( int x = 0; x <= kDispCells; x++ )
			g_dispVerts[y * ( kDispCells + 1 ) + x].Init( -kDispHalf + x * step, -kDispHalf + y * step, 0.0f );
	int n = 0;
	for ( int y = 0; y < kDispCells; y++ )
	{
		for ( int x = 0; x < kDispCells; x++ )
		{
			const unsigned short v00 = (unsigned short)( y * ( kDispCells + 1 ) + x ), v10 = v00 + 1;
			const unsigned short v01 = (unsigned short)( v00 + kDispCells + 1 ), v11 = v01 + 1;
			// clockwise from +z: (0,0)->(0,1)->(1,1) and (0,0)->(1,1)->(1,0)
			g_dispIndices[n++] = v00; g_dispIndices[n++] = v01; g_dispIndices[n++] = v11;
			g_dispIndices[n++] = v00; g_dispIndices[n++] = v11; g_dispIndices[n++] = v10;
		}
	}
	g_dispTriCount = n / 3;
}

class CDispMeshEvents : public IVirtualMeshEvent
{
public:
	virtual void GetVirtualMesh( void *, virtualmeshlist_t *pList )
	{
		pList->pVerts = g_dispVerts;
		pList->vertexCount = ARRAYSIZE( g_dispVerts );
		pList->triangleCount = g_dispTriCount;
		pList->indexCount = g_dispTriCount * 3;
		pList->surfacePropsIndex = g_matDefault;
		pList->pHull = NULL;
		memcpy( pList->indices, g_dispIndices, sizeof( unsigned short ) * g_dispTriCount * 3 );
	}
	virtual void GetWorldspaceBounds( void *, Vector *pMins, Vector *pMaxs )
	{
		pMins->Init( -kDispHalf, -kDispHalf, -1.0f );
		pMaxs->Init( kDispHalf, kDispHalf, 1.0f );
	}
	virtual void GetTrianglesInSphere( void *, const Vector &, float, virtualmeshtrianglelist_t *pList )
	{
		pList->triangleCount = g_dispTriCount;
		for ( int i = 0; i < g_dispTriCount; i++ )
			pList->triangleIndices[i] = (unsigned short)i;
	}
};
static CDispMeshEvents g_dispEvents;

// Drops an 8-inch-half cube on a static floor collide; reports where it ends.
// bRayTest: also trace a ray down onto it (skipped for virtual meshes: stock
// IVP crashes in IPhysicsCollision::TraceBox against a virtual mesh; the
// engine never traces those, it uses the CM displacement trees instead).
static void DropBoxOn( const char *name, CPhysCollide *floorC, bool bRayTest )
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !floorC || !cube ) { Report( name, false, "setup failed env=%p floor=%p cube=%p", env, floorC, cube ); return; }

	IPhysicsObject *floor = MakeFloor( env, floorC );
	// over the middle of a cell, away from the shared diagonal
	IPhysicsObject *box = MakeBox( env, cube, Vector( 100, 220, 100 ), 10.0f );
	if ( !floor || !box ) { Report( name, false, "object creation failed floor=%p box=%p", floor, box ); return; }
	Step( env, StepsFor( 3.0f ) );

	Vector pos, vel; QAngle ang;
	box->GetPosition( &pos, &ang );
	box->GetVelocity( &vel, NULL );
	const float bottom = pos.z - 8.0f;
	bool ok = VecFinite( pos ) && fabsf( bottom ) < 1.5f && ( box->IsAsleep() || vel.Length() < 1.0f );
	Report( name, ok, "center z=%.3f bottom=%.3f (expect ~0, fell through if < 0) speed=%.4f asleep=%d",
		pos.z, bottom, vel.Length(), box->IsAsleep() ? 1 : 0 );

	// a ray straight down must also stop on the floor (two sided / correct winding)
	if ( bRayTest )
	{
	trace_t tr;
	memset( &tr, 0, sizeof( tr ) );
	g_pColl->TraceBox( Vector( 100, 220, 100 ), Vector( 100, 220, -100 ), vec3_origin, vec3_origin, floorC, vec3_origin, vec3_angle, &tr );
	char rayName[64];
	_snprintf( rayName, sizeof( rayName ) - 1, "%s_ray", name ); rayName[sizeof( rayName ) - 1] = 0;
	Report( rayName, fabsf( tr.fraction - 0.5f ) < 0.01f && tr.plane.normal.z > 0.99f, "frac=%.4f end z=%.3f n.z=%.3f", tr.fraction, tr.endpos.z, tr.plane.normal.z );
	}

	env->DestroyObject( box );
	env->DestroyObject( floor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
}

static int Test_DispSoupFloor()
{
	BuildDispGrid();
	CPhysPolysoup *soup = g_pColl->PolysoupCreate();
	if ( !soup ) { Report( "10.cw_soup_floor", false, "PolysoupCreate returned NULL" ); return 0; }
	for ( int t = 0; t < g_dispTriCount; t++ )
		g_pColl->PolysoupAddTriangle( soup, g_dispVerts[g_dispIndices[t * 3 + 0]], g_dispVerts[g_dispIndices[t * 3 + 1]], g_dispVerts[g_dispIndices[t * 3 + 2]], 0 );
	CPhysCollide *floorC = g_pColl->ConvertPolysoupToCollide( soup, false );
	g_pColl->PolysoupDestroy( soup );
	DropBoxOn( "10.cw_soup_floor", floorC, true );
	if ( floorC )
		g_pColl->DestroyCollide( floorC );
	return 1;
}

static int Test_DispVirtualMeshFloor()
{
	BuildDispGrid();
	if ( !g_pColl->SupportsVirtualMesh() ) { Report( "11.cw_vmesh_floor", false, "SupportsVirtualMesh() == false" ); return 0; }
	virtualmeshparams_t params;
	params.pMeshEventHandler = &g_dispEvents;
	params.userData = NULL;
	params.buildOuterHull = false;
	CPhysCollide *floorC = g_pColl->CreateVirtualMesh( params );
	DropBoxOn( "11.cw_vmesh_floor", floorC, false );
	if ( floorC )
		g_pColl->DestroyCollide( floorC );
	return 1;
}

//------------------------------------------------------------------------
// SEH guard (no C++ objects in this frame)
//------------------------------------------------------------------------
typedef int ( *TestFn )();
static void RunGuarded( const char *name, TestFn fn )
{
	__try
	{
		fn();
	}
	__except ( EXCEPTION_EXECUTE_HANDLER )
	{
		printf( "[CRASH] %-24s exception 0x%08lX\n", name, GetExceptionCode() );
		fflush( stdout );
		g_nCrash++;
	}
}

static const char kSurfaceProps[] =
	"\"default\"\n"
	"{\n"
	"\t\"density\"\t\"2000\"\n"
	"\t\"elasticity\"\t\"0.25\"\n"
	"\t\"friction\"\t\"0.8\"\n"
	"\t\"dampening\"\t\"0.0\"\n"
	"\t\"thickness\"\t\"0\"\n"
	"\t\"audioreflectivity\"\t\"0.66\"\n"
	"\t\"audiohardnessfactor\"\t\"1.0\"\n"
	"\t\"audioroughnessfactor\"\t\"1.0\"\n"
	"\t\"scrapeRoughThreshold\"\t\"0.5\"\n"
	"\t\"impactHardThreshold\"\t\"0.5\"\n"
	"\t\"gamematerial\"\t\"C\"\n"
	"}\n";

//------------------------------------------------------------------------
// 12. Wake() without simulation (dedicated server with no clients calls
//     Simulate(0) every frame). IVP only queues the wake until the next PSI,
//     so the active list must stay empty until a real step runs, and the
//     object must fall asleep again once it is simulated at rest.
//------------------------------------------------------------------------
static int Test_WakeWithoutStep()
{
	IPhysicsEnvironment *env = MakeEnv();
	CPhysCollide *floorC = MakeFloorCollide();
	CPhysCollide *cube = MakeCubeCollide( 8 );
	if ( !env || !floorC || !cube ) { Report( "12.wake_without_step", false, "setup failed" ); return 0; }

	IPhysicsObject *floor = MakeFloor( env, floorC );
	IPhysicsObject *box = MakeBox( env, cube, Vector( 0, 0, 8.05f ), 10.0f );
	box->Sleep();
	env->Simulate( 0.0f );
	box->Wake();
	for ( int i = 0; i < 20; ++i )
		env->Simulate( 0.0f );
	const int activeNoStep = env->GetActiveObjectCount();
	const bool pendingAwake = !box->IsAsleep();
	Step( env, 1 );
	const int activeAfterStep = env->GetActiveObjectCount();
	Step( env, StepsFor( 3.0f ) );
	const int activeSettled = env->GetActiveObjectCount();
	const bool asleep = box->IsAsleep();

	const bool ok = activeNoStep == 0 && pendingAwake && activeAfterStep == 1 && activeSettled == 0 && asleep;
	Report( "12.wake_without_step", ok, "active: after Simulate(0)=%d (expect 0) pendingAwake=%d, after 1 step=%d (expect 1), after 3s=%d (expect 0) asleep=%d",
		activeNoStep, pendingAwake ? 1 : 0, activeAfterStep, activeSettled, asleep ? 1 : 0 );

	env->DestroyObject( box );
	env->DestroyObject( floor );
	g_pPhys->DestroyEnvironment( env );
	g_pColl->DestroyCollide( cube );
	g_pColl->DestroyCollide( floorC );
	return 1;
}

static bool Startup()
{
	HMODULE hVstd = LoadLibraryA( "vstdlib.dll" );
	if ( hVstd )
		g_fnVstdlib = (CreateInterfaceFn)GetProcAddress( hVstd, "CreateInterface" );
	HMODULE hPhys = LoadLibraryA( "vphysics.dll" );
	if ( !hPhys ) { printf( "FATAL: LoadLibrary(vphysics.dll) failed, err=%lu\n", GetLastError() ); return false; }
	char path[MAX_PATH]; GetModuleFileNameA( hPhys, path, sizeof( path ) );
	printf( "vphysics: %s\n", path );
	g_fnPhysics = (CreateInterfaceFn)GetProcAddress( hPhys, "CreateInterface" );
	if ( !g_fnPhysics ) { printf( "FATAL: vphysics.dll has no CreateInterface\n" ); return false; }

	g_pPhys = (IPhysics *)g_fnPhysics( VPHYSICS_INTERFACE_VERSION, NULL );
	g_pColl = (IPhysicsCollision *)g_fnPhysics( VPHYSICS_COLLISION_INTERFACE_VERSION, NULL );
	g_pProps = (IPhysicsSurfaceProps *)g_fnPhysics( VPHYSICS_SURFACEPROPS_INTERFACE_VERSION, NULL );
	printf( "interfaces: IPhysics=%s IPhysicsCollision=%s IPhysicsSurfaceProps=%s cvar=%s\n",
		g_pPhys ? "ok" : "MISSING", g_pColl ? "ok" : "MISSING", g_pProps ? "ok" : "MISSING",
		AppFactory( CVAR_INTERFACE_VERSION, NULL ) ? "ok" : "MISSING" );
	if ( !g_pPhys || !g_pColl || !g_pProps )
		return false;

	IAppSystem *pCvar = (IAppSystem *)AppFactory( CVAR_INTERFACE_VERSION, NULL );
	if ( pCvar )
	{
		pCvar->Connect( AppFactory );
		pCvar->Init();
	}
	if ( !g_pPhys->Connect( AppFactory ) ) { printf( "FATAL: IPhysics::Connect failed\n" ); return false; }
	if ( g_pPhys->Init() != INIT_OK ) { printf( "FATAL: IPhysics::Init failed\n" ); return false; }

	int n = g_pProps->ParseSurfaceData( "smoke_surfaceproperties.txt", kSurfaceProps );
	g_matDefault = g_pProps->GetSurfaceIndex( "default" );
	float density = 0, thick = 0, fric = 0, elast = 0;
	if ( g_matDefault >= 0 )
		g_pProps->GetPhysicsProperties( g_matDefault, &density, &thick, &fric, &elast );
	Report( "0.surfaceprops", g_matDefault >= 0 && fabsf( fric - 0.8f ) < 0.001f,
		"parsed=%d count=%d default=%d density=%.1f friction=%.2f elasticity=%.2f",
		n, g_pProps->SurfacePropCount(), g_matDefault, density, fric, elast );
	if ( g_matDefault < 0 ) g_matDefault = 0;
	return true;
}

static int DoShutdown()
{
	g_pPhys->Shutdown();
	g_pPhys->Disconnect();
	return 1;
}

int main( int argc, char **argv )
{
	setvbuf( stdout, NULL, _IONBF, 0 );
	// load DLLs from the exe directory first
	char dir[MAX_PATH]; GetModuleFileNameA( NULL, dir, sizeof( dir ) );
	char *slash = strrchr( dir, '\\' ); if ( slash ) *slash = 0;
	SetDllDirectoryA( dir );
	SetCurrentDirectoryA( dir );

	printf( "vphys_smoke: dt=%.3f gravity=(%.0f %.0f %.0f)\n", kDt, kGravity.x, kGravity.y, kGravity.z );
	if ( !Startup() )
		return 2;

	RunGuarded( "1.freefall", Test_FreeFall );
	RunGuarded( "2.resting", Test_Resting );
	RunGuarded( "3.sphere_roll", Test_SphereRoll );
	RunGuarded( "4.trace", Test_Trace );
	RunGuarded( "5.pendulum", Test_Pendulum );
	RunGuarded( "6.collision_events", Test_Events );
	RunGuarded( "7.stress_200", Test_Stress );
	RunGuarded( "8.teardown", Test_Teardown );
	RunGuarded( "10.cw_soup_floor", Test_DispSoupFloor );
	RunGuarded( "11.cw_vmesh_floor", Test_DispVirtualMeshFloor );
	RunGuarded( "12.wake_without_step", Test_WakeWithoutStep );
	RunGuarded( "9.shutdown", DoShutdown );

	printf( "SUMMARY: pass=%d fail=%d crash=%d\n", g_nPass, g_nFail, g_nCrash );
	return ( g_nFail || g_nCrash ) ? 1 : 0;
}
