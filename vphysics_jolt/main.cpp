//=============================================================================
// vphysics_jolt - module entry, Jolt global state and CPhysicsJolt (IPhysics).
//
//   * Jolt allocator hooks -> Source allocator (g_pMemAlloc / memoverride)
//   * Jolt Trace / AssertFailed -> Msg / Warning
//   * JPH::Factory + RegisterTypes (JoltEnsureInitialized, std::call_once)
//   * shared JPH::JobSystemThreadPool (JoltGetJobSystem, lazy)
//   * CPhysicsJolt, exported as VPHYSICS_INTERFACE_VERSION ("VPhysics031").
//     IPhysicsCollision and IPhysicsSurfaceProps are exported from
//     physics_collide.cpp / physics_surfaceprops.cpp; the module's
//     CreateInterface comes from tier1 (interface.cpp) as with IVP.
//=============================================================================

#include "jolt_internal.h"

#include <stdarg.h>
#include "tier0/memalloc.h"
#include "tier1/convar.h"

//=============================================================================
// ConVars
//=============================================================================
static ConVar jolt_threads( "jolt_threads", "-1", FCVAR_NONE,
	"Number of Jolt physics worker threads (-1 = hardware threads - 1, capped). "
	"Takes effect the next time the physics job system is created." );

//=============================================================================
// Globals
//=============================================================================
JoltPhysicsSystemGlobals g_JoltGlobals;

static std::once_flag	s_JoltInitOnce;
static std::mutex		s_JoltJobSystemMutex;

//=============================================================================
// Jolt allocator hooks -> Source allocator
//
// Unaligned blocks go through g_pMemAlloc directly (or the CRT when the
// malloc override is compiled out). Aligned blocks use the tier0
// MemAlloc_*Aligned helpers, which are built on the same allocator.
//=============================================================================
namespace
{
#if !defined(STEAM) && !defined(NO_MALLOC_OVERRIDE)
	void *JoltAllocate( size_t inSize )
	{
		return g_pMemAlloc->Alloc( inSize );
	}

	void *JoltReallocate( void *inBlock, size_t /*inOldSize*/, size_t inNewSize )
	{
		return g_pMemAlloc->Realloc( inBlock, inNewSize );
	}

	void JoltFree( void *inBlock )
	{
		if ( inBlock )
			g_pMemAlloc->Free( inBlock );
	}
#else
	void *JoltAllocate( size_t inSize )
	{
		return malloc( inSize );
	}

	void *JoltReallocate( void *inBlock, size_t /*inOldSize*/, size_t inNewSize )
	{
		return realloc( inBlock, inNewSize );
	}

	void JoltFree( void *inBlock )
	{
		free( inBlock );
	}
#endif

	void *JoltAlignedAllocate( size_t inSize, size_t inAlignment )
	{
		// tier0 helpers require a power of two >= pointer size.
		if ( inAlignment < sizeof( void * ) )
			inAlignment = sizeof( void * );
		return MemAlloc_AllocAligned( inSize, inAlignment );
	}

	void JoltAlignedFree( void *inBlock )
	{
		if ( inBlock )
			MemAlloc_FreeAligned( inBlock );
	}

	//-------------------------------------------------------------------------
	// Trace / assert hooks
	//-------------------------------------------------------------------------
	void JoltTraceImpl( const char *inFMT, ... )
	{
		char buffer[2048];
		va_list list;
		va_start( list, inFMT );
		V_vsnprintf( buffer, sizeof( buffer ), inFMT, list );
		va_end( list );
		Msg( "[Jolt] %s\n", buffer );
	}

#ifdef JPH_ENABLE_ASSERTS
	bool JoltAssertFailedImpl( const char *inExpression, const char *inMessage, const char *inFile, JPH::uint inLine )
	{
		Warning( "[Jolt] Assertion failed: %s%s%s (%s:%u)\n",
			inExpression ? inExpression : "",
			inMessage ? " - " : "",
			inMessage ? inMessage : "",
			inFile ? inFile : "?", (unsigned int)inLine );
		// Do not break into the debugger: keep the game running like a
		// failed Source Assert in release-with-asserts builds.
		return false;
	}
#endif

	int ComputeWorkerThreadCount()
	{
		int nThreads = jolt_threads.GetInt();
		if ( nThreads < 0 )
		{
			const int nHardware = (int)std::thread::hardware_concurrency();
			nThreads = Min( nHardware - 1, kJoltMaxWorkerThreads );
		}
		// Always at least one worker; never more than the hardware can use
		// sensibly (explicit values are still capped to avoid runaway pools).
		return Clamp( nThreads, 1, 64 );
	}
}

//=============================================================================
// Global init / shutdown
//=============================================================================
void JoltEnsureInitialized()
{
	std::call_once( s_JoltInitOnce, []()
	{
		JPH::Allocate			= JoltAllocate;
		JPH::Reallocate			= JoltReallocate;
		JPH::Free				= JoltFree;
		JPH::AlignedAllocate	= JoltAlignedAllocate;
		JPH::AlignedFree		= JoltAlignedFree;

		JPH::Trace = JoltTraceImpl;
#ifdef JPH_ENABLE_ASSERTS
		JPH::AssertFailed = JoltAssertFailedImpl;
#endif

		if ( !JPH::VerifyJoltVersionID() )
		{
			Warning( "vphysics_jolt: Jolt library ABI/defines do not match this module (check JPH_* defines)\n" );
		}

		if ( !JPH::Factory::sInstance )
			JPH::Factory::sInstance = new JPH::Factory();

		JPH::RegisterTypes();

		g_JoltGlobals.bInitialized = true;
	} );
}

JPH::JobSystem *JoltGetJobSystem()
{
	JoltEnsureInitialized();

	std::lock_guard<std::mutex> lock( s_JoltJobSystemMutex );
	if ( !g_JoltGlobals.pJobSystem )
	{
		const int nThreads = ComputeWorkerThreadCount();
		g_JoltGlobals.pJobSystem = new JPH::JobSystemThreadPool( kJoltMaxJobs, kJoltMaxBarriers, nThreads );
		g_JoltGlobals.nWorkerThreads = nThreads;
		DevMsg( "vphysics_jolt: job system started with %d worker thread(s)\n", nThreads );
	}
	return g_JoltGlobals.pJobSystem;
}

void JoltShutdownGlobals()
{
	// Only the job system is torn down. The Factory, registered types and
	// PhysicsMaterial::sDefault stay alive until process exit: IPhysicsCollision
	// (shape caches, tools) may still use them after IPhysics::Shutdown, and
	// std::call_once cannot re-run the registration.
	std::lock_guard<std::mutex> lock( s_JoltJobSystemMutex );
	if ( g_JoltGlobals.pJobSystem )
	{
		delete g_JoltGlobals.pJobSystem;
		g_JoltGlobals.pJobSystem = nullptr;
		g_JoltGlobals.nWorkerThreads = 0;
	}
}

//=============================================================================
// Module entry (MathLib_Init as IVP; Jolt globals so that collision-only
// users such as vbsp/studiomdl work without IPhysics::Init).
//=============================================================================
#if defined(_WIN32) && !defined(_X360)

extern "C" int __stdcall DllMain( void *hinstDLL, unsigned long fdwReason, void *lpvReserved )
{
	(void)hinstDLL;
	(void)lpvReserved;
	if ( fdwReason == 1 /* DLL_PROCESS_ATTACH */ )
	{
		MathLib_Init( 2.2f, 2.2f, 0.0f, 2.0f, false, false, false, false );
		// No threads are created here (job system is lazy).
		JoltEnsureInitialized();
	}
	return 1;
}

#endif // _WIN32

#ifdef POSIX
void __attribute__ ((constructor)) vphysics_jolt_init( void );
void vphysics_jolt_init( void )
{
	MathLib_Init( 2.2f, 2.2f, 0.0f, 2.0f, false, false, false, false );
	JoltEnsureInitialized();
}
#endif

//=============================================================================
// CPhysicsJolt
//=============================================================================
CPhysicsJolt g_JoltPhysics;
EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CPhysicsJolt, IPhysics, VPHYSICS_INTERFACE_VERSION, g_JoltPhysics );

CPhysicsJolt::CPhysicsJolt()
{
}

//-----------------------------------------------------------------------------
// IAppSystem
//-----------------------------------------------------------------------------
bool CPhysicsJolt::Connect( CreateInterfaceFn factory )
{
	// CTier1AppSystem::Connect -> ConnectTier1Libraries (sets g_pCVar).
	if ( !BaseClass::Connect( factory ) )
		return false;

	// Register this module's ConVars (jolt_*) now: the engine does not
	// necessarily call IPhysics::Init on vphysics. ConVar_Register is
	// idempotent, so the base Init() registering again is harmless.
	ConVar_Register( 0 );
	return true;
}

void CPhysicsJolt::Disconnect()
{
	// Before DisconnectTier1Libraries clears g_pCVar. Idempotent with the
	// base Shutdown()'s ConVar_Unregister.
	ConVar_Unregister();
	BaseClass::Disconnect();
}

void *CPhysicsJolt::QueryInterface( const char *pInterfaceName )
{
	// Same as IVP: every interface this module exposes (IPhysics,
	// IPhysicsCollision, IPhysicsSurfaceProps) is reachable through it.
	CreateInterfaceFn factory = Sys_GetFactoryThis();	// LTCG workaround (IVP)
	return factory( pInterfaceName, NULL );
}

InitReturnVal_t CPhysicsJolt::Init()
{
	InitReturnVal_t nRetVal = BaseClass::Init();
	if ( nRetVal != INIT_OK )
		return nRetVal;

	JoltEnsureInitialized();
	return INIT_OK;
}

void CPhysicsJolt::Shutdown()
{
	// Like IVP, environments and collision sets are owned by the game and are
	// not destroyed here. The worker pool is only stopped once no environment
	// can still be simulated with it.
	if ( m_envList.Count() == 0 )
		JoltShutdownGlobals();
	else
		DevWarning( "vphysics_jolt: Shutdown with %d live environment(s); keeping job system\n", m_envList.Count() );

	BaseClass::Shutdown();
}

//-----------------------------------------------------------------------------
// Environments
//-----------------------------------------------------------------------------
IPhysicsEnvironment *CPhysicsJolt::CreateEnvironment( void )
{
	JoltEnsureInitialized();

	CJoltEnvironment *pEnvironment = new CJoltEnvironment();
	m_envList.AddToTail( pEnvironment );
	return pEnvironment;
}

void CPhysicsJolt::DestroyEnvironment( IPhysicsEnvironment *pEnvironment )
{
	if ( !pEnvironment )
		return;

	CJoltEnvironment *pEnv = static_cast<CJoltEnvironment *>( pEnvironment );
	m_envList.FindAndRemove( pEnv );
	delete pEnv;
}

IPhysicsEnvironment *CPhysicsJolt::GetActiveEnvironmentByIndex( int index )
{
	if ( index < 0 || index >= m_envList.Count() )
		return NULL;

	return m_envList[index];
}

//-----------------------------------------------------------------------------
// Object pair hash
//-----------------------------------------------------------------------------
IPhysicsObjectPairHash *CPhysicsJolt::CreateObjectPairHash()
{
	return CreateJoltObjectPairHash();
}

void CPhysicsJolt::DestroyObjectPairHash( IPhysicsObjectPairHash *pHash )
{
	delete pHash;
}

//-----------------------------------------------------------------------------
// Collision sets
// NOTE (IVP): these live in vphysics so that client and server share them in
// single player. Ids are few (one per game rule set): a linear scan is fine.
//-----------------------------------------------------------------------------
IPhysicsCollisionSet *CPhysicsJolt::FindOrCreateCollisionSet( unsigned int id, int maxElementCount )
{
	Assert( id != 0 );
	Assert( maxElementCount <= 32 );
	if ( maxElementCount > 32 )
		return NULL;

	IPhysicsCollisionSet *pSet = FindCollisionSet( id );
	if ( pSet )
		return pSet;

	CJoltCollisionSet *pNewSet = new CJoltCollisionSet();
	m_collisionSets.AddToTail( pNewSet );
	m_collisionSetIds.AddToTail( id );
	return pNewSet;
}

IPhysicsCollisionSet *CPhysicsJolt::FindCollisionSet( unsigned int id )
{
	const int nCount = m_collisionSetIds.Count();
	for ( int i = 0; i < nCount; ++i )
	{
		if ( m_collisionSetIds[i] == id )
			return m_collisionSets[i];
	}
	return NULL;
}

void CPhysicsJolt::DestroyAllCollisionSets()
{
	for ( int i = 0; i < m_collisionSets.Count(); ++i )
		delete m_collisionSets[i];	// concrete type: IPhysicsCollisionSet dtor is not virtual

	m_collisionSets.Purge();
	m_collisionSetIds.Purge();
}
