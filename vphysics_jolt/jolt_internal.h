//=============================================================================
// vphysics_jolt - shared internal declarations.
//
// Every .cpp in vphysics_jolt starts with   #include "jolt_internal.h"
// (which includes jolt_pch.h first - see the include-order rules there).
//
//=============================================================================
// FILE OWNERSHIP (who defines what - do not define another group's symbols)
//
//  core          main.cpp              CPhysicsJolt (IPhysics, "VPhysics031"),
//                                      JoltPhysicsSystemGlobals / g_JoltGlobals,
//                                      JoltEnsureInitialized/JoltEnsureJobSystem/
//                                      JoltShutdownGlobals, Jolt Trace/Assert hooks,
//                                      DllMain / POSIX constructor (MathLib_Init),
//                                      ConVars (jolt_*), EXPOSE_SINGLE_INTERFACE.
//                jolt_layers.cpp       g_JoltBPLayerInterface, g_JoltObjectVsBPFilter,
//                                      g_JoltObjectLayerPairFilter (+ layer names).
//                object_pair_hash.cpp  CJoltObjectPairHash, CreateJoltObjectPairHash.
//                collision_set.cpp     CJoltCollisionSet.
//
//  collision     physics_collide.cpp   CJoltCollision (IPhysicsCollision,
//                                      "VPhysicsCollision007"), g_JoltCollision,
//                                      CPhysCollide, CPhysConvex, CPhysPolysoup,
//                                      CJoltCollisionQuery.
//                ivp_compact_reader.cpp/.h  IVP .phy (compactsurface/VPHY) -> Jolt
//                                      shapes, and Jolt -> IVP-compatible writer.
//                physics_trace.cpp     CJoltCollision::TraceBox/TraceCollide helpers,
//                                      JoltTraceShape/JoltFillTrace helpers.
//                virtual_mesh.cpp      CPhysCollideVirtualMesh (CreateVirtualMesh).
//                vcollide_parse.cpp    IVPhysicsKeyParser impl
//                                      (CreateVPhysicsKeyParser/DestroyVPhysicsKeyParser).
//
//  environment   physics_environment.cpp  CJoltEnvironment (IPhysicsEnvironment).
//                contact_listener.cpp  CJoltContactListener, CJoltActivationListener,
//                                      CJoltCollisionData, contact cache + event
//                                      queues and their main-thread dispatch.
//                physics_saverestore.cpp  Save/Restore/Serialize* functions below.
//
//  objects       physics_object.cpp    CJoltObject, CreateJoltObject, CreateJoltSphere.
//                physics_surfaceprops.cpp CJoltSurfaceProps ("VPhysicsSurfaceProps001"),
//                                      g_JoltSurfaceProps, CJoltPhysicsMaterial.
//                physics_friction.cpp  CJoltFrictionSnapshot.
//
//  constraints   physics_constraint.cpp   CJoltConstraint, CJoltConstraintGroup.
//                physics_spring.cpp    CJoltSpring.
//                physics_motioncontroller.cpp CJoltMotionController.
//                physics_fluid.cpp     CJoltFluidController.
//
//  game-feel     physics_shadow.cpp    CJoltShadowController, ComputeShadowControllerJolt.
//                physics_player_controller.cpp CJoltPlayerController.
//                physics_vehicle.cpp   CJoltVehicleController, CreateJoltVehicleController.
//                physics_airboat.cpp   CJoltAirboatController (airboat/jetski raycast).
//
//=============================================================================
// GLOBAL DESIGN RULES (all groups)
//
//  * Units/axes: see convert.h. Jolt space = meters, Source axes, Z-up.
//    Jolt body position == Source object origin (shape origin), NOT the COM.
//  * Body user data: Body::GetUserData() == (uint64)(CJoltObject*). Use
//    JoltObjectFromBody()/JoltUserDataFromObject() (convert.h). Every body we
//    create carries a CJoltObject; helper bodies must too (or 0 and be skipped).
//  * Threading:
//      - All IPhysics* entry points are main-thread only (as with IVP), except
//        IPhysicsCollision which is stateless and thread-safe (TraceBox etc.
//        are used by the engine from multiple threads).
//      - PhysicsSystem::Update runs on g_JoltGlobals.pJobSystem worker threads.
//        During Update ONLY Jolt callbacks run: ContactListener,
//        BodyActivationListener (both queue events under a mutex) and
//        IPhysicsCollisionSolver::ShouldCollide (under CJoltEnvironment::
//        m_SolverMutex). No other game callback may be made from a worker.
//      - All controllers (motion, shadow, player, fluid, drag, spring, vehicle)
//        run on the MAIN thread in CJoltEnvironment::PreStep() before each
//        Update; all game events are dispatched on the MAIN thread in
//        CJoltEnvironment::PostStep() after each Update.
//      - Outside Update the main thread owns everything: use the
//        environment's BodyInterfaceNoLock (GetBodyInterface()) and may touch
//        JPH::Body directly via CJoltObject::GetBody().
//  * Simulate(dt) pipeline (physics_environment.cpp):
//        m_bInSimulation = true
//        accumulate dt; while ( accumulator >= m_flTimestep ) {
//            PreStep(step)    : remember previous transforms (implicit velocity),
//                               motion controllers (by priority), shadow +
//                               player controllers, springs, fluids/buoyancy,
//                               air drag, vehicles, velocity clamping
//            m_bInJoltUpdate = true
//            PhysicsSystem::Update( step, m_nCollisionSteps, temp, jobs )
//            m_bInJoltUpdate = false
//            PostStep(step)   : contact cache + collision/friction/touch events,
//                               trigger/fluid enter/leave, wake/sleep events,
//                               constraint break checks, stats
//        }
//        m_pCollisionEvents->PostSimulationFrame()
//        m_bInSimulation = false; CleanupDeleteList()
//  * Deferred deletion: DestroyObject() never frees memory while
//    m_bInSimulation (or the delete queue is enabled): it sets
//    CALLBACK_MARKED_FOR_DELETE, detaches controllers/constraints, removes and
//    destroys the Jolt body immediately (we are never inside Update when game
//    code runs) and pushes the CJoltObject onto m_deadObjects. Queued events
//    referencing a MARKED_FOR_DELETE object are dropped. CleanupDeleteList()
//    frees m_deadObjects. Calling DestroyObject from ShouldCollide is illegal.
//  * Memory: never include tier0/memdbgon.h. Jolt objects use JPH::Ref /
//    JPH::RefConst; Source-side objects use new/delete (memoverride).
//=============================================================================

#ifndef VPHYSICS_JOLT_INTERNAL_H
#define VPHYSICS_JOLT_INTERNAL_H
#ifdef _WIN32
#pragma once
#endif

#include "jolt_pch.h"
#include "convert.h"
#include "jolt_layers.h"

//-----------------------------------------------------------------------------
// Forward declarations
//-----------------------------------------------------------------------------
class CPhysicsJolt;
class CJoltEnvironment;
class CJoltObject;
class CJoltCollision;
class CJoltSurfaceProps;
class CJoltPhysicsMaterial;
class CJoltConstraint;
class CJoltConstraintGroup;
class CJoltSpring;
class CJoltMotionController;
class CJoltFluidController;
class CJoltShadowController;
class CJoltPlayerController;
class CJoltVehicleController;
class CJoltFrictionSnapshot;
class CJoltObjectPairHash;
class CJoltCollisionSet;
class CJoltContactListener;
class CJoltActivationListener;
class CPhysCollide;
class CPhysConvex;
class CPhysPolysoup;
class ISave;
class IRestore;

//=============================================================================
// Tunables (shared constants)
//=============================================================================
constexpr JPH::uint	kJoltMaxBodies				= 65536;
constexpr JPH::uint	kJoltNumBodyMutexes			= 0;		// 0 = Jolt default
constexpr JPH::uint	kJoltMaxBodyPairs			= 65536;
constexpr JPH::uint	kJoltMaxContactConstraints	= 32768;
constexpr size_t	kJoltTempAllocatorSize		= 16 * 1024 * 1024;	// per environment, malloc fallback
constexpr JPH::uint	kJoltMaxJobs				= JPH::cMaxPhysicsJobs;
constexpr JPH::uint	kJoltMaxBarriers			= JPH::cMaxPhysicsBarriers;
constexpr int		kJoltMaxWorkerThreads		= 8;		// cap; -1/convar -> hw threads - 1
constexpr float		kJoltDefaultTimestep		= 0.015f;	// IVP default PSI (s)
// Convex radius used for every ConvexHullShape we build (IVP tolerance 0.25in).
constexpr float		kJoltMaxConvexRadius		= 0.25f * kInchesToMeters;
// Shape user data stored on shapes created by CPhysConvex (per-convex game data
// set by SetConvexGameData) lives in Shape::GetUserData() of the convex shape
// and in the compound sub-shape user data (uint32).

// Special material indices outside of the surfaceprops table (same as IVP).
enum
{
	MATERIAL_INDEX_SHADOW = 0xF000,
};

// CPhysCollide model types (serialized in physcollideheader_t::modelType, same
// numbering as IVP vphysics/physics_trace.h).
enum EJoltCollideType
{
	JOLT_COLLIDE_POLY		= 0,	// COLLIDE_POLY: compact surface / convex set
	JOLT_COLLIDE_MOPP		= 1,	// COLLIDE_MOPP: not produced, read as poly soup if ever seen
	JOLT_COLLIDE_BALL		= 2,	// COLLIDE_BALL: sphere (CreateSphereObject)
	JOLT_COLLIDE_VIRTUAL	= 3,	// COLLIDE_VIRTUAL: virtual mesh (terrain/displacements)
};

//=============================================================================
// Globals (main.cpp)
//=============================================================================
struct JoltPhysicsSystemGlobals
{
	JPH::JobSystemThreadPool	*pJobSystem		= nullptr;	// shared by all environments (lazy)
	int							nWorkerThreads	= 0;
	bool						bInitialized	= false;	// Factory + RegisterTypes done
};

extern JoltPhysicsSystemGlobals	g_JoltGlobals;

// Idempotent + thread safe (std::call_once). Registers default allocator,
// JPH::Trace / JPH::AssertFailed -> Msg/Warning/Assert, creates JPH::Factory
// and calls JPH::RegisterTypes(). Called from the DLL constructor/DllMain AND
// lazily from every interface entry that builds shapes (tools such as vbsp /
// studiomdl use IPhysicsCollision without ever calling IPhysics::Init).
void					JoltEnsureInitialized();
// Creates the shared job system on first use (never from DllMain).
JPH::JobSystem			*JoltGetJobSystem();
// Called from CPhysicsJolt::Shutdown (after all environments are gone).
void					JoltShutdownGlobals();

extern CPhysicsJolt			g_JoltPhysics;			// main.cpp
extern CJoltCollision		g_JoltCollision;		// physics_collide.cpp
extern CJoltSurfaceProps	g_JoltSurfaceProps;		// physics_surfaceprops.cpp

//=============================================================================
// CJoltCollisionSet (collision_set.cpp) - 32x32 bit matrix, same as IVP.
// NOTE: IPhysicsCollisionSet's destructor is not virtual (public header);
// CPhysicsJolt owns these by concrete pointer and deletes them as such.
//=============================================================================
class CJoltCollisionSet final : public IPhysicsCollisionSet
{
public:
	CJoltCollisionSet();
	~CJoltCollisionSet() {}

	void EnableCollisions( int index0, int index1 ) override;
	void DisableCollisions( int index0, int index1 ) override;
	bool ShouldCollide( int index0, int index1 ) override;

private:
	unsigned int m_bits[32];
};

//=============================================================================
// CJoltObjectPairHash (object_pair_hash.cpp)
//=============================================================================
class CJoltObjectPairHash final : public IPhysicsObjectPairHash
{
public:
	CJoltObjectPairHash();
	~CJoltObjectPairHash() override;

	void AddObjectPair( void *pObject0, void *pObject1 ) override;
	void RemoveObjectPair( void *pObject0, void *pObject1 ) override;
	bool IsObjectPairInHash( void *pObject0, void *pObject1 ) override;
	void RemoveAllPairsForObject( void *pObject0 ) override;
	bool IsObjectInHash( void *pObject0 ) override;
	int  GetPairCountForObject( void *pObject0 ) override;
	int  GetPairListForObject( void *pObject0, int nMaxCount, void **ppObjectList ) override;

private:
	// Order-independent pair key.
	static inline std::pair<void *, void *> MakeKey( void *a, void *b ) { return a < b ? std::make_pair( a, b ) : std::make_pair( b, a ); }
	struct PairHasher { size_t operator()( const std::pair<void *, void *> &p ) const { return std::hash<void *>()( p.first ) * 31u ^ std::hash<void *>()( p.second ); } };

	std::unordered_set< std::pair<void *, void *>, PairHasher >		m_pairs;
	std::unordered_map< void *, std::vector<void *> >				m_objectToPartners;
};

IPhysicsObjectPairHash *CreateJoltObjectPairHash();

//=============================================================================
// CPhysicsJolt (main.cpp) - IPhysics "VPhysics031"
//=============================================================================
class CPhysicsJolt final : public CTier1AppSystem<IPhysics>
{
	typedef CTier1AppSystem<IPhysics> BaseClass;
public:
	CPhysicsJolt();

	// IAppSystem
	bool				Connect( CreateInterfaceFn factory ) override;
	void				Disconnect() override;
	void				*QueryInterface( const char *pInterfaceName ) override;
	InitReturnVal_t		Init() override;
	void				Shutdown() override;

	// IPhysics
	IPhysicsEnvironment		*CreateEnvironment( void ) override;
	void					DestroyEnvironment( IPhysicsEnvironment *pEnvironment ) override;
	IPhysicsEnvironment		*GetActiveEnvironmentByIndex( int index ) override;
	IPhysicsObjectPairHash	*CreateObjectPairHash() override;
	void					DestroyObjectPairHash( IPhysicsObjectPairHash *pHash ) override;
	IPhysicsCollisionSet	*FindOrCreateCollisionSet( unsigned int id, int maxElementCount ) override;
	IPhysicsCollisionSet	*FindCollisionSet( unsigned int id ) override;
	void					DestroyAllCollisionSets() override;

private:
	CUtlVector<CJoltEnvironment *>				m_envList;
	// Stable pointers (do not store CJoltCollisionSet by value: CUtlVector reallocates).
	CUtlVector<CJoltCollisionSet *>				m_collisionSets;
	CUtlVector<unsigned int>					m_collisionSetIds;	// parallel to m_collisionSets
};

//=============================================================================
// Surface properties (physics_surfaceprops.cpp)
//=============================================================================

// Jolt material carrying the Source surfaceprop index. One per surface,
// owned by CJoltSurfaceProps. Used on MeshShape triangles (world/polysoup) and
// on convex sub-shapes loaded from .phy with per-ledge materials. Dynamic
// object materials are tracked on CJoltObject::m_materialIndex instead.
class CJoltPhysicsMaterial final : public JPH::PhysicsMaterial
{
public:
	explicit CJoltPhysicsMaterial( int surfaceIndex ) : m_surfaceIndex( surfaceIndex ) {}
	const char		*GetDebugName() const override;
	int				GetSurfaceIndex() const { return m_surfaceIndex; }

private:
	int				m_surfaceIndex;
};

// Returns the surfaceprop index of a sub-shape (or -1 if the shape has no
// CJoltPhysicsMaterial, i.e. PhysicsMaterial::sDefault).
inline int JoltGetSurfaceIndex( const JPH::PhysicsMaterial *pMaterial )
{
	if ( !pMaterial || pMaterial == JPH::PhysicsMaterial::sDefault.GetPtr() )
		return -1;
	return static_cast<const CJoltPhysicsMaterial *>( pMaterial )->GetSurfaceIndex();
}

class CJoltSurfaceProps final : public IPhysicsSurfaceProps
{
public:
	CJoltSurfaceProps();
	~CJoltSurfaceProps() override;

	// IPhysicsSurfaceProps
	int				ParseSurfaceData( const char *pFilename, const char *pTextfile ) override;
	int				SurfacePropCount( void ) const override;
	int				GetSurfaceIndex( const char *pSurfacePropName ) const override;
	void			GetPhysicsProperties( int surfaceDataIndex, float *density, float *thickness, float *friction, float *elasticity ) const override;
	surfacedata_t	*GetSurfaceData( int surfaceDataIndex ) override;
	const char		*GetString( unsigned short stringTableIndex ) const override;
	const char		*GetPropName( int surfaceDataIndex ) const override;
	void			SetWorldMaterialIndexTable( int *pMapArray, int mapSize ) override;
	void			GetPhysicsParameters( int surfaceDataIndex, surfacephysicsparams_t *pParamsOut ) const override;

	// Internal
	bool			IsReservedMaterialIndex( int materialIndex ) const;
	const char		*GetReservedMaterialName( int materialIndex ) const;
	int				GetReservedFallBack( int materialIndex ) const;		// MATERIAL_INDEX_SHADOW -> shadow fallback
	int				GetReservedSurfaceIndex( const char *pPropertyName ) const;
	// 7-bit world/ledge material index -> surfaceprop index (SetWorldMaterialIndexTable map).
	int				RemapWorldMaterialIndex( int materialIndex7bits ) const;
	// Never null: falls back to "default" (index 0). Valid for reserved indices too.
	const CJoltPhysicsMaterial	*GetJoltMaterial( int surfaceIndex ) const;
	// Combined values used by the contact listener: IVP_Material_Manager rules
	// (product), friction clamped to [0,1], elasticity clamped to [0,1].
	float			GetCombinedFriction( int surface0, int surface1 ) const;
	float			GetCombinedElasticity( int surface0, int surface1 ) const;
	const char		*GetNameString( CUtlSymbol name ) const { return m_strings.String( name ); }

private:
	struct Surface_t
	{
		CUtlSymbol						m_name;
		unsigned short					m_pad;
		surfacedata_t					data;
		JPH::Ref<CJoltPhysicsMaterial>	m_pMaterial;
	};

	const Surface_t	*GetInternalSurface( int materialIndex ) const;
	Surface_t		*GetInternalSurface( int materialIndex );
	void			CopyPhysicsProperties( Surface_t *pOut, int baseIndex );
	bool			AddFileToDatabase( const char *pFilename );

	CUtlSymbolTableMT		m_strings;
	CUtlVector<Surface_t>	m_props;
	CUtlVector<CUtlSymbol>	m_fileList;
	unsigned short			m_worldMaterialMap[128];
	int						m_shadowFallback;
	bool					m_init;
};

//=============================================================================
// Collision models (physics_collide.cpp, ivp_compact_reader.cpp, virtual_mesh.cpp)
//=============================================================================

// A single convex piece. Created by ConvexFromVerts/Planes/BBoxToConvex/... and
// owned by the caller until ConvertConvexToCollide (which TAKES OWNERSHIP of
// the convexes, as IVP did) or ConvexFree. Convexes returned by
// GetConvexesUsedInCollideable are owned by their CPhysCollide
// (m_bOwnedByCollide) and must not be freed.
class CPhysConvex
{
public:
	CPhysConvex() = default;
	~CPhysConvex() = default;

	JPH::RefConst<JPH::ConvexShape>	m_pShape;			// meters, object space (not recentred)
	CUtlVector<Vector>				m_verts;			// hull vertices, inches, object space
	CUtlVector<unsigned short>		m_triangles;		// hull triangles (3 indices into m_verts), outward CCW
	CUtlVector<unsigned char>		m_triangleMaterials;// per-triangle 7-bit material (ICollisionQuery)
	unsigned int					m_gameData = 0;		// SetConvexGameData
	bool							m_bOwnedByCollide = false;

	// Rebuild m_pShape from m_verts (after ICollisionQuery::SetTriangleVerts etc.).
	bool		RebuildShape();
	float		GetVolume() const;		// inches^3
	float		GetSurfaceArea() const;	// inches^2
};

// Triangle soup under construction (PolysoupCreate/AddTriangle/ConvertPolysoupToCollide).
class CPhysPolysoup
{
public:
	CUtlVector<Vector>	m_verts;			// 3 per triangle, inches
	CUtlVector<int>		m_materialIndex;	// one 7-bit index per triangle
};

// Header layout of serialized collision models (identical to IVP so that
// CollideWrite/UnserializeCollide/VCollideLoad stay file compatible).
#define JOLT_VPHYSICS_COLLISION_ID		MAKEID('V','P','H','Y')
#define JOLT_VPHYSICS_COLLISION_VERSION	0x0100
#define JOLT_IVP_COMPACT_SURFACE_ID		MAKEID('I','V','P','S')
#define JOLT_IVP_COMPACT_SURFACE_ID_SWAPPED	MAKEID('S','P','V','I')
#define JOLT_IVP_COMPACT_MOPP_ID		MAKEID('M','O','P','P')

// The engine-visible collision model.
//   m_pShape origin == Source object origin. Jolt computes the COM; if the
//   model's mass center differs from the shape's natural COM
//   (CollideSetMassCenter, .phy mass_center, objectparams massCenterOverride)
//   m_pShape is wrapped in an OffsetCenterOfMassShape and m_pBaseShape keeps
//   the unwrapped shape.
class CPhysCollide
{
public:
	CPhysCollide() = default;
	virtual ~CPhysCollide();

	// --- data ---
	JPH::RefConst<JPH::Shape>	m_pShape;			// shape used for bodies/traces
	JPH::RefConst<JPH::Shape>	m_pBaseShape;		// without mass-center offset (== m_pShape if none)
	EJoltCollideType			m_modelType = JOLT_COLLIDE_POLY;
	int							m_nVCollideIndex = 0;	// CollideIndex() (IVP compact surface dummy[0])
	Vector						m_massCenter = vec3_origin;	// inches, object space (CollideGetMassCenter)
	Vector						m_orthoAreas = Vector( 1, 1, 1 );	// CollideGet/SetOrthographicAreas (drag)
	Vector						m_rotationInertia = Vector( 1, 1, 1 );	// kg*m^2 per kg (unit-mass), from .phy if present
	mutable float				m_flVolume = -1.0f;		// inches^3, lazily computed
	mutable float				m_flSurfaceArea = -1.0f;	// inches^2, lazily computed
	float						m_flSphereRadius = 0.0f;	// JOLT_COLLIDE_BALL only (inches)
	CUtlVector<CPhysConvex *>	m_convexes;			// owned (m_bOwnedByCollide) - GetConvexesUsedInCollideable,
													// CreateDebugMesh, ICollisionQuery. Empty for soup/mesh/virtual.
	// Exact serialized bytes (VPHY header + IVP compact surface) if this model
	// was loaded from .phy/VCollide data: CollideSize/CollideWrite return them
	// unchanged (bSwap handled by the writer). Empty if built at runtime, in
	// which case ivp_compact_reader writes a freshly generated IVP surface.
	CUtlVector<char>			m_serialized;

	// --- helpers (physics_collide.cpp) ---
	virtual bool				IsVirtualMesh() const { return false; }
	const JPH::Shape			*GetShape() const { return m_pShape.GetPtr(); }
	Vector						GetMassCenter() const { return m_massCenter; }
	void						SetMassCenter( const Vector &massCenter );	// rebuilds m_pShape offset wrapper
	float						GetVolume() const;
	float						GetSurfaceArea() const;
};

// Virtual mesh (virtual_mesh.cpp). The triangles are pulled from the game via
// IVirtualMeshEvent and turned into a static MeshShape (cached; rebuilt when
// GetVirtualMesh changes). Only valid for static objects.
class CPhysCollideVirtualMesh final : public CPhysCollide
{
public:
	explicit CPhysCollideVirtualMesh( const virtualmeshparams_t &params );
	~CPhysCollideVirtualMesh() override;

	bool						IsVirtualMesh() const override { return true; }
	bool						BuildShape();	// fetches GetVirtualMesh() and builds m_pShape

	virtualmeshparams_t			m_params;
};

// ICollisionQuery over a CPhysCollide (physics_collide.cpp). Edits made with
// SetTriangleVerts/SetTriangleMaterialIndex are applied to the convexes and
// the collide's shape is rebuilt in DestroyQueryModel.
class CJoltCollisionQuery final : public ICollisionQuery
{
public:
	explicit CJoltCollisionQuery( CPhysCollide *pCollide );
	~CJoltCollisionQuery() override;

	int				ConvexCount( void ) override;
	int				TriangleCount( int convexIndex ) override;
	unsigned int	GetGameData( int convexIndex ) override;
	void			GetTriangleVerts( int convexIndex, int triangleIndex, Vector *verts ) override;
	void			SetTriangleVerts( int convexIndex, int triangleIndex, const Vector *verts ) override;
	int				GetTriangleMaterialIndex( int convexIndex, int triangleIndex ) override;
	void			SetTriangleMaterialIndex( int convexIndex, int triangleIndex, int index7bits ) override;

	void			ApplyChanges();	// rebuild modified convexes + collide shape

private:
	CPhysCollide	*m_pCollide;
	bool			m_bDirty;
};

// IVPhysicsKeyParser (vcollide_parse.cpp)
IVPhysicsKeyParser	*CreateVPhysicsKeyParser( const char *pKeyData );
void				DestroyVPhysicsKeyParser( IVPhysicsKeyParser *pParser );

//=============================================================================
// CJoltCollision (physics_collide.cpp) - IPhysicsCollision "VPhysicsCollision007"
// Stateless and thread safe; ThreadContextCreate returns `this`.
//=============================================================================
class CJoltCollision final : public IPhysicsCollision
{
public:
	CJoltCollision();
	~CJoltCollision() override;

	CPhysConvex		*ConvexFromVerts( Vector **pVerts, int vertCount ) override;
	CPhysConvex		*ConvexFromPlanes( float *pPlanes, int planeCount, float mergeDistance ) override;
	float			ConvexVolume( CPhysConvex *pConvex ) override;
	float			ConvexSurfaceArea( CPhysConvex *pConvex ) override;
	void			SetConvexGameData( CPhysConvex *pConvex, unsigned int gameData ) override;
	void			ConvexFree( CPhysConvex *pConvex ) override;
	CPhysConvex		*BBoxToConvex( const Vector &mins, const Vector &maxs ) override;
	CPhysConvex		*ConvexFromConvexPolyhedron( const CPolyhedron &ConvexPolyhedron ) override;
	void			ConvexesFromConvexPolygon( const Vector &vPolyNormal, const Vector *pPoints, int iPointCount, CPhysConvex **pOutput ) override;

	CPhysPolysoup	*PolysoupCreate( void ) override;
	void			PolysoupDestroy( CPhysPolysoup *pSoup ) override;
	void			PolysoupAddTriangle( CPhysPolysoup *pSoup, const Vector &a, const Vector &b, const Vector &c, int materialIndex7bits ) override;
	CPhysCollide	*ConvertPolysoupToCollide( CPhysPolysoup *pSoup, bool useMOPP ) override;

	CPhysCollide	*ConvertConvexToCollide( CPhysConvex **pConvex, int convexCount ) override;
	CPhysCollide	*ConvertConvexToCollideParams( CPhysConvex **pConvex, int convexCount, const convertconvexparams_t &convertParams ) override;
	void			DestroyCollide( CPhysCollide *pCollide ) override;
	int				CollideSize( CPhysCollide *pCollide ) override;
	int				CollideWrite( char *pDest, CPhysCollide *pCollide, bool bSwap = false ) override;
	CPhysCollide	*UnserializeCollide( char *pBuffer, int size, int index ) override;

	float			CollideVolume( CPhysCollide *pCollide ) override;
	float			CollideSurfaceArea( CPhysCollide *pCollide ) override;
	Vector			CollideGetExtent( const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, const Vector &direction ) override;
	void			CollideGetAABB( Vector *pMins, Vector *pMaxs, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles ) override;
	void			CollideGetMassCenter( CPhysCollide *pCollide, Vector *pOutMassCenter ) override;
	void			CollideSetMassCenter( CPhysCollide *pCollide, const Vector &massCenter ) override;
	Vector			CollideGetOrthographicAreas( const CPhysCollide *pCollide ) override;
	void			CollideSetOrthographicAreas( CPhysCollide *pCollide, const Vector &areas ) override;
	int				CollideIndex( const CPhysCollide *pCollide ) override;
	CPhysCollide	*BBoxToCollide( const Vector &mins, const Vector &maxs ) override;
	int				GetConvexesUsedInCollideable( const CPhysCollide *pCollideable, CPhysConvex **pOutputArray, int iOutputArrayLimit ) override;

	// physics_trace.cpp
	void			TraceBox( const Vector &start, const Vector &end, const Vector &mins, const Vector &maxs, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr ) override;
	void			TraceBox( const Ray_t &ray, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr ) override;
	void			TraceBox( const Ray_t &ray, unsigned int contentsMask, IConvexInfo *pConvexInfo, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr ) override;
	void			TraceCollide( const Vector &start, const Vector &end, const CPhysCollide *pSweepCollide, const QAngle &sweepAngles, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr ) override;
	bool			IsBoxIntersectingCone( const Vector &boxAbsMins, const Vector &boxAbsMaxs, const truncatedcone_t &cone ) override;

	// vcollide
	void			VCollideLoad( vcollide_t *pOutput, int solidCount, const char *pBuffer, int size, bool swap = false ) override;
	void			VCollideUnload( vcollide_t *pVCollide ) override;
	IVPhysicsKeyParser	*VPhysicsKeyParserCreate( const char *pKeyData ) override;
	void			VPhysicsKeyParserDestroy( IVPhysicsKeyParser *pParser ) override;

	int				CreateDebugMesh( CPhysCollide const *pCollisionModel, Vector **outVerts ) override;
	void			DestroyDebugMesh( int vertCount, Vector *outVerts ) override;
	ICollisionQuery	*CreateQueryModel( CPhysCollide *pCollide ) override;
	void			DestroyQueryModel( ICollisionQuery *pQuery ) override;
	IPhysicsCollision	*ThreadContextCreate( void ) override;
	void			ThreadContextDestroy( IPhysicsCollision *pThreadContex ) override;

	CPhysCollide	*CreateVirtualMesh( const virtualmeshparams_t &params ) override;
	bool			SupportsVirtualMesh() override;

	bool			GetBBoxCacheSize( int *pCachedSize, int *pCachedCount ) override;
	CPolyhedron		*PolyhedronFromConvex( CPhysConvex * const pConvex, bool bUseTempPolyhedron ) override;
	void			OutputDebugInfo( const CPhysCollide *pCollide ) override;
	unsigned int	ReadStat( int statID ) override;

	// --- internal helpers ---
	// Sphere collide for CreateSphereObject (cached per radius, never freed by game).
	CPhysCollide	*CreateSphereCollide( float radiusInches );
	// Builds a collide from a set of convexes (takes ownership of the convexes).
	CPhysCollide	*BuildCollideFromConvexes( CPhysConvex **pConvex, int convexCount, const convertconvexparams_t *pParams );

private:
	// BBoxToCollide cache (IVP kept one too; GetBBoxCacheSize reports it).
	struct BBoxCacheEntry_t { Vector mins, maxs; CPhysCollide *pCollide; };
	CUtlVector<BBoxCacheEntry_t>	m_bboxCache;
	CThreadFastMutex				m_bboxCacheMutex;
	CUtlVector<CPhysCollide *>		m_sphereCache;
	CThreadFastMutex				m_sphereCacheMutex;
};

// --- physics_trace.cpp helpers (also used by CJoltEnvironment::TraceRay/SweepCollideable) ---
// Fills a Source trace_t from a Jolt cast. fraction in [0,1], positions inches.
void JoltFillTraceMiss( const Ray_t &ray, trace_t *pTrace );
// Sweeps a Source Ray_t (box or line) against a shape at a transform.
// Returns true on hit (and startsolid handling like IVP: allsolid/startsolid set).
bool JoltTraceRayAgainstShape( const Ray_t &ray, const JPH::Shape *pShape, JPH::Mat44Arg shapeTransform, unsigned int contentsMask, IConvexInfo *pConvexInfo, trace_t *pTrace );

// --- ivp_compact_reader.cpp (declared fully in ivp_compact_reader.h) ---
// Builds a CPhysCollide from serialized bytes (VPHY header or legacy raw IVPS).
CPhysCollide	*JoltCreateCollideFromBuffer( const char *pBuffer, unsigned int size, int index, bool swap );
// Serialized size / write (IVP-compatible).
int				JoltGetCollideSerializeSize( const CPhysCollide *pCollide );
int				JoltSerializeCollide( const CPhysCollide *pCollide, char *pDest, bool bSwap );

//=============================================================================
// Contact / activation listeners (contact_listener.cpp)
//=============================================================================

// IPhysicsCollisionData passed to game callbacks (main thread, short lived).
class CJoltCollisionData final : public IPhysicsCollisionData
{
public:
	void GetSurfaceNormal( Vector &out ) override { out = m_surfaceNormal; }	// points toward object 1
	void GetContactPoint( Vector &out ) override { out = m_contactPoint; }	// world, inches
	void GetContactSpeed( Vector &out ) override { out = m_contactSpeed; }	// object1 rel. to object0, in/s

	Vector	m_surfaceNormal;
	Vector	m_contactPoint;
	Vector	m_contactSpeed;
};

// A contact as cached on the main thread after each step (friction
// snapshots, IPhysicsObject::GetContactPoint, touch/friction events).
struct JoltContactPoint_t
{
	JPH::BodyID		body0, body1;
	JPH::SubShapeID	subShape0, subShape1;
	CJoltObject		*pObject0 = nullptr;
	CJoltObject		*pObject1 = nullptr;
	int				surfaceProps[2] = { 0, 0 };
	Vector			point;				// world, inches
	Vector			normal;				// world, toward object1
	float			normalImpulse = 0;	// last step, kg*in/s (Source units)
	float			frictionCoefficient = 0;
	float			energyAbsorbed = 0;
	bool			bMarkedForDelete = false;	// IPhysicsFrictionSnapshot::MarkContactForDelete
	bool			bNew = true;		// added this step (StartTouch pending)
};

// Raw event recorded on a worker thread, dispatched in PostStep.
struct JoltContactEvent_t
{
	enum Type_t { CONTACT_ADDED, CONTACT_PERSISTED, CONTACT_REMOVED };
	Type_t				type;
	JPH::SubShapeIDPair	pair;
	JPH::Vec3			point;			// world meters (manifold average)
	JPH::Vec3			normal;			// world, body1 -> body2
	JPH::Vec3			relVelocity;	// body2 - body1 at point, m/s (pre-solve)
	float				penetration;
	bool				bSensor;		// one of the bodies is a trigger/fluid
};

struct JoltActivationEvent_t
{
	JPH::BodyID	bodyID;
	JPH::uint64	userData;
	bool		bActivated;
};

class CJoltContactListener final : public JPH::ContactListener
{
public:
	explicit CJoltContactListener( CJoltEnvironment *pEnv ) : m_pEnv( pEnv ) {}

	// JPH::ContactListener - called on worker threads during Update.
	JPH::ValidateResult OnContactValidate( const JPH::Body &inBody1, const JPH::Body &inBody2, JPH::RVec3Arg inBaseOffset, const JPH::CollideShapeResult &inCollisionResult ) override;
	void OnContactAdded( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings ) override;
	void OnContactPersisted( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings ) override;
	void OnContactRemoved( const JPH::SubShapeIDPair &inSubShapePair ) override;

	// Main thread, after Update (called from CJoltEnvironment::PostStep).
	void	DispatchEvents( float dt );
	// Remove all cached contacts / pending events of an object (DestroyObject).
	void	OnObjectDestroyed( CJoltObject *pObject );
	// Contacts involving pObject (indices into the cache), for friction snapshots.
	int		GetContactsForObject( const CJoltObject *pObject, CUtlVector<JoltContactPoint_t *> &out );
	void	Clear();

private:
	// Combined friction/restitution from surfaceprops (sets ioSettings).
	void	ApplyMaterialSettings( const JPH::Body &inBody1, const JPH::Body &inBody2, const JPH::ContactManifold &inManifold, JPH::ContactSettings &ioSettings );

	struct SubShapeIDPairHasher { size_t operator()( const JPH::SubShapeIDPair &p ) const { return (size_t)p.GetHash(); } };

	CJoltEnvironment									*m_pEnv;
	std::mutex											m_eventMutex;	// guards m_events during Update
	std::vector<JoltContactEvent_t>						m_events;
	std::unordered_map<JPH::SubShapeIDPair, JoltContactPoint_t, SubShapeIDPairHasher>	m_contacts;	// main thread only
};

class CJoltActivationListener final : public JPH::BodyActivationListener
{
public:
	explicit CJoltActivationListener( CJoltEnvironment *pEnv ) : m_pEnv( pEnv ) {}

	// Worker threads (under body lock) - queue only.
	void OnBodyActivated( const JPH::BodyID &inBodyID, JPH::uint64 inBodyUserData ) override;
	void OnBodyDeactivated( const JPH::BodyID &inBodyID, JPH::uint64 inBodyUserData ) override;

	// Main thread: updates CJoltObject sleep state, environment active list,
	// and calls IPhysicsObjectEvent::ObjectWake/ObjectSleep.
	void DispatchEvents();

private:
	CJoltEnvironment					*m_pEnv;
	std::mutex							m_mutex;
	std::vector<JoltActivationEvent_t>	m_events;
};

//=============================================================================
// CJoltEnvironment (physics_environment.cpp)
//=============================================================================
class CJoltEnvironment final : public IPhysicsEnvironment
{
public:
	CJoltEnvironment();
	~CJoltEnvironment() override;

	// IPhysicsEnvironment
	void					SetDebugOverlay( CreateInterfaceFn debugOverlayFactory ) override;
	IVPhysicsDebugOverlay	*GetDebugOverlay( void ) override;

	void					SetGravity( const Vector &gravityVector ) override;
	void					GetGravity( Vector *pGravityVector ) const override;
	void					SetAirDensity( float density ) override;
	float					GetAirDensity( void ) const override;

	IPhysicsObject			*CreatePolyObject( const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams ) override;
	IPhysicsObject			*CreatePolyObjectStatic( const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams ) override;
	IPhysicsObject			*CreateSphereObject( float radius, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic ) override;
	void					DestroyObject( IPhysicsObject *pObject ) override;

	IPhysicsFluidController	*CreateFluidController( IPhysicsObject *pFluidObject, fluidparams_t *pParams ) override;
	void					DestroyFluidController( IPhysicsFluidController *pFluid ) override;

	IPhysicsSpring			*CreateSpring( IPhysicsObject *pObjectStart, IPhysicsObject *pObjectEnd, springparams_t *pParams ) override;
	void					DestroySpring( IPhysicsSpring *pSpring ) override;

	IPhysicsConstraint		*CreateRagdollConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_ragdollparams_t &ragdoll ) override;
	IPhysicsConstraint		*CreateHingeConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_hingeparams_t &hinge ) override;
	IPhysicsConstraint		*CreateFixedConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_fixedparams_t &fixed ) override;
	IPhysicsConstraint		*CreateSlidingConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_slidingparams_t &sliding ) override;
	IPhysicsConstraint		*CreateBallsocketConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_ballsocketparams_t &ballsocket ) override;
	IPhysicsConstraint		*CreatePulleyConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_pulleyparams_t &pulley ) override;
	IPhysicsConstraint		*CreateLengthConstraint( IPhysicsObject *pReferenceObject, IPhysicsObject *pAttachedObject, IPhysicsConstraintGroup *pGroup, const constraint_lengthparams_t &length ) override;
	void					DestroyConstraint( IPhysicsConstraint *pConstraint ) override;

	IPhysicsConstraintGroup	*CreateConstraintGroup( const constraint_groupparams_t &groupParams ) override;
	void					DestroyConstraintGroup( IPhysicsConstraintGroup *pGroup ) override;

	IPhysicsShadowController	*CreateShadowController( IPhysicsObject *pObject, bool allowTranslation, bool allowRotation ) override;
	void						DestroyShadowController( IPhysicsShadowController *pController ) override;

	IPhysicsPlayerController	*CreatePlayerController( IPhysicsObject *pObject ) override;
	void						DestroyPlayerController( IPhysicsPlayerController *pController ) override;

	IPhysicsMotionController	*CreateMotionController( IMotionEvent *pHandler ) override;
	void						DestroyMotionController( IPhysicsMotionController *pController ) override;

	IPhysicsVehicleController	*CreateVehicleController( IPhysicsObject *pVehicleBodyObject, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace ) override;
	void						DestroyVehicleController( IPhysicsVehicleController *pController ) override;

	void					SetCollisionSolver( IPhysicsCollisionSolver *pSolver ) override;

	void					Simulate( float deltaTime ) override;
	bool					IsInSimulation() const override;
	float					GetSimulationTimestep() const override;
	void					SetSimulationTimestep( float timestep ) override;
	float					GetSimulationTime() const override;
	void					ResetSimulationClock() override;
	float					GetNextFrameTime( void ) const override;

	void					SetCollisionEventHandler( IPhysicsCollisionEvent *pCollisionEvents ) override;
	void					SetObjectEventHandler( IPhysicsObjectEvent *pObjectEvents ) override;
	void					SetConstraintEventHandler( IPhysicsConstraintEvent *pConstraintEvents ) override;

	void					SetQuickDelete( bool bQuick ) override;

	int						GetActiveObjectCount() const override;
	void					GetActiveObjects( IPhysicsObject **pOutputObjectList ) const override;
	const IPhysicsObject	**GetObjectList( int *pOutputObjectCount ) const override;
	bool					TransferObject( IPhysicsObject *pObject, IPhysicsEnvironment *pDestinationEnvironment ) override;

	void					CleanupDeleteList( void ) override;
	void					EnableDeleteQueue( bool enable ) override;

	bool					Save( const physsaveparams_t &params ) override;		// physics_saverestore.cpp
	void					PreRestore( const physprerestoreparams_t &params ) override;	// physics_saverestore.cpp
	bool					Restore( const physrestoreparams_t &params ) override;	// physics_saverestore.cpp
	void					PostRestore() override;									// physics_saverestore.cpp

	bool					IsCollisionModelUsed( CPhysCollide *pCollide ) const override;

	void					TraceRay( const Ray_t &ray, unsigned int fMask, IPhysicsTraceFilter *pTraceFilter, trace_t *pTrace ) override;
	void					SweepCollideable( const CPhysCollide *pCollide, const Vector &vecAbsStart, const Vector &vecAbsEnd,
								const QAngle &vecAngles, unsigned int fMask, IPhysicsTraceFilter *pTraceFilter, trace_t *pTrace ) override;

	void					GetPerformanceSettings( physics_performanceparams_t *pOutput ) const override;
	void					SetPerformanceSettings( const physics_performanceparams_t *pSettings ) override;

	void					ReadStats( physics_stats_t *pOutput ) override;
	void					ClearStats() override;

	unsigned int			GetObjectSerializeSize( IPhysicsObject *pObject ) const override;		// physics_saverestore.cpp
	void					SerializeObjectToBuffer( IPhysicsObject *pObject, unsigned char *pBuffer, unsigned int bufferSize ) override;	// physics_saverestore.cpp
	IPhysicsObject			*UnserializeObjectFromBuffer( void *pGameData, unsigned char *pBuffer, unsigned int bufferSize, bool enableCollisions ) override;	// physics_saverestore.cpp

	void					EnableConstraintNotify( bool bEnable ) override;
	void					DebugCheckContacts( void ) override;

	//--------------------------------------------------------------------
	// Internal (vphysics_jolt only)
	//--------------------------------------------------------------------
	JPH::PhysicsSystem			&GetPhysicsSystem()			{ return m_physicsSystem; }
	const JPH::PhysicsSystem	&GetPhysicsSystem() const	{ return m_physicsSystem; }
	// Main thread, outside Update only (see design rules).
	JPH::BodyInterface			&GetBodyInterface()			{ return m_physicsSystem.GetBodyInterfaceNoLock(); }
	const JPH::BodyInterface	&GetBodyInterface() const	{ return m_physicsSystem.GetBodyInterfaceNoLock(); }
	CJoltContactListener		&GetContactListener()		{ return m_contactListener; }

	bool		IsInJoltUpdate() const						{ return m_bInJoltUpdate; }
	float		GetTimestep() const							{ return m_flTimestep; }
	const physics_performanceparams_t &GetPerformanceParams() const { return m_performanceParams; }
	physics_stats_t &GetStatsInternal()						{ return m_stats; }

	IPhysicsCollisionSolver		*GetCollisionSolver() const		{ return m_pCollisionSolver; }
	IPhysicsCollisionEvent		*GetCollisionEventHandler() const	{ return m_pCollisionEvents; }
	IPhysicsObjectEvent			*GetObjectEventHandler() const		{ return m_pObjectEvents; }
	IPhysicsConstraintEvent		*GetConstraintEventHandler() const	{ return m_pConstraintEvents; }
	bool						IsConstraintNotifyEnabled() const	{ return m_bEnableConstraintNotify; }

	// Called by CJoltContactListener::OnContactValidate (worker thread).
	// Takes m_SolverMutex around IPhysicsCollisionSolver::ShouldCollide.
	bool		ShouldCollide( CJoltObject *pObject0, CJoltObject *pObject1 );

	// Per-pair collision disable (constraints with "collide = false", fluid vs
	// its own volume, ...). Main thread only; read lock-free during Update.
	void		DisableCollisionPair( const CJoltObject *pObject0, const CJoltObject *pObject1 );
	void		EnableCollisionPair( const CJoltObject *pObject0, const CJoltObject *pObject1 );
	bool		IsCollisionPairDisabled( const CJoltObject *pObject0, const CJoltObject *pObject1 ) const;

	// Bookkeeping called by objects/controllers.
	void		AddObject( CJoltObject *pObject );			// CreateJoltObject
	void		OnObjectActivated( CJoltObject *pObject );	// activation listener dispatch
	void		OnObjectDeactivated( CJoltObject *pObject );
	void		NotifyConstraintDisabled( IPhysicsConstraint *pConstraint );	// -> ConstraintBroken
	CJoltPlayerController *FindPlayerController( const CJoltObject *pObject ) const;
	CJoltFluidController  *FindFluidController( const CJoltObject *pFluidObject ) const;

	// Simulation pipeline pieces (see header comment in jolt_internal.h).
	void		PreStep( float dt );
	void		PostStep( float dt );
	void		ApplyAirDrag( float dt );
	void		ClampVelocities();

	// Debug overlay helper (may be null).
	IVPhysicsDebugOverlay	*DebugOverlay() const { return m_pDebugOverlay; }

private:
	friend class CJoltContactListener;
	friend class CJoltActivationListener;

	void		DestroyObjectInternal( CJoltObject *pObject );	// actual removal (body + memory unless deferred)
	static JPH::uint64 PairKey( const CJoltObject *a, const CJoltObject *b ) { uintptr_t x = (uintptr_t)a, y = (uintptr_t)b; if ( x > y ) std::swap( x, y ); return ( (JPH::uint64)x * 0x9E3779B97F4A7C15ull ) ^ (JPH::uint64)y; }

	// Jolt world
	JPH::PhysicsSystem						m_physicsSystem;
	JPH::TempAllocatorImplWithMallocFallback	*m_pTempAllocator = nullptr;	// per environment (not thread safe)
	CJoltContactListener					m_contactListener;
	CJoltActivationListener					m_activationListener;
	int										m_nCollisionSteps = 1;

	// Game handlers
	IPhysicsCollisionSolver					*m_pCollisionSolver = nullptr;
	IPhysicsCollisionEvent					*m_pCollisionEvents = nullptr;
	IPhysicsObjectEvent						*m_pObjectEvents = nullptr;
	IPhysicsConstraintEvent					*m_pConstraintEvents = nullptr;
	IVPhysicsDebugOverlay					*m_pDebugOverlay = nullptr;
	std::mutex								m_SolverMutex;

	// Objects / controllers (raw owning pointers, freed by Destroy* or destructor)
	CUtlVector<IPhysicsObject *>			m_objects;			// GetObjectList (all live objects, incl. static)
	CUtlVector<CJoltObject *>				m_activeObjects;	// awake, non-static (CJoltObject::m_activeIndex)
	CUtlVector<CJoltObject *>				m_deadObjects;		// deferred delete
	CUtlVector<CJoltFluidController *>		m_fluids;
	CUtlVector<CJoltMotionController *>		m_motionControllers;
	CUtlVector<CJoltShadowController *>		m_shadowControllers;
	CUtlVector<CJoltPlayerController *>		m_playerControllers;
	CUtlVector<CJoltVehicleController *>	m_vehicles;
	CUtlVector<CJoltSpring *>				m_springs;
	CUtlVector<CJoltConstraint *>			m_constraints;
	CUtlVector<CJoltConstraintGroup *>		m_constraintGroups;
	std::unordered_set<JPH::uint64>			m_disabledPairs;	// PairKey()

	// Settings / clock
	Vector									m_gravity;				// inches/s^2
	float									m_flAirDensity = 2.0f;	// kg/m^3 (IVP default)
	float									m_flTimestep = kJoltDefaultTimestep;
	float									m_flSimTime = 0.0f;		// time simulated so far
	float									m_flAccumulator = 0.0f;
	physics_performanceparams_t				m_performanceParams;
	physics_stats_t							m_stats;

	// State flags
	bool									m_bInSimulation = false;
	bool									m_bInJoltUpdate = false;
	bool									m_bDeleteQuick = false;
	bool									m_bQueueDeleteObject = false;
	bool									m_bEnableConstraintNotify = false;
};

//=============================================================================
// CJoltObject (physics_object.cpp)
//   IPhysicsObject MUST stay the first and only polymorphic base:
//   CJoltEnvironment::m_objects stores IPhysicsObject* and casts freely.
//=============================================================================
class CJoltObject final : public IPhysicsObject
{
public:
	CJoltObject();
	~CJoltObject() override;

	// Creates the Jolt body (called by CreateJoltObject/CreateJoltSphere).
	bool Init( CJoltEnvironment *pEnv, const CPhysCollide *pCollide, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic );

	// IPhysicsObject
	bool			IsStatic() const override;
	bool			IsAsleep() const override;
	bool			IsTrigger() const override;
	bool			IsFluid() const override;
	bool			IsHinged() const override;
	bool			IsCollisionEnabled() const override;
	bool			IsGravityEnabled() const override;
	bool			IsDragEnabled() const override;
	bool			IsMotionEnabled() const override;
	bool			IsMoveable() const override;
	bool			IsAttachedToConstraint( bool bExternalOnly ) const override;

	void			EnableCollisions( bool enable ) override;
	void			EnableGravity( bool enable ) override;
	void			EnableDrag( bool enable ) override;
	void			EnableMotion( bool enable ) override;

	void			SetGameData( void *pGameData ) override;
	void			*GetGameData( void ) const override;
	void			SetGameFlags( unsigned short userFlags ) override;
	unsigned short	GetGameFlags( void ) const override;
	void			SetGameIndex( unsigned short gameIndex ) override;
	unsigned short	GetGameIndex( void ) const override;
	void			SetCallbackFlags( unsigned short callbackflags ) override;
	unsigned short	GetCallbackFlags( void ) const override;

	void			Wake( void ) override;
	void			Sleep( void ) override;
	void			RecheckCollisionFilter() override;
	void			RecheckContactPoints() override;

	void			SetMass( float mass ) override;
	float			GetMass( void ) const override;
	float			GetInvMass( void ) const override;
	Vector			GetInertia( void ) const override;
	Vector			GetInvInertia( void ) const override;
	void			SetInertia( const Vector &inertia ) override;

	void			SetDamping( const float *speed, const float *rot ) override;
	void			GetDamping( float *speed, float *rot ) const override;
	void			SetDragCoefficient( float *pDrag, float *pAngularDrag ) override;
	void			SetBuoyancyRatio( float ratio ) override;

	int				GetMaterialIndex() const override;
	void			SetMaterialIndex( int materialIndex ) override;
	unsigned int	GetContents() const override;
	void			SetContents( unsigned int contents ) override;

	float			GetSphereRadius() const override;
	float			GetEnergy() const override;
	Vector			GetMassCenterLocalSpace() const override;

	void			SetPosition( const Vector &worldPosition, const QAngle &angles, bool isTeleport ) override;
	void			SetPositionMatrix( const matrix3x4_t &matrix, bool isTeleport ) override;
	void			GetPosition( Vector *worldPosition, QAngle *angles ) const override;
	void			GetPositionMatrix( matrix3x4_t *positionMatrix ) const override;

	void			SetVelocity( const Vector *velocity, const AngularImpulse *angularVelocity ) override;
	void			SetVelocityInstantaneous( const Vector *velocity, const AngularImpulse *angularVelocity ) override;
	void			GetVelocity( Vector *velocity, AngularImpulse *angularVelocity ) const override;
	void			AddVelocity( const Vector *velocity, const AngularImpulse *angularVelocity ) override;
	void			GetVelocityAtPoint( const Vector &worldPosition, Vector *pVelocity ) const override;
	void			GetImplicitVelocity( Vector *velocity, AngularImpulse *angularVelocity ) const override;

	void			LocalToWorld( Vector *worldPosition, const Vector &localPosition ) const override;
	void			WorldToLocal( Vector *localPosition, const Vector &worldPosition ) const override;
	void			LocalToWorldVector( Vector *worldVector, const Vector &localVector ) const override;
	void			WorldToLocalVector( Vector *localVector, const Vector &worldVector ) const override;

	void			ApplyForceCenter( const Vector &forceVector ) override;
	void			ApplyForceOffset( const Vector &forceVector, const Vector &worldPosition ) override;
	void			ApplyTorqueCenter( const AngularImpulse &torque ) override;
	void			CalculateForceOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerForce, AngularImpulse *centerTorque ) const override;
	void			CalculateVelocityOffset( const Vector &forceVector, const Vector &worldPosition, Vector *centerVelocity, AngularImpulse *centerAngularVelocity ) const override;
	float			CalculateLinearDrag( const Vector &unitDirection ) const override;
	float			CalculateAngularDrag( const Vector &objectSpaceRotationAxis ) const override;

	bool			GetContactPoint( Vector *contactPoint, IPhysicsObject **contactObject ) const override;

	void			SetShadow( float maxSpeed, float maxAngularSpeed, bool allowPhysicsMovement, bool allowPhysicsRotation ) override;
	void			UpdateShadow( const Vector &targetPosition, const QAngle &targetAngles, bool tempDisableGravity, float timeOffset ) override;
	int				GetShadowPosition( Vector *position, QAngle *angles ) const override;
	IPhysicsShadowController *GetShadowController( void ) const override;
	void			RemoveShadowController() override;
	float			ComputeShadowControl( const hlshadowcontrol_params_t &params, float secondsToArrival, float dt ) override;

	const CPhysCollide	*GetCollide( void ) const override;
	const char		*GetName() const override;

	void			BecomeTrigger() override;
	void			RemoveTrigger() override;
	void			BecomeHinged( int localAxis ) override;
	void			RemoveHinged() override;

	IPhysicsFrictionSnapshot *CreateFrictionSnapshot() override;
	void			DestroyFrictionSnapshot( IPhysicsFrictionSnapshot *pSnapshot ) override;

	void			OutputDebugInfo() const override;

	//--------------------------------------------------------------------
	// Internal
	//--------------------------------------------------------------------
	inline const JPH::BodyID	&GetBodyID() const			{ return m_bodyID; }
	inline JPH::Body			*GetBody() const			{ return m_pBody; }	// main thread / outside Update
	inline CJoltEnvironment		*GetEnvironment() const		{ return m_pEnv; }
	inline unsigned short		CallbackFlags() const		{ return m_callbacks; }
	inline void					AddCallbackFlags( unsigned short flags )	{ m_callbacks |= flags; }
	inline void					RemoveCallbackFlags( unsigned short flags )	{ m_callbacks &= ~flags; }
	inline bool					IsMarkedForDelete() const	{ return ( m_callbacks & CALLBACK_MARKED_FOR_DELETE ) != 0; }
	inline bool					HasTouchedDynamic() const	{ return m_bHasTouchedDynamic; }
	inline void					SetTouchedDynamic()			{ m_bHasTouchedDynamic = true; }
	inline void					ForceSilentDelete()			{ m_bForceSilentDelete = true; }
	inline bool					IsForceSilentDelete() const	{ return m_bForceSilentDelete; }
	inline int					GetActiveIndex() const		{ return m_activeIndex; }
	inline void					SetActiveIndex( int index )	{ m_activeIndex = index; }
	inline float				GetBuoyancyRatio() const	{ return m_flBuoyancyRatio; }
	inline float				GetVolume() const			{ return m_flVolume; }	// inches^3
	inline int					GetMaterialIndexInternal() const { return m_materialIndex; }	// may be MATERIAL_INDEX_SHADOW
	inline int					GetHingedAxis() const		{ return m_hingedAxis - 1; }	// -1 if not hinged

	// Jolt layer derived from current flags (static/trigger/collisions/...).
	JPH::ObjectLayer			ComputeObjectLayer() const;
	void						UpdateObjectLayer();		// BodyInterface::SetObjectLayer + InvalidateContactCache

	// Sleep bookkeeping (activation listener, main thread).
	void						NotifySleep();
	void						NotifyWake();

	// is this object simulated, or controlled by game logic (shadow/player)?
	bool						IsControlledByGame() const;
	bool						IsMassCenterAtDefault() const;

	// Per-step helpers called by CJoltEnvironment::PreStep.
	void						StorePreviousTransform();	// for GetImplicitVelocity
	void						ApplyDrag( float dt );		// air drag (IVP drag controller)
	void						ClampVelocity( float maxSpeedInches, float maxAngularDegrees );
	void						RecomputeDragBases();

	// Controller / constraint bookkeeping (detach on destroy).
	void						SetShadowControllerInternal( CJoltShadowController *pShadow ) { m_pShadow = pShadow; }
	void						SetFluidController( CJoltFluidController *pFluid ) { m_pFluid = pFluid; }
	CJoltFluidController		*GetFluidController() const { return m_pFluid; }
	void						AddConstraint( CJoltConstraint *pConstraint );
	void						RemoveConstraint( CJoltConstraint *pConstraint );
	void						AddMotionController( CJoltMotionController *pController );
	void						RemoveMotionController( CJoltMotionController *pController );
	// Called by DestroyObject: detaches shadow/fluid/motion/constraints/springs,
	// marks CALLBACK_MARKED_FOR_DELETE and destroys the Jolt body.
	void						PrepareForDestroy();
	void						DestroyBody();

	// Save/restore (physics_saverestore.cpp)
	friend bool SaveJoltObject( const physsaveparams_t &params, CJoltObject *pObject );
	friend bool RestoreJoltObject( const physrestoreparams_t &params, CJoltObject **ppObject );

private:
	// NOTE: keep m_pGameData first (IVP debug code convention).
	void						*m_pGameData = nullptr;
	CJoltEnvironment			*m_pEnv = nullptr;
	JPH::BodyID					m_bodyID;
	JPH::Body					*m_pBody = nullptr;		// stable until DestroyBody()
	const CPhysCollide			*m_pCollide = nullptr;
	CJoltShadowController		*m_pShadow = nullptr;
	CJoltFluidController		*m_pFluid = nullptr;	// non-null if this object IS a fluid volume
	const char					*m_pName = "";			// objectparams_t::pName (not owned)

	CUtlVector<CJoltConstraint *>		m_constraints;
	CUtlVector<CJoltMotionController *>	m_motionControllers;

	// Drag (IVP CPhysicsObject semantics, inches-based like IVP)
	Vector						m_dragBasis = vec3_origin;
	Vector						m_angDragBasis = vec3_origin;
	float						m_flDragCoefficient = 1.0f;
	float						m_flAngDragCoefficient = 1.0f;

	// Mass properties (Source units: kg, kg*m^2)
	float						m_flMass = 1.0f;
	Vector						m_inertia = Vector( 1, 1, 1 );
	float						m_flLinearDamping = 0.0f;	// Source objectparams damping
	float						m_flAngularDamping = 0.0f;	// Source objectparams rotdamping

	float						m_flVolume = 0.0f;			// inches^3
	float						m_flBuoyancyRatio = 1.0f;
	float						m_flSphereRadius = 0.0f;	// inches, 0 if not a sphere

	// Previous step transform (GetImplicitVelocity)
	JPH::RVec3					m_prevPosition = JPH::RVec3::sZero();
	JPH::Quat					m_prevRotation = JPH::Quat::sIdentity();

	unsigned int				m_contentsMask = 0xFFFFFFFF;	// CONTENTS_SOLID default set by Init
	unsigned short				m_materialIndex = 0;
	unsigned short				m_gameFlags = 0;
	unsigned short				m_gameIndex = 0;
	unsigned short				m_callbacks = 0;
	int							m_activeIndex = -1;

	bool						m_bStatic : 1;
	bool						m_bMotionEnabled : 1;
	bool						m_bGravityEnabled : 1;
	bool						m_bDragEnabled : 1;
	bool						m_bCollisionsEnabled : 1;
	bool						m_bTrigger : 1;
	bool						m_bAsleep : 1;
	bool						m_bAsleepSinceCreation : 1;
	bool						m_bHasTouchedDynamic : 1;
	bool						m_bForceSilentDelete : 1;
	bool						m_bShadowTempGravityDisable : 1;
	unsigned char				m_hingedAxis = 0;	// 0 = not hinged, else localAxis + 1
	unsigned char				m_collideType = JOLT_COLLIDE_POLY;
};

// physics_object.cpp
CJoltObject *CreateJoltObject( CJoltEnvironment *pEnvironment, const CPhysCollide *pCollisionModel, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic );
CJoltObject *CreateJoltSphere( CJoltEnvironment *pEnvironment, float radius, int materialIndex, const Vector &position, const QAngle &angles, objectparams_t *pParams, bool isStatic );

inline CJoltObject *ToJoltObject( IPhysicsObject *pObject )				{ return static_cast<CJoltObject *>( pObject ); }
inline const CJoltObject *ToJoltObject( const IPhysicsObject *pObject )	{ return static_cast<const CJoltObject *>( pObject ); }

//=============================================================================
// CJoltFrictionSnapshot (physics_friction.cpp)
//   Snapshot of the contact cache entries involving one object, taken on the
//   main thread. Iteration order = cache order at creation.
//=============================================================================
class CJoltFrictionSnapshot final : public IPhysicsFrictionSnapshot
{
public:
	explicit CJoltFrictionSnapshot( CJoltObject *pObject );
	~CJoltFrictionSnapshot() override;

	bool			IsValid() override;
	IPhysicsObject	*GetObject( int index ) override;	// 0 = this object, 1 = other
	int				GetMaterial( int index ) override;
	void			GetContactPoint( Vector &out ) override;
	void			GetSurfaceNormal( Vector &out ) override;	// points away from this object
	float			GetNormalForce() override;
	float			GetEnergyAbsorbed() override;
	void			RecomputeFriction() override;
	void			ClearFrictionForce() override;
	void			MarkContactForDelete() override;
	void			DeleteAllMarkedContacts( bool wakeObjects ) override;
	void			NextFrictionData() override;
	float			GetFrictionCoefficient() override;

private:
	CJoltObject							*m_pObject;
	CUtlVector<JoltContactPoint_t *>	m_contacts;
	int									m_iCurrent;
	bool								m_bSwapped;	// current contact has this object as object1
};

//=============================================================================
// Constraints (physics_constraint.cpp)
//=============================================================================
enum EJoltConstraintType
{
	JOLT_CONSTRAINT_UNKNOWN = 0,
	JOLT_CONSTRAINT_RAGDOLL,	// SwingTwist/SixDOF
	JOLT_CONSTRAINT_HINGE,		// HingeConstraint
	JOLT_CONSTRAINT_FIXED,		// FixedConstraint
	JOLT_CONSTRAINT_SLIDING,	// SliderConstraint
	JOLT_CONSTRAINT_BALLSOCKET,	// PointConstraint
	JOLT_CONSTRAINT_PULLEY,		// PulleyConstraint
	JOLT_CONSTRAINT_LENGTH,		// DistanceConstraint
};

class CJoltConstraintGroup final : public IPhysicsConstraintGroup
{
public:
	CJoltConstraintGroup( CJoltEnvironment *pEnv, const constraint_groupparams_t &params );
	~CJoltConstraintGroup() override;

	void	Activate() override;
	bool	IsInErrorState() override;
	void	ClearErrorState() override;
	void	GetErrorParams( constraint_groupparams_t *pParams ) override;
	void	SetErrorParams( const constraint_groupparams_t &params ) override;
	void	SolvePenetration( IPhysicsObject *pObj0, IPhysicsObject *pObj1 ) override;

	// Internal
	void	AddConstraint( CJoltConstraint *pConstraint );
	void	RemoveConstraint( CJoltConstraint *pConstraint );
	bool	IsActive() const { return m_bActive; }
	// Extra solver iterations (additionalIterations) -> constraint priority /
	// PhysicsSettings::mNumVelocitySteps override per constraint.
	int		GetAdditionalIterations() const { return m_params.additionalIterations; }

private:
	CJoltEnvironment				*m_pEnv;
	CUtlVector<CJoltConstraint *>	m_constraints;
	constraint_groupparams_t		m_params;
	int								m_errorTicks = 0;
	bool							m_bActive = false;
	bool							m_bErrorState = false;
};

class CJoltConstraint final : public IPhysicsConstraint
{
public:
	CJoltConstraint( CJoltEnvironment *pEnv, CJoltObject *pReferenceObject, CJoltObject *pAttachedObject, CJoltConstraintGroup *pGroup, EJoltConstraintType type );
	~CJoltConstraint() override;

	// Type-specific initialization (each builds m_pConstraint; returns false on failure).
	bool	InitRagdoll( const constraint_ragdollparams_t &ragdoll );
	bool	InitHinge( const constraint_hingeparams_t &hinge );
	bool	InitFixed( const constraint_fixedparams_t &fixed );
	bool	InitSliding( const constraint_slidingparams_t &sliding );
	bool	InitBallsocket( const constraint_ballsocketparams_t &ballsocket );
	bool	InitPulley( const constraint_pulleyparams_t &pulley );
	bool	InitLength( const constraint_lengthparams_t &length );

	// IPhysicsConstraint
	void			Activate( void ) override;
	void			Deactivate( void ) override;
	void			SetGameData( void *gameData ) override;
	void			*GetGameData( void ) const override;
	IPhysicsObject	*GetReferenceObject( void ) const override;
	IPhysicsObject	*GetAttachedObject( void ) const override;
	void			SetLinearMotor( float speed, float maxLinearImpulse ) override;
	void			SetAngularMotor( float rotSpeed, float maxAngularImpulse ) override;
	void			UpdateRagdollTransforms( const matrix3x4_t &constraintToReference, const matrix3x4_t &constraintToAttached ) override;
	bool			GetConstraintTransform( matrix3x4_t *pConstraintToReference, matrix3x4_t *pConstraintToAttached ) const override;
	bool			GetConstraintParams( constraint_breakableparams_t *pParams ) const override;
	void			OutputDebugInfo() override;

	// Internal
	EJoltConstraintType		GetType() const						{ return m_type; }
	JPH::TwoBodyConstraint	*GetJoltConstraint() const			{ return m_pConstraint.GetPtr(); }
	CJoltConstraintGroup	*GetGroup() const					{ return m_pGroup; }
	bool					IsActive() const					{ return m_bActive; }
	// An attached object is being destroyed: remove the Jolt constraint and
	// null the pointer (IVP leaves the IPhysicsConstraint alive until the game
	// destroys it).
	void					OnObjectDestroyed( CJoltObject *pObject );
	// PostStep: compare last-step lambdas with forceLimit/torqueLimit; if
	// exceeded, Deactivate() and notify CJoltEnvironment::NotifyConstraintDisabled.
	bool					CheckBreak( float dt );
	bool					IsExternal() const;	// not part of a ragdoll group (IsAttachedToConstraint)

private:
	void					AddToSystem();
	void					RemoveFromSystem();
	// Body to constrain against when an object is static/world (Body::sFixedToWorld).
	JPH::Body				&GetJoltBody( CJoltObject *pObject ) const;

	CJoltEnvironment				*m_pEnv;
	CJoltObject						*m_pReferenceObject;
	CJoltObject						*m_pAttachedObject;
	CJoltConstraintGroup			*m_pGroup;
	EJoltConstraintType				m_type;
	JPH::Ref<JPH::TwoBodyConstraint>	m_pConstraint;
	void							*m_pGameData = nullptr;
	constraint_breakableparams_t	m_breakParams;			// GetConstraintParams
	matrix3x4_t						m_constraintToReference;	// GetConstraintTransform (inches)
	matrix3x4_t						m_constraintToAttached;
	float							m_flForceLimitJolt = 0.0f;	// N*s per step (0 = unbreakable)
	float							m_flTorqueLimitJolt = 0.0f;	// N*m*s per step
	bool							m_bActive = false;
	bool							m_bInSystem = false;
};

//=============================================================================
// CJoltSpring (physics_spring.cpp) - force based, applied in PreStep.
//=============================================================================
class CJoltSpring final : public IPhysicsSpring
{
public:
	CJoltSpring( CJoltEnvironment *pEnv, CJoltObject *pObjectStart, CJoltObject *pObjectEnd, const springparams_t &params );
	~CJoltSpring() override;

	void			GetEndpoints( Vector *worldPositionStart, Vector *worldPositionEnd ) override;
	void			SetSpringConstant( float flSpringContant ) override;
	void			SetSpringDamping( float flSpringDamping ) override;
	void			SetSpringLength( float flSpringLenght ) override;
	IPhysicsObject	*GetStartObject( void ) override;
	IPhysicsObject	*GetEndObject( void ) override;

	// Internal
	void			Simulate( float dt );				// PreStep
	void			OnObjectDestroyed( CJoltObject *pObject );

	friend bool SaveJoltSpring( const physsaveparams_t &params, CJoltSpring *pSpring );
	friend bool RestoreJoltSpring( const physrestoreparams_t &params, CJoltSpring **ppSpring );

private:
	CJoltEnvironment	*m_pEnv;
	CJoltObject			*m_pStart;
	CJoltObject			*m_pEnd;
	Vector				m_localStart;		// inches, start object space
	Vector				m_localEnd;			// inches, end object space
	float				m_flConstant;		// Source spring constant
	float				m_flNaturalLength;	// inches
	float				m_flDamping;
	float				m_flRelativeDamping;
	bool				m_bOnlyStretch;
};

//=============================================================================
// CJoltMotionController (physics_motioncontroller.cpp)
//=============================================================================
class CJoltMotionController final : public IPhysicsMotionController
{
public:
	CJoltMotionController( CJoltEnvironment *pEnv, IMotionEvent *pHandler );
	~CJoltMotionController() override;

	void	SetEventHandler( IMotionEvent *handler ) override;
	void	AttachObject( IPhysicsObject *pObject, bool checkIfAlreadyAttached ) override;
	void	DetachObject( IPhysicsObject *pObject ) override;
	int		CountObjects( void ) override;
	void	GetObjects( IPhysicsObject **pObjectList ) override;
	void	ClearObjects( void ) override;
	void	WakeObjects( void ) override;
	void	SetPriority( priority_t priority ) override;

	// Internal
	priority_t	GetPriority() const { return m_priority; }
	// PreStep: for each attached awake moveable object call IMotionEvent::Simulate
	// and apply the result (SIM_LOCAL_* in object space, SIM_GLOBAL_* world;
	// *_ACCELERATION ignores mass, *_FORCE is an impulse*dt like IVP).
	void		Simulate( float dt );
	void		OnObjectDestroyed( CJoltObject *pObject );

	friend bool SaveJoltMotionController( const physsaveparams_t &params, CJoltMotionController *pController );
	friend bool RestoreJoltMotionController( const physrestoreparams_t &params, CJoltMotionController **ppController );

private:
	CJoltEnvironment			*m_pEnv;
	IMotionEvent				*m_pHandler;
	CUtlVector<CJoltObject *>	m_objects;
	priority_t					m_priority = MEDIUM_PRIORITY;
};

//=============================================================================
// CJoltFluidController (physics_fluid.cpp)
//   The fluid object is a trigger body (LAYER_TRIGGER). Objects overlapping it
//   (sensor contact events) get buoyancy via JPH::Body::ApplyBuoyancyImpulse
//   in PreStep; FluidStartTouch/FluidEndTouch are raised from PostStep.
//=============================================================================
class CJoltFluidController final : public IPhysicsFluidController
{
public:
	CJoltFluidController( CJoltEnvironment *pEnv, CJoltObject *pFluidObject, const fluidparams_t &params );
	~CJoltFluidController() override;

	void	SetGameData( void *pGameData ) override;
	void	*GetGameData( void ) const override;
	void	GetSurfacePlane( Vector *pNormal, float *pDist ) const override;
	float	GetDensity() const override;
	void	WakeAllSleepingObjects() override;
	int		GetContents() const override;

	// Internal
	CJoltObject	*GetFluidObject() const { return m_pFluidObject; }
	void		OnObjectEnter( CJoltObject *pObject );	// PostStep (sensor contact added)
	void		OnObjectLeave( CJoltObject *pObject );	// PostStep (sensor contact removed)
	void		OnObjectDestroyed( CJoltObject *pObject );
	void		Simulate( float dt );					// PreStep buoyancy + drag + current

	friend bool SaveJoltFluidController( const physsaveparams_t &params, CJoltFluidController *pFluid );
	friend bool RestoreJoltFluidController( const physrestoreparams_t &params, CJoltFluidController **ppFluid );

private:
	CJoltEnvironment			*m_pEnv;
	CJoltObject					*m_pFluidObject;
	CUtlVector<CJoltObject *>	m_touching;
	void						*m_pGameData;
	Vector4D					m_surfacePlane;		// normal xyz, dist (inches), world space
	Vector						m_currentVelocity;	// inches/s
	float						m_flDensity;		// kg/m^3 (from fluid object's surfaceprop)
	float						m_flDamping;
	float						m_flTorqueFactor;
	float						m_flViscosityFactor;
	int							m_nContents;
	bool						m_bUseAerodynamics;
};

//=============================================================================
// Shadow controller (physics_shadow.cpp)
//=============================================================================

// Internal shadow-control state, Jolt units (meters, radians).
struct JoltShadowControlParams_t
{
	JPH::RVec3	targetPosition	= JPH::RVec3::sZero();
	JPH::Quat	targetRotation	= JPH::Quat::sIdentity();
	JPH::RVec3	lastPosition	= JPH::RVec3::sZero();	// estimate of where the object should be (teleport check)
	JPH::Vec3	lastImpulse		= JPH::Vec3::sZero();	// impulse applied last step (m/s)
	float		maxAngular		= 0.0f;		// rad/s
	float		maxDampAngular	= 0.0f;
	float		maxSpeed		= 0.0f;		// m/s
	float		maxDampSpeed	= 0.0f;
	float		dampFactor		= 1.0f;
	float		teleportDistance = 0.0f;	// meters, 0 = never
};

// Shared by IPhysicsObject::ComputeShadowControl, CJoltShadowController and
// CJoltPlayerController (IVP ComputeShadowControllerIVP equivalent).
// Returns the remaining secondsToArrival.
float ComputeShadowControllerJolt( CJoltObject *pObject, JoltShadowControlParams_t &params, float secondsToArrival, float dt );
// hlshadowcontrol_params_t (Source units) -> internal params.
void  ConvertShadowParamsToJolt( const hlshadowcontrol_params_t &in, JoltShadowControlParams_t &out );

class CJoltShadowController final : public IPhysicsShadowController
{
public:
	CJoltShadowController( CJoltObject *pObject, bool allowTranslation, bool allowRotation );
	~CJoltShadowController() override;

	void	Update( const Vector &position, const QAngle &angles, float timeOffset ) override;
	void	MaxSpeed( float maxSpeed, float maxAngularSpeed ) override;
	void	StepUp( float height ) override;
	void	SetTeleportDistance( float teleportDistance ) override;
	bool	AllowsTranslation() override;
	bool	AllowsRotation() override;
	void	SetPhysicallyControlled( bool isPhysicallyControlled ) override;
	bool	IsPhysicallyControlled() override;
	void	GetLastImpulse( Vector *pOut ) override;
	void	UseShadowMaterial( bool bUseShadowMaterial ) override;
	void	ObjectMaterialChanged( int materialIndex ) override;
	float	GetTargetPosition( Vector *pPositionOut, QAngle *pAnglesOut ) override;
	float	GetTeleportDistance( void ) override;
	void	GetMaxSpeed( float *pMaxSpeedOut, float *pMaxAngularSpeedOut ) override;

	// Internal
	CJoltObject	*GetObject() const { return m_pObject; }
	bool		IsEnabled() const { return m_bEnabled; }
	void		Enable( bool bEnable );
	void		Simulate( float dt );		// PreStep
	void		OnObjectDestroyed();		// object going away: m_pObject = nullptr

	friend bool SaveJoltShadowController( const physsaveparams_t &params, CJoltShadowController *pShadow );
	friend bool RestoreJoltShadowController( const physrestoreparams_t &params, CJoltShadowController **ppShadow, CJoltObject *pObject );

private:
	CJoltObject					*m_pObject;
	JoltShadowControlParams_t	m_shadow;
	float						m_flSecondsToArrival = 0.0f;
	JPH::Vec3					m_savedInertia = JPH::Vec3::sReplicate( 1.0f );	// restored when rotation allowed again
	int							m_savedMaterialIndex = 0;
	float						m_savedMass = 1.0f;			// restored on detach (IVP m_savedMass)
	unsigned short				m_savedCallbacks = 0;		// restored on detach (IVP m_savedFlags)
	bool						m_bEnabled = false;
	bool						m_bAllowTranslation;
	bool						m_bAllowRotation;
	bool						m_bPhysicallyControlled = false;
	bool						m_bUseShadowMaterial = true;
};

//=============================================================================
// CJoltPlayerController (physics_player_controller.cpp)
//   Shadow-style controller on a dynamic body (like IVP), not CharacterVirtual.
//=============================================================================
class CJoltPlayerController final : public IPhysicsPlayerController
{
public:
	CJoltPlayerController( CJoltEnvironment *pEnv, CJoltObject *pObject );
	~CJoltPlayerController() override;

	void	Update( const Vector &position, const Vector &velocity, float secondsToArrival, bool onground, IPhysicsObject *ground ) override;
	void	SetEventHandler( IPhysicsPlayerControllerEvent *handler ) override;
	bool	IsInContact( void ) override;
	void	MaxSpeed( const Vector &maxVelocity ) override;
	void	SetObject( IPhysicsObject *pObject ) override;
	int		GetShadowPosition( Vector *position, QAngle *angles ) override;
	void	StepUp( float height ) override;
	void	Jump() override;
	void	GetShadowVelocity( Vector *velocity ) override;
	IPhysicsObject *GetObject() override;
	void	GetLastImpulse( Vector *pOut ) override;
	void	SetPushMassLimit( float maxPushMass ) override;
	void	SetPushSpeedLimit( float maxPushSpeed ) override;
	float	GetPushMassLimit() override;
	float	GetPushSpeedLimit() override;
	bool	WasFrozen() override;

	// Internal
	CJoltObject	*GetJoltObject() const { return m_pObject; }
	void		Simulate( float dt );		// PreStep
	void		OnObjectDestroyed( CJoltObject *pObject );	// player or ground object

	friend bool SaveJoltPlayerController( const physsaveparams_t &params, CJoltPlayerController *pController );
	friend bool RestoreJoltPlayerController( const physrestoreparams_t &params, CJoltPlayerController **ppController );

private:
	void		AttachObject();
	void		DetachObject();

	CJoltEnvironment				*m_pEnv;
	CJoltObject						*m_pObject;
	CJoltObject						*m_pGround = nullptr;
	IPhysicsPlayerControllerEvent	*m_pHandler = nullptr;
	JoltShadowControlParams_t		m_shadow;
	Vector							m_targetPosition;		// inches
	Vector							m_targetVelocity;		// inches/s
	Vector							m_maxSpeed;				// inches/s
	Vector							m_groundPosition;		// ground-local position (inches)
	JPH::Vec3						m_lastImpulse = JPH::Vec3::sZero();
	float							m_flSecondsToArrival = 0.0f;
	float							m_flPushableMassLimit = VPHYSICS_MAX_MASS;
	float							m_flPushableSpeedLimit = 1e4f;
	unsigned short					m_savedCallbacks = 0;
	bool							m_bOnGround = false;
	bool							m_bEnable = false;
	bool							m_bUpdatedSinceLast = false;
	bool							m_bWasFrozen = false;
	int								m_ticksSinceUpdate = 0;
};

//=============================================================================
// Vehicles (physics_vehicle.cpp, physics_airboat.cpp)
//   CAR_WHEELS / CAR_RAYCAST -> JPH::VehicleConstraint + WheeledVehicleController.
//   Source expects IPhysicsObject wheels (GetWheel): one proxy CJoltObject
//   sphere per wheel, LAYER_NO_COLLIDE + kinematic, moved to the Jolt wheel
//   transform in PostStep, flagged CALLBACK_IS_VEHICLE_WHEEL.
//   AIRBOAT_RAYCAST / JETSKI_RAYCAST -> CJoltAirboatController (raycast pontoons
//   using IPhysicsGameTrace, forces applied in PreStep).
//=============================================================================
class CJoltVehicleController : public IPhysicsVehicleController
{
public:
	CJoltVehicleController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace );
	~CJoltVehicleController() override;

	virtual bool	Init();		// builds Jolt vehicle + wheel proxies; false on failure

	// IPhysicsVehicleController
	void			Update( float dt, vehicle_controlparams_t &controls ) override;
	const vehicle_operatingparams_t	&GetOperatingParams() override	{ return m_operatingParams; }
	const vehicleparams_t			&GetVehicleParams() override	{ return m_vehicleParams; }
	vehicleparams_t					&GetVehicleParamsForChange() override { return m_vehicleParams; }
	float			UpdateBooster( float dt ) override;
	int				GetWheelCount( void ) override					{ return m_wheelCount; }
	IPhysicsObject	*GetWheel( int index ) override;
	bool			GetWheelContactPoint( int index, Vector *pContactPoint, int *pSurfaceProps ) override;
	void			SetSpringLength( int wheelIndex, float length ) override;
	void			SetWheelFriction( int wheelIndex, float friction ) override;
	void			OnVehicleEnter( void ) override;
	void			OnVehicleExit( void ) override;
	void			SetEngineDisabled( bool bDisable ) override		{ m_bEngineDisabled = bDisable; }
	bool			IsEngineDisabled( void ) override				{ return m_bEngineDisabled; }
	void			GetCarSystemDebugData( vehicle_debugcarsystem_t &debugCarSystem ) override;
	void			VehicleDataReload() override;

	// Internal
	virtual void	PreStep( float dt );		// apply last controls to Jolt controller
	virtual void	PostStep( float dt );		// wheel proxies, operating params
	virtual void	OnObjectDestroyed( CJoltObject *pObject );
	CJoltObject		*GetBodyObject() const { return m_pBody; }
	unsigned int	GetVehicleType() const { return m_nVehicleType; }

	friend bool SaveJoltVehicleController( const physsaveparams_t &params, CJoltVehicleController *pController );
	friend bool RestoreJoltVehicleController( const physrestoreparams_t &params, CJoltVehicleController **ppController );

protected:
	void			CreateWheelProxies();
	void			DestroyWheelProxies();

	CJoltEnvironment					*m_pEnv;
	CJoltObject							*m_pBody;
	IPhysicsGameTrace					*m_pGameTrace;
	unsigned int						m_nVehicleType;
	vehicleparams_t						m_vehicleParams;
	vehicle_operatingparams_t			m_operatingParams;
	vehicle_controlparams_t				m_controls;
	JPH::Ref<JPH::VehicleConstraint>	m_pVehicleConstraint;		// null for airboat
	JPH::Ref<JPH::VehicleCollisionTester>	m_pCollisionTester;
	CJoltObject							*m_pWheels[VEHICLE_MAX_WHEEL_COUNT];
	int									m_wheelCount = 0;
	float								m_flBoostTimeLeft = 0.0f;
	float								m_flBoostDelay = 0.0f;
	bool								m_bEngineDisabled = false;
	bool								m_bOccupied = false;
};

class CJoltAirboatController final : public CJoltVehicleController
{
public:
	CJoltAirboatController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace );
	~CJoltAirboatController() override;

	bool	Init() override;
	void	Update( float dt, vehicle_controlparams_t &controls ) override;
	bool	GetWheelContactPoint( int index, Vector *pContactPoint, int *pSurfaceProps ) override;
	void	GetCarSystemDebugData( vehicle_debugcarsystem_t &debugCarSystem ) override;
	void	PreStep( float dt ) override;	// pontoon raycasts, buoyancy, thrust, steering
	void	PostStep( float dt ) override;

private:
	struct Pontoon_t
	{
		Vector	localPosition;		// inches, body space
		Vector	lastImpact;			// world, inches
		int		surfaceProps;
		bool	bInContact;
		bool	bInWater;
	};
	Pontoon_t	m_pontoons[VEHICLE_MAX_WHEEL_COUNT];
	float		m_flSteeringAngle = 0.0f;
	float		m_flThrust = 0.0f;
};

// physics_vehicle.cpp: dispatches on nVehicleType (airboat/jetski -> CJoltAirboatController).
IPhysicsVehicleController *CreateJoltVehicleController( CJoltEnvironment *pEnv, CJoltObject *pBody, const vehicleparams_t &params, unsigned int nVehicleType, IPhysicsGameTrace *pGameTrace );
// IVP ShouldOverrideWheelContactFriction equivalent (contact listener): wheels
// only get friction against ground-like surfaces.
bool JoltShouldOverrideWheelContactFriction( float *pFrictionOut, const CJoltObject *pObject0, const CJoltObject *pObject1, const Vector &surfaceNormal );

//=============================================================================
// Save / restore (physics_saverestore.cpp)
//   Mirrors vphysics/vphysics_saverestore.* : CJoltEnvironment::Save/Restore
//   dispatch on physsaveparams_t::type (PhysInterfaceId_t).
//=============================================================================
bool SaveJoltObject( const physsaveparams_t &params, CJoltObject *pObject );
bool RestoreJoltObject( const physrestoreparams_t &params, CJoltObject **ppObject );
bool SaveJoltFluidController( const physsaveparams_t &params, CJoltFluidController *pFluid );
bool RestoreJoltFluidController( const physrestoreparams_t &params, CJoltFluidController **ppFluid );
bool SaveJoltSpring( const physsaveparams_t &params, CJoltSpring *pSpring );
bool RestoreJoltSpring( const physrestoreparams_t &params, CJoltSpring **ppSpring );
bool SaveJoltConstraint( const physsaveparams_t &params, CJoltConstraint *pConstraint );
bool RestoreJoltConstraint( const physrestoreparams_t &params, CJoltConstraint **ppConstraint );
bool SaveJoltConstraintGroup( const physsaveparams_t &params, CJoltConstraintGroup *pGroup );
bool RestoreJoltConstraintGroup( const physrestoreparams_t &params, CJoltConstraintGroup **ppGroup );
bool SaveJoltShadowController( const physsaveparams_t &params, CJoltShadowController *pShadow );
bool RestoreJoltShadowController( const physrestoreparams_t &params, CJoltShadowController **ppShadow, CJoltObject *pObject );
bool SaveJoltPlayerController( const physsaveparams_t &params, CJoltPlayerController *pController );
bool RestoreJoltPlayerController( const physrestoreparams_t &params, CJoltPlayerController **ppController );
bool SaveJoltMotionController( const physsaveparams_t &params, CJoltMotionController *pController );
bool RestoreJoltMotionController( const physrestoreparams_t &params, CJoltMotionController **ppController );
bool SaveJoltVehicleController( const physsaveparams_t &params, CJoltVehicleController *pController );
bool RestoreJoltVehicleController( const physrestoreparams_t &params, CJoltVehicleController **ppController );
// Pointer fix-up after restore (physprerestoreparams_t recreated list / old->new map).
void JoltSaveRestorePreRestore( const physprerestoreparams_t &params );
void JoltSaveRestorePostRestore();

#endif // VPHYSICS_JOLT_INTERNAL_H
