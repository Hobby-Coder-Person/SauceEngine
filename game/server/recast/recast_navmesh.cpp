//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Per-level Recast/Detour navigation mesh (g_RecastNav).
//
// File format (maps/<mapname>.rcnav, little-endian, native struct layout):
//   RecastNavFileHeader_t
//   numTiles x { RecastNavTileHeader_t, tile data[dataSize] }
//
//=============================================================================//

#include "cbase.h"
#include "recast_include.h"
#include "recast_navmesh.h"
#include "recast_coords.h"
#include "filesystem.h"
#include "tier1/checksum_crc.h"
#include "ndebugoverlay.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

#define RECAST_MAX_PATH_POLYS		512
#define RECAST_MAX_STRAIGHT_POINTS	256
#define RECAST_QUERY_MAX_NODES		4096

ConVar recast_autobuild( "recast_autobuild", "0", FCVAR_GAMEDLL, "Build a Recast navmesh on level load when maps/<map>.rcnav is missing or stale (1 = build, 2 = build and save)." );
ConVar recast_debug( "recast_debug", "0", FCVAR_CHEAT, "Draw the Recast navmesh around the host player (1 = edges, 2 = filled polys + edges)." );
ConVar recast_debug_radius( "recast_debug_radius", "768", FCVAR_CHEAT, "Radius around the host player for recast_debug." );

CRecastNavMesh g_RecastNav;

struct RecastNavFileHeader_t
{
	int					magic;
	int					version;
	unsigned int		mapCRC;
	int					numTiles;
	dtNavMeshParams		meshParams;
	RecastBuildParams	buildParams;
};

struct RecastNavTileHeader_t
{
	dtTileRef			tileRef;
	int					dataSize;
};

static float RecastFrand()
{
	return RandomFloat( 0.0f, 0.9999f );
}

static CBasePlayer *RecastGetHostPlayer()
{
	CBasePlayer *pPlayer = UTIL_GetListenServerHost();
	if ( !pPlayer )
		pPlayer = UTIL_PlayerByIndex( 1 );
	return pPlayer;
}

//-----------------------------------------------------------------------------

CRecastNavMesh::CRecastNavMesh() : CAutoGameSystemPerFrame( "CRecastNavMesh" )
{
	m_pNavMesh = NULL;
	m_pQuery = NULL;
	m_pFilter = NULL;
	m_Params.SetDefaults();
	m_nMapCRC = 0;
	m_flNextDebugDraw = 0.0f;
}

CRecastNavMesh::~CRecastNavMesh()
{
	// Detour allocations may outlive the allocator at static destruction
	// time; Shutdown() is the normal release point.
}

void CRecastNavMesh::Shutdown()
{
	Clear();
}

void CRecastNavMesh::LevelInitPostEntity()
{
	m_flNextDebugDraw = 0.0f;
	Clear();

	if ( Load() )
		return;

	if ( recast_autobuild.GetInt() > 0 )
	{
		if ( Build() && recast_autobuild.GetInt() > 1 )
			Save();
	}
}

void CRecastNavMesh::LevelShutdownPostEntity()
{
	Clear();
}

void CRecastNavMesh::Clear()
{
	if ( m_pQuery )
	{
		dtFreeNavMeshQuery( m_pQuery );
		m_pQuery = NULL;
	}
	if ( m_pNavMesh )
	{
		dtFreeNavMesh( m_pNavMesh );
		m_pNavMesh = NULL;
	}
	if ( m_pFilter )
	{
		delete m_pFilter;
		m_pFilter = NULL;
	}
	m_nMapCRC = 0;
}

bool CRecastNavMesh::InitQuery()
{
	if ( !m_pNavMesh )
		return false;

	m_pQuery = dtAllocNavMeshQuery();
	if ( !m_pQuery || dtStatusFailed( m_pQuery->init( m_pNavMesh, RECAST_QUERY_MAX_NODES ) ) )
	{
		Warning( "[Recast] failed to init navmesh query\n" );
		Clear();
		return false;
	}

	m_pFilter = new dtQueryFilter;
	m_pFilter->setIncludeFlags( RECAST_FLAG_ALL ^ RECAST_FLAG_DISABLED );
	m_pFilter->setExcludeFlags( RECAST_FLAG_DISABLED );
	return true;
}

unsigned int CRecastNavMesh::ComputeMapCRC()
{
	const char *pszEnts = engine ? engine->GetMapEntitiesString() : NULL;
	CRC32_t crc;
	CRC32_Init( &crc );
	if ( pszEnts )
		CRC32_ProcessBuffer( &crc, pszEnts, V_strlen( pszEnts ) );
	const char *pszMap = STRING( gpGlobals->mapname );
	if ( pszMap )
		CRC32_ProcessBuffer( &crc, pszMap, V_strlen( pszMap ) );
	CRC32_Final( &crc );
	return (unsigned int)crc;
}

void CRecastNavMesh::GetDefaultFileName( char *pszOut, int nOutLen ) const
{
	V_snprintf( pszOut, nOutLen, "maps/%s.rcnav", STRING( gpGlobals->mapname ) );
}

bool CRecastNavMesh::Build()
{
	Clear();

	RecastBuildParams params;
	params.SetDefaults();

	DevMsg( "[Recast] building navmesh for %s...\n", STRING( gpGlobals->mapname ) );

	RecastBuildStats_t stats;
	memset( &stats, 0, sizeof( stats ) );
	dtNavMesh *pMesh = NULL;
	if ( !RecastBuildTiled( params, &pMesh, &stats, &m_Params ) || !pMesh )
	{
		Warning( "[Recast] navmesh build failed (%d input triangles)\n", stats.inputTris );
		return false;
	}

	m_pNavMesh = pMesh;
	if ( !InitQuery() )
		return false;

	m_nMapCRC = ComputeMapCRC();
	Msg( "[Recast] built %d/%d tiles, %d polys from %d triangles in %.2f s\n",
		stats.tilesBuilt, stats.tilesTotal, stats.polys, stats.inputTris, stats.seconds );
	return true;
}

bool CRecastNavMesh::Save( const char *pszFile ) const
{
	if ( !m_pNavMesh )
	{
		Warning( "[Recast] nothing to save\n" );
		return false;
	}

	char szPath[MAX_PATH];
	if ( !pszFile || !pszFile[0] )
	{
		GetDefaultFileName( szPath, sizeof( szPath ) );
		pszFile = szPath;
	}

	const dtNavMesh *pMesh = m_pNavMesh;

	RecastNavFileHeader_t hdr;
	memset( &hdr, 0, sizeof( hdr ) );
	hdr.magic = RECAST_NAV_MAGIC;
	hdr.version = RECAST_NAV_VERSION;
	hdr.mapCRC = m_nMapCRC;
	hdr.buildParams = m_Params;
	memcpy( &hdr.meshParams, pMesh->getParams(), sizeof( dtNavMeshParams ) );
	for ( int i = 0; i < pMesh->getMaxTiles(); ++i )
	{
		const dtMeshTile *pTile = pMesh->getTile( i );
		if ( pTile && pTile->header && pTile->dataSize > 0 )
			hdr.numTiles++;
	}

	FileHandle_t fh = filesystem->Open( pszFile, "wb", "MOD" );
	if ( fh == FILESYSTEM_INVALID_HANDLE )
	{
		Warning( "[Recast] could not open %s for writing\n", pszFile );
		return false;
	}

	filesystem->Write( &hdr, sizeof( hdr ), fh );
	for ( int i = 0; i < pMesh->getMaxTiles(); ++i )
	{
		const dtMeshTile *pTile = pMesh->getTile( i );
		if ( !pTile || !pTile->header || pTile->dataSize <= 0 )
			continue;

		RecastNavTileHeader_t th;
		th.tileRef = pMesh->getTileRef( pTile );
		th.dataSize = pTile->dataSize;
		filesystem->Write( &th, sizeof( th ), fh );
		filesystem->Write( pTile->data, pTile->dataSize, fh );
	}
	filesystem->Close( fh );

	Msg( "[Recast] saved %d tiles to %s\n", hdr.numTiles, pszFile );
	return true;
}

bool CRecastNavMesh::Load( const char *pszFile, bool bIgnoreMapCRC )
{
	Clear();

	char szPath[MAX_PATH];
	if ( !pszFile || !pszFile[0] )
	{
		GetDefaultFileName( szPath, sizeof( szPath ) );
		pszFile = szPath;
	}

	FileHandle_t fh = filesystem->Open( pszFile, "rb", "MOD" );
	if ( fh == FILESYSTEM_INVALID_HANDLE )
		return false;

	RecastNavFileHeader_t hdr;
	if ( filesystem->Read( &hdr, sizeof( hdr ), fh ) != (int)sizeof( hdr ) ||
		hdr.magic != RECAST_NAV_MAGIC || hdr.version != RECAST_NAV_VERSION )
	{
		Warning( "[Recast] %s: bad header or version\n", pszFile );
		filesystem->Close( fh );
		return false;
	}

	const unsigned int nCRC = ComputeMapCRC();
	if ( !bIgnoreMapCRC && hdr.mapCRC != nCRC )
	{
		Warning( "[Recast] %s was built for a different version of this map; rebuild with recast_build (or recast_load <file> 1 to force)\n", pszFile );
		filesystem->Close( fh );
		return false;
	}

	dtNavMesh *pMesh = dtAllocNavMesh();
	if ( !pMesh || dtStatusFailed( pMesh->init( &hdr.meshParams ) ) )
	{
		if ( pMesh )
			dtFreeNavMesh( pMesh );
		filesystem->Close( fh );
		return false;
	}

	int nLoaded = 0;
	for ( int i = 0; i < hdr.numTiles; ++i )
	{
		RecastNavTileHeader_t th;
		if ( filesystem->Read( &th, sizeof( th ), fh ) != (int)sizeof( th ) )
			break;
		if ( !th.tileRef || th.dataSize <= 0 || th.dataSize > ( 64 << 20 ) )
			break;

		unsigned char *pData = (unsigned char *)dtAlloc( th.dataSize, DT_ALLOC_PERM );
		if ( !pData )
			break;
		if ( filesystem->Read( pData, th.dataSize, fh ) != th.dataSize )
		{
			dtFree( pData );
			break;
		}
		if ( dtStatusFailed( pMesh->addTile( pData, th.dataSize, DT_TILE_FREE_DATA, th.tileRef, 0 ) ) )
		{
			dtFree( pData );
			continue;
		}
		++nLoaded;
	}
	filesystem->Close( fh );

	if ( nLoaded == 0 )
	{
		dtFreeNavMesh( pMesh );
		Warning( "[Recast] %s contained no usable tiles\n", pszFile );
		return false;
	}

	m_pNavMesh = pMesh;
	m_Params = hdr.buildParams;
	if ( !InitQuery() )
		return false;
	m_nMapCRC = hdr.mapCRC;

	DevMsg( "[Recast] loaded %d tiles from %s\n", nLoaded, pszFile );
	return true;
}

//-----------------------------------------------------------------------------
// Queries
//-----------------------------------------------------------------------------
static bool RecastFindNearestPoly( const dtNavMeshQuery *pQuery, const dtQueryFilter *pFilter,
	const float *pos, const float *ext, dtPolyRef *pRef, float *nearest )
{
	*pRef = 0;
	if ( dtStatusFailed( pQuery->findNearestPoly( pos, ext, pFilter, pRef, nearest ) ) )
		return false;
	return *pRef != 0;
}

bool CRecastNavMesh::FindPath( const Vector &vStart, const Vector &vEnd, CUtlVector<Vector> &out, bool *pbPartial ) const
{
	out.RemoveAll();
	if ( pbPartial )
		*pbPartial = false;
	if ( !IsLoaded() )
		return false;

	float spos[3], epos[3], sNear[3], eNear[3];
	RecastToRC( vStart, spos );
	RecastToRC( vEnd, epos );

	// Search box: generous vertically since origins sit on the floor and
	// the detail mesh can differ by a few cell heights.
	const float ext[3] = { 64.0f, 96.0f, 64.0f };

	dtPolyRef startRef, endRef;
	if ( !RecastFindNearestPoly( m_pQuery, m_pFilter, spos, ext, &startRef, sNear ) )
		return false;
	if ( !RecastFindNearestPoly( m_pQuery, m_pFilter, epos, ext, &endRef, eNear ) )
		return false;

	dtPolyRef polys[RECAST_MAX_PATH_POLYS];
	int nPolys = 0;
	dtStatus status = m_pQuery->findPath( startRef, endRef, sNear, eNear, m_pFilter, polys, &nPolys, RECAST_MAX_PATH_POLYS );
	if ( dtStatusFailed( status ) || nPolys <= 0 )
		return false;

	bool bPartial = dtStatusDetail( status, DT_PARTIAL_RESULT ) || polys[nPolys - 1] != endRef;

	// When partial, the corridor ends elsewhere: clamp the end point onto it.
	float pathEnd[3];
	dtVcopy( pathEnd, eNear );
	if ( polys[nPolys - 1] != endRef )
		m_pQuery->closestPointOnPoly( polys[nPolys - 1], epos, pathEnd, NULL );

	float straight[RECAST_MAX_STRAIGHT_POINTS * 3];
	unsigned char straightFlags[RECAST_MAX_STRAIGHT_POINTS];
	dtPolyRef straightRefs[RECAST_MAX_STRAIGHT_POINTS];
	int nStraight = 0;
	status = m_pQuery->findStraightPath( sNear, pathEnd, polys, nPolys, straight, straightFlags, straightRefs,
		&nStraight, RECAST_MAX_STRAIGHT_POINTS, 0 );
	if ( dtStatusFailed( status ) || nStraight <= 0 )
		return false;

	out.EnsureCapacity( nStraight );
	for ( int i = 0; i < nStraight; ++i )
		out.AddToTail( RecastFromRC( &straight[i * 3] ) );

	if ( pbPartial )
		*pbPartial = bPartial;
	return true;
}

bool CRecastNavMesh::FindNearestPoint( const Vector &vPos, Vector *pOut, float flSearchRadius ) const
{
	if ( !IsLoaded() )
		return false;

	float pos[3], nearest[3];
	RecastToRC( vPos, pos );
	const float ext[3] = { flSearchRadius, flSearchRadius, flSearchRadius };
	dtPolyRef ref;
	if ( !RecastFindNearestPoly( m_pQuery, m_pFilter, pos, ext, &ref, nearest ) )
		return false;
	if ( pOut )
		*pOut = RecastFromRC( nearest );
	return true;
}

bool CRecastNavMesh::Raycast( const Vector &vStart, const Vector &vEnd, Vector *pHit ) const
{
	if ( pHit )
		*pHit = vEnd;
	if ( !IsLoaded() )
		return true;	// no mesh: treat as blocked

	float spos[3], epos[3], sNear[3];
	RecastToRC( vStart, spos );
	RecastToRC( vEnd, epos );
	const float ext[3] = { 32.0f, 96.0f, 32.0f };
	dtPolyRef startRef;
	if ( !RecastFindNearestPoly( m_pQuery, m_pFilter, spos, ext, &startRef, sNear ) )
		return true;

	float t = 0.0f, hitNormal[3];
	dtPolyRef visited[RECAST_MAX_PATH_POLYS];
	int nVisited = 0;
	if ( dtStatusFailed( m_pQuery->raycast( startRef, sNear, epos, m_pFilter, &t, hitNormal, visited, &nVisited, RECAST_MAX_PATH_POLYS ) ) )
		return true;

	if ( t >= 1.0f || t == FLT_MAX )
		return false;

	if ( pHit )
	{
		float hit[3];
		dtVlerp( hit, sNear, epos, t );
		*pHit = RecastFromRC( hit );
	}
	return true;
}

bool CRecastNavMesh::RandomPoint( Vector *pOut ) const
{
	if ( !IsLoaded() )
		return false;
	dtPolyRef ref = 0;
	float pt[3];
	if ( dtStatusFailed( m_pQuery->findRandomPoint( m_pFilter, RecastFrand, &ref, pt ) ) || !ref )
		return false;
	if ( pOut )
		*pOut = RecastFromRC( pt );
	return true;
}

//-----------------------------------------------------------------------------
// Debug draw refresh
//-----------------------------------------------------------------------------
void CRecastNavMesh::FrameUpdatePostEntityThink()
{
	int nMode = recast_debug.GetInt();
	if ( nMode <= 0 || !IsLoaded() )
		return;
	if ( gpGlobals->curtime < m_flNextDebugDraw )
		return;

	const float flInterval = 0.5f;
	m_flNextDebugDraw = gpGlobals->curtime + flInterval;

	CBasePlayer *pPlayer = RecastGetHostPlayer();
	if ( !pPlayer )
		return;

	DebugDraw( pPlayer->GetAbsOrigin(), recast_debug_radius.GetFloat(), nMode, flInterval + 0.05f );
}

//-----------------------------------------------------------------------------
// Console commands
//-----------------------------------------------------------------------------
CON_COMMAND_F( recast_build, "Build the Recast navmesh for the current map.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	g_RecastNav.Build();
}

CON_COMMAND_F( recast_save, "Save the Recast navmesh to maps/<map>.rcnav (or the given file).", FCVAR_GAMEDLL )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	g_RecastNav.Save( args.ArgC() > 1 ? args.Arg( 1 ) : NULL );
}

CON_COMMAND_F( recast_load, "Load the Recast navmesh from maps/<map>.rcnav (or the given file). Second arg 1 ignores the map CRC.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	const char *pszFile = args.ArgC() > 1 ? args.Arg( 1 ) : NULL;
	bool bForce = args.ArgC() > 2 && atoi( args.Arg( 2 ) ) != 0;
	if ( !g_RecastNav.Load( pszFile, bForce ) )
		Warning( "[Recast] load failed\n" );
}

CON_COMMAND_F( recast_clear, "Free the current Recast navmesh.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	g_RecastNav.Clear();
}

CON_COMMAND_F( recast_testpath, "Find a Recast path from the host player to the crosshair and draw it.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;

	if ( !g_RecastNav.IsLoaded() )
	{
		Warning( "[Recast] no navmesh loaded\n" );
		return;
	}

	CBasePlayer *pPlayer = RecastGetHostPlayer();
	if ( !pPlayer )
		return;

	Vector vecFwd;
	pPlayer->EyeVectors( &vecFwd );
	trace_t tr;
	UTIL_TraceLine( pPlayer->EyePosition(), pPlayer->EyePosition() + vecFwd * MAX_TRACE_LENGTH, MASK_SOLID, pPlayer, COLLISION_GROUP_NONE, &tr );

	CUtlVector<Vector> path;
	bool bPartial = false;
	const float flDuration = 10.0f;
	if ( !g_RecastNav.FindPath( pPlayer->GetAbsOrigin(), tr.endpos, path, &bPartial ) )
	{
		Msg( "[Recast] no path found\n" );
		NDebugOverlay::Cross3D( tr.endpos, 16.0f, 255, 0, 0, true, flDuration );
		return;
	}

	const Vector up( 0, 0, 8 );
	for ( int i = 0; i + 1 < path.Count(); ++i )
		NDebugOverlay::Line( path[i] + up, path[i + 1] + up, bPartial ? 255 : 0, 255, 0, true, flDuration );
	for ( int i = 0; i < path.Count(); ++i )
		NDebugOverlay::Cross3D( path[i] + up, 6.0f, 255, 255, 0, true, flDuration );
	NDebugOverlay::Cross3D( tr.endpos, 16.0f, 0, 128, 255, true, flDuration );

	Msg( "[Recast] path: %d points%s\n", path.Count(), bPartial ? " (partial)" : "" );
}
