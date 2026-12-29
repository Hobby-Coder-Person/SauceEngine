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
#include "world.h"
#include "ai_basenpc.h"
#include "ai_default.h"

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
	{
		CRC32_ProcessBuffer( &crc, pszMap, V_strlen( pszMap ) );

		// BSP identity beyond the entity lump: file size (cheap stat) and the
		// world bounds. File time is deliberately not used so a copied or
		// reinstalled map keeps its navmesh.
		char szBsp[MAX_PATH];
		V_snprintf( szBsp, sizeof( szBsp ), "maps/%s.bsp", pszMap );
		unsigned int nBspSize = filesystem ? filesystem->Size( szBsp, "GAME" ) : 0;
		CRC32_ProcessBuffer( &crc, &nBspSize, sizeof( nBspSize ) );
	}
	CWorld *pWorld = GetWorldEntity();
	if ( pWorld )
	{
		Vector vMins, vMaxs;
		pWorld->GetWorldBounds( vMins, vMaxs );
		CRC32_ProcessBuffer( &crc, &vMins, sizeof( vMins ) );
		CRC32_ProcessBuffer( &crc, &vMaxs, sizeof( vMaxs ) );
	}
	CRC32_Final( &crc );
	return (unsigned int)crc;
}

void CRecastNavMesh::GetDefaultFileName( char *pszOut, int nOutLen ) const
{
	V_snprintf( pszOut, nOutLen, "maps/%s.rcnav", STRING( gpGlobals->mapname ) );
}

bool CRecastNavMesh::ResolveFileName( const char *pszFile, char *pszOut, int nOutLen ) const
{
	if ( !pszFile || !pszFile[0] )
	{
		GetDefaultFileName( pszOut, nOutLen );
		return true;
	}

	if ( V_strstr( pszFile, ".." ) || strchr( pszFile, ':' ) || V_IsAbsolutePath( pszFile ) ||
		pszFile[0] == '/' || pszFile[0] == '\\' )
	{
		Warning( "[Recast] invalid navmesh file name '%s' (must be relative, inside maps/)\n", pszFile );
		return false;
	}

	char szName[MAX_PATH];
	V_strncpy( szName, pszFile, sizeof( szName ) );
	V_FixSlashes( szName, '/' );

	// Drop an explicit "maps/" prefix and any extension; both are forced below.
	const char *pszName = szName;
	if ( !V_strnicmp( pszName, "maps/", 5 ) )
		pszName += 5;

	char szBase[MAX_PATH];
	V_StripExtension( pszName, szBase, sizeof( szBase ) );
	if ( !szBase[0] )
	{
		Warning( "[Recast] invalid navmesh file name '%s'\n", pszFile );
		return false;
	}

	V_snprintf( pszOut, nOutLen, "maps/%s.rcnav", szBase );
	return true;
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
	if ( !ResolveFileName( pszFile, szPath, sizeof( szPath ) ) )
		return false;
	pszFile = szPath;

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

//-----------------------------------------------------------------------------
// .rcnav validation. The file comes from disk (possibly a downloaded map
// package), so nothing in it is trusted before Detour dereferences it.
//-----------------------------------------------------------------------------
#define RECAST_MAX_TILE_BYTES	( 64 << 20 )
#define RECAST_MAX_TILE_COUNT	( 1 << 20 )

static inline bool RecastIsFinite( float f )
{
	return IsFinite( f ) && fabsf( f ) < 1.0e7f;
}

static bool RecastValidateFileHeader( const RecastNavFileHeader_t &hdr )
{
	const dtNavMeshParams &mp = hdr.meshParams;
	for ( int k = 0; k < 3; ++k )
		if ( !RecastIsFinite( mp.orig[k] ) )
			return false;
	if ( !RecastIsFinite( mp.tileWidth ) || mp.tileWidth <= 0.0f || !RecastIsFinite( mp.tileHeight ) || mp.tileHeight <= 0.0f )
		return false;
	if ( mp.maxTiles <= 0 || mp.maxTiles > ( 1 << 14 ) || mp.maxPolys <= 0 || mp.maxPolys > ( 1 << 20 ) )
		return false;
	if ( hdr.numTiles <= 0 || hdr.numTiles > mp.maxTiles )
		return false;

	const RecastBuildParams &bp = hdr.buildParams;
	if ( !RecastIsFinite( bp.agentRadius ) || bp.agentRadius <= 0.0f ||
		!RecastIsFinite( bp.agentHeight ) || bp.agentHeight <= 0.0f ||
		!RecastIsFinite( bp.cellSize ) || bp.cellSize <= 0.0f ||
		!RecastIsFinite( bp.cellHeight ) || bp.cellHeight <= 0.0f )
		return false;
	return true;
}

// Recomputes the tile size exactly like dtCreateNavMeshData()/dtNavMesh::addTile()
// lay it out, then checks every index Detour follows without bounds checks.
static bool RecastValidateTileData( const unsigned char *pData, int dataSize, const dtNavMeshParams &mp )
{
	if ( dataSize < (int)sizeof( dtMeshHeader ) )
		return false;

	const dtMeshHeader *h = (const dtMeshHeader *)pData;
	if ( h->magic != DT_NAVMESH_MAGIC || h->version != DT_NAVMESH_VERSION )
		return false;

	const int kMax = 1 << 20;
	if ( h->polyCount <= 0 || h->polyCount > mp.maxPolys || h->vertCount <= 0 || h->vertCount > 0xffff ||
		h->maxLinkCount < 0 || h->maxLinkCount > kMax || h->detailMeshCount < 0 || h->detailMeshCount > h->polyCount ||
		h->detailVertCount < 0 || h->detailVertCount > kMax || h->detailTriCount < 0 || h->detailTriCount > kMax ||
		h->bvNodeCount < 0 || h->bvNodeCount > h->polyCount * 2 || h->offMeshConCount < 0 || h->offMeshConCount > h->polyCount ||
		h->offMeshBase < 0 || h->offMeshBase > h->polyCount || h->layer < 0 )
		return false;
	for ( int k = 0; k < 3; ++k )
		if ( !RecastIsFinite( h->bmin[k] ) || !RecastIsFinite( h->bmax[k] ) )
			return false;
	if ( !RecastIsFinite( h->bvQuantFactor ) )
		return false;

	const long long headerSize		= dtAlign4( sizeof( dtMeshHeader ) );
	const long long vertsSize		= dtAlign4( sizeof( float ) * 3 * h->vertCount );
	const long long polysSize		= dtAlign4( sizeof( dtPoly ) * h->polyCount );
	const long long linksSize		= dtAlign4( sizeof( dtLink ) * h->maxLinkCount );
	const long long detailMeshesSize	= dtAlign4( sizeof( dtPolyDetail ) * h->detailMeshCount );
	const long long detailVertsSize	= dtAlign4( sizeof( float ) * 3 * h->detailVertCount );
	const long long detailTrisSize	= dtAlign4( sizeof( unsigned char ) * 4 * h->detailTriCount );
	const long long bvtreeSize		= dtAlign4( sizeof( dtBVNode ) * h->bvNodeCount );
	const long long offMeshSize		= dtAlign4( sizeof( dtOffMeshConnection ) * h->offMeshConCount );
	const long long expected = headerSize + vertsSize + polysSize + linksSize + detailMeshesSize +
		detailVertsSize + detailTrisSize + bvtreeSize + offMeshSize;
	if ( expected != (long long)dataSize )
		return false;

	const unsigned char *d = pData + headerSize;
	const float *verts = (const float *)d;					d += vertsSize;
	const dtPoly *polys = (const dtPoly *)d;				d += polysSize;
	d += linksSize;
	const dtPolyDetail *dmeshes = (const dtPolyDetail *)d;	d += detailMeshesSize;
	const float *dverts = (const float *)d;				d += detailVertsSize;
	const unsigned char *dtris = d;							d += detailTrisSize;
	const dtBVNode *bv = (const dtBVNode *)d;				d += bvtreeSize;
	const dtOffMeshConnection *offs = (const dtOffMeshConnection *)d;

	for ( int i = 0; i < h->vertCount * 3; ++i )
		if ( !RecastIsFinite( verts[i] ) )
			return false;

	for ( int i = 0; i < h->detailVertCount * 3; ++i )
		if ( !RecastIsFinite( dverts[i] ) )
			return false;

	for ( int i = 0; i < h->polyCount; ++i )
	{
		const dtPoly &p = polys[i];
		if ( p.vertCount < ( p.getType() == DT_POLYTYPE_OFFMESH_CONNECTION ? 2 : 3 ) || p.vertCount > DT_VERTS_PER_POLYGON )
			return false;
		for ( int j = 0; j < p.vertCount; ++j )
		{
			if ( p.verts[j] >= h->vertCount )
				return false;
			const unsigned short nei = p.neis[j];
			if ( nei && !( nei & DT_EXT_LINK ) && (int)( nei - 1 ) >= h->polyCount )
				return false;
		}
	}

	for ( int i = 0; i < h->detailMeshCount; ++i )
	{
		const dtPolyDetail &pd = dmeshes[i];
		if ( (long long)pd.vertBase + pd.vertCount > h->detailVertCount || (long long)pd.triBase + pd.triCount > h->detailTriCount )
			return false;
		const int nIdx = polys[i].vertCount + pd.vertCount;
		for ( int j = 0; j < pd.triCount; ++j )
		{
			const unsigned char *t = &dtris[( pd.triBase + j ) * 4];
			if ( t[0] >= nIdx || t[1] >= nIdx || t[2] >= nIdx )
				return false;
		}
	}

	for ( int i = 0; i < h->bvNodeCount; ++i )
	{
		const int idx = bv[i].i;
		// Leaf: poly index. Internal: escape offset (-idx), must stay inside the tree.
		if ( idx >= 0 ? idx >= h->polyCount : ( idx < -h->bvNodeCount || i - idx > h->bvNodeCount ) )
			return false;
	}

	for ( int i = 0; i < h->offMeshConCount; ++i )
	{
		if ( offs[i].poly < h->offMeshBase || offs[i].poly >= h->polyCount )
			return false;
		for ( int k = 0; k < 6; ++k )
			if ( !RecastIsFinite( offs[i].pos[k] ) )
				return false;
	}
	return true;
}

bool CRecastNavMesh::Load( const char *pszFile, bool bIgnoreMapCRC )
{
	Clear();

	char szPath[MAX_PATH];
	if ( !ResolveFileName( pszFile, szPath, sizeof( szPath ) ) )
		return false;
	pszFile = szPath;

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

	if ( !RecastValidateFileHeader( hdr ) )
	{
		Warning( "[Recast] %s: invalid mesh or build parameters\n", pszFile );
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

	// Any malformed tile fails the whole load: a partially loaded mesh
	// would silently produce wrong routes.
	bool bOk = true;
	int nLoaded = 0;
	for ( int i = 0; i < hdr.numTiles && bOk; ++i )
	{
		bOk = false;

		RecastNavTileHeader_t th;
		if ( filesystem->Read( &th, sizeof( th ), fh ) != (int)sizeof( th ) )
			break;
		if ( !th.tileRef || th.dataSize < (int)sizeof( dtMeshHeader ) || th.dataSize > RECAST_MAX_TILE_BYTES )
			break;

		unsigned char *pData = (unsigned char *)dtAlloc( th.dataSize, DT_ALLOC_PERM );
		if ( !pData )
			break;
		if ( filesystem->Read( pData, th.dataSize, fh ) != th.dataSize ||
			!RecastValidateTileData( pData, th.dataSize, hdr.meshParams ) )
		{
			dtFree( pData );
			break;
		}
		if ( dtStatusFailed( pMesh->addTile( pData, th.dataSize, DT_TILE_FREE_DATA, th.tileRef, 0 ) ) )
		{
			dtFree( pData );
			break;
		}
		++nLoaded;
		bOk = true;
	}
	filesystem->Close( fh );

	if ( !bOk || nLoaded == 0 )
	{
		dtFreeNavMesh( pMesh );	// frees the tiles already added (DT_TILE_FREE_DATA)
		Warning( "[Recast] %s: corrupt or empty tile data (%d of %d tiles read); rebuild with recast_build\n", pszFile, nLoaded, hdr.numTiles );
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
	{
		if ( dtStatusFailed( m_pQuery->closestPointOnPoly( polys[nPolys - 1], epos, pathEnd, NULL ) ) )
		{
			// Fall back to the nearest point on the last corridor poly's
			// boundary; failing that, give up.
			if ( dtStatusFailed( m_pQuery->closestPointOnPolyBoundary( polys[nPolys - 1], epos, pathEnd ) ) )
				return false;
		}
		bPartial = true;
	}

	float straight[RECAST_MAX_STRAIGHT_POINTS * 3];
	unsigned char straightFlags[RECAST_MAX_STRAIGHT_POINTS];
	dtPolyRef straightRefs[RECAST_MAX_STRAIGHT_POINTS];
	int nStraight = 0;
	status = m_pQuery->findStraightPath( sNear, pathEnd, polys, nPolys, straight, straightFlags, straightRefs,
		&nStraight, RECAST_MAX_STRAIGHT_POINTS, 0 );
	if ( dtStatusFailed( status ) || nStraight <= 0 )
		return false;
	// Ran out of straight-path slots: the returned points stop short of the goal.
	if ( dtStatusDetail( status, DT_BUFFER_TOO_SMALL ) )
		bPartial = true;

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

bool CRecastNavMesh::RandomPointAround( const Vector &vCenter, float flRadius, Vector *pOut ) const
{
	if ( !IsLoaded() )
		return false;
	float pos[3], nearest[3], pt[3];
	RecastToRC( vCenter, pos );
	const float ext[3] = { 32.0f, 96.0f, 32.0f };
	dtPolyRef startRef = 0, ref = 0;
	if ( !RecastFindNearestPoly( m_pQuery, m_pFilter, pos, ext, &startRef, nearest ) )
		return false;
	if ( dtStatusFailed( m_pQuery->findRandomPointAroundCircle( startRef, nearest, flRadius, m_pFilter, RecastFrand, &ref, pt ) ) || !ref )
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

CON_COMMAND_F( recast_save, "Save the Recast navmesh to maps/<map>.rcnav, or maps/<name>.rcnav when a name is given.", FCVAR_GAMEDLL )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	g_RecastNav.Save( args.ArgC() > 1 ? args.Arg( 1 ) : NULL );
}

CON_COMMAND_F( recast_load, "Load the Recast navmesh from maps/<map>.rcnav, or maps/<name>.rcnav when a name is given. Second arg 1 ignores the map CRC.", FCVAR_CHEAT )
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

//-----------------------------------------------------------------------------
// [SEC-RECAST] NPC pathing test: send every ground NPC to a random navmesh
// point it can reach, then report how many got there. Works without a
// player's crosshair, so it can run on a dedicated server.
//-----------------------------------------------------------------------------
struct RecastNPCTest_t
{
	EHANDLE	hNPC;
	Vector	vGoal;
	float	flStartDist;
};
static CUtlVector<RecastNPCTest_t> s_RecastNPCTests;

CON_COMMAND_F( recast_npc_test, "Send every ground NPC to a random navmesh point it can reach, 256 to <maxdist> units away (default 1500). Check later with recast_npc_report.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	if ( !g_RecastNav.IsLoaded() )
	{
		Warning( "[Recast] no navmesh loaded\n" );
		return;
	}
	const float flMaxDist = args.ArgC() > 1 ? MAX( 300.0f, (float)atof( args.Arg( 1 ) ) ) : 1500.0f;
	s_RecastNPCTests.RemoveAll();
	int nNPCs = 0, nNoGoal = 0;
	for ( CAI_BaseNPC *pNPC = gEntList.NextEntByClass( (CAI_BaseNPC *)NULL ); pNPC; pNPC = gEntList.NextEntByClass( pNPC ) )
	{
		if ( !pNPC->IsAlive() || !( pNPC->CapabilitiesGet() & bits_CAP_MOVE_GROUND ) || pNPC->GetMoveType() == MOVETYPE_NONE )
			continue;
		nNPCs++;
		const Vector vStart = pNPC->GetAbsOrigin();
		Vector vGoal;
		bool bFound = false;
		for ( int nTry = 0; nTry < 40 && !bFound; ++nTry )
		{
			if ( !g_RecastNav.RandomPointAround( vStart, flMaxDist, &vGoal ) )
				break;
			const float flDist = ( vGoal - vStart ).Length();
			if ( flDist < 256.0f || flDist > flMaxDist )
				continue;
			CUtlVector<Vector> path;
			bool bPartial = true;
			bFound = g_RecastNav.FindPath( vStart, vGoal, path, &bPartial ) && !bPartial;
		}
		if ( !bFound )
		{
			nNoGoal++;
			continue;
		}
		pNPC->m_vecLastPosition = vGoal;
		if ( pNPC->m_hCine != NULL )
			pNPC->ExitScriptedSequence();
		pNPC->SetSchedule( SCHED_FORCED_GO_RUN );
		pNPC->m_flMoveWaitFinished = gpGlobals->curtime;

		RecastNPCTest_t &t = s_RecastNPCTests[ s_RecastNPCTests.AddToTail() ];
		t.hNPC = pNPC;
		t.vGoal = vGoal;
		t.flStartDist = ( vGoal - vStart ).Length();
	}
	Msg( "[Recast] npc test: %d ground NPCs, %d sent, %d without a reachable goal\n", nNPCs, s_RecastNPCTests.Count(), nNoGoal );
}

CON_COMMAND_F( recast_npc_report, "Report how many NPCs sent by recast_npc_test reached their goal. 'recast_npc_report all' lists each NPC.", FCVAR_CHEAT )
{
	if ( !UTIL_IsCommandIssuedByServerAdmin() )
		return;
	const bool bAll = args.ArgC() > 1 && !V_stricmp( args.Arg( 1 ), "all" );
	int nReached = 0, nGone = 0, nCloser = 0;
	float flMoved = 0.0f;
	for ( int i = 0; i < s_RecastNPCTests.Count(); ++i )
	{
		const RecastNPCTest_t &t = s_RecastNPCTests[i];
		CAI_BaseNPC *pNPC = dynamic_cast<CAI_BaseNPC *>( t.hNPC.Get() );
		if ( !pNPC || !pNPC->IsAlive() )
		{
			nGone++;
			continue;
		}
		const float flDist = ( t.vGoal - pNPC->GetAbsOrigin() ).Length2D();
		const bool bReached = flDist < 72.0f && fabsf( t.vGoal.z - pNPC->GetAbsOrigin().z ) < 72.0f;
		nReached += bReached;
		nCloser += ( !bReached && flDist < t.flStartDist * 0.5f );
		flMoved += MAX( 0.0f, t.flStartDist - flDist );
		if ( bAll )
		{
			const CAI_Schedule *pSched = pNPC->GetCurSchedule();
			Msg( "  %-20s #%-4d %s  left %6.0f of %6.0f  schedule %s\n", pNPC->GetClassname(), pNPC->entindex(),
				bReached ? "REACHED" : "      -", flDist, t.flStartDist, pSched ? pSched->GetName() : "none" );
		}
	}
	const int nAlive = s_RecastNPCTests.Count() - nGone;
	Msg( "[Recast] npc report: %d/%d reached, %d more than halfway, %d gone, average progress %.0f units\n",
		nReached, nAlive, nCloser, nGone, nAlive ? flMoved / nAlive : 0.0f );
}
