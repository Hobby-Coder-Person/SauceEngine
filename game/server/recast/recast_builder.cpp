//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Tiled Recast navmesh builder. Each tile is built from the
//          geometry collected for its own AABB (+ border), which keeps
//          memory bounded and respects the 64k displacement triangle cap.
//
//=============================================================================//

#include "cbase.h"
#include "recast_include.h"
#include "recast_builder.h"
#include "recast_geometry.h"
#include "recast_coords.h"
#include <math.h>

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

void RecastBuildParams::SetDefaults()
{
	cellSize				= 8.0f;
	cellHeight				= 4.0f;
	agentHeight				= 72.0f;
	agentRadius				= 18.0f;
	agentMaxClimb			= 18.0f;
	agentMaxSlope			= 45.0f;
	regionMinSize			= 8.0f;
	regionMergeSize			= 20.0f;
	edgeMaxLen				= 96.0f;
	edgeMaxError			= 1.3f;
	detailSampleDist		= 6.0f;
	detailSampleMaxError	= 1.0f;
	vertsPerPoly			= 6;
	tileSize				= 48;
	includeStaticProps		= 1;
	includeDisplacements	= 1;
	bmin[0] = bmin[1] = bmin[2] = 0.0f;
	bmax[0] = bmax[1] = bmax[2] = 0.0f;
}

//-----------------------------------------------------------------------------
// Recast log -> Source console
//-----------------------------------------------------------------------------
class CRecastBuildContext : public rcContext
{
public:
	CRecastBuildContext() : rcContext( true ) {}
protected:
	virtual void doLog( const rcLogCategory category, const char *msg, const int len )
	{
		if ( category == RC_LOG_ERROR )
			Warning( "[Recast] %.*s\n", len, msg );
		else if ( category == RC_LOG_WARNING )
			DevWarning( "[Recast] %.*s\n", len, msg );
	}
};

// RAII holder for the per-tile Recast intermediates.
struct CRecastTileScratch
{
	rcHeightfield			*solid;
	rcCompactHeightfield	*chf;
	rcContourSet			*cset;
	rcPolyMesh				*pmesh;
	rcPolyMeshDetail		*dmesh;

	CRecastTileScratch() : solid( 0 ), chf( 0 ), cset( 0 ), pmesh( 0 ), dmesh( 0 ) {}
	~CRecastTileScratch()
	{
		rcFreeHeightField( solid );
		rcFreeCompactHeightfield( chf );
		rcFreeContourSet( cset );
		rcFreePolyMesh( pmesh );
		rcFreePolyMeshDetail( dmesh );
	}
};

void RecastComputeMeshLimits( const RecastBuildParams &params, int *pTilesX, int *pTilesY, int *pMaxTiles, int *pMaxPolys )
{
	int gw = 0, gh = 0;
	rcCalcGridSize( params.bmin, params.bmax, params.cellSize, &gw, &gh );
	const int ts = params.tileSize > 0 ? params.tileSize : 48;
	const int tw = ( gw + ts - 1 ) / ts;
	const int th = ( gh + ts - 1 ) / ts;

	// 32-bit poly refs: salt needs >= 10 bits, leaving 22 for tile + poly.
	int tileBits = rcMin( (int)dtIlog2( dtNextPow2( (unsigned int)rcMax( 1, tw * th ) ) ), 14 );
	int polyBits = 22 - tileBits;

	if ( pTilesX ) *pTilesX = tw;
	if ( pTilesY ) *pTilesY = th;
	if ( pMaxTiles ) *pMaxTiles = 1 << tileBits;
	if ( pMaxPolys ) *pMaxPolys = 1 << polyBits;
}

//-----------------------------------------------------------------------------
// Builds one tile. Returns Detour tile data (dtAlloc'ed) or NULL if empty.
//-----------------------------------------------------------------------------
static unsigned char *RecastBuildTile( CRecastBuildContext &ctx, CRecastGeomCollector &geom, const RecastBuildParams &p,
	int tx, int ty, int *pDataSize, int *pInputTris, int *pPolys )
{
	*pDataSize = 0;

	const float tcs = p.tileSize * p.cellSize;

	rcConfig cfg;
	memset( &cfg, 0, sizeof( cfg ) );
	cfg.cs						= p.cellSize;
	cfg.ch						= p.cellHeight;
	cfg.walkableSlopeAngle		= p.agentMaxSlope;
	cfg.walkableHeight			= (int)ceilf( p.agentHeight / cfg.ch );
	cfg.walkableClimb			= (int)floorf( p.agentMaxClimb / cfg.ch );
	cfg.walkableRadius			= (int)ceilf( p.agentRadius / cfg.cs );
	cfg.maxEdgeLen				= (int)( p.edgeMaxLen / cfg.cs );
	cfg.maxSimplificationError	= p.edgeMaxError;
	cfg.minRegionArea			= (int)rcSqr( p.regionMinSize );
	cfg.mergeRegionArea			= (int)rcSqr( p.regionMergeSize );
	cfg.maxVertsPerPoly			= rcClamp( p.vertsPerPoly, 3, (int)DT_VERTS_PER_POLYGON );
	cfg.tileSize				= p.tileSize;
	cfg.borderSize				= cfg.walkableRadius + 3;
	cfg.width					= cfg.tileSize + cfg.borderSize * 2;
	cfg.height					= cfg.tileSize + cfg.borderSize * 2;
	cfg.detailSampleDist		= p.detailSampleDist < 0.9f ? 0.0f : cfg.cs * p.detailSampleDist;
	cfg.detailSampleMaxError	= cfg.ch * p.detailSampleMaxError;

	float tileBMin[3], tileBMax[3];
	tileBMin[0] = p.bmin[0] + tx * tcs;
	tileBMin[1] = p.bmin[1];
	tileBMin[2] = p.bmin[2] + ty * tcs;
	tileBMax[0] = p.bmin[0] + ( tx + 1 ) * tcs;
	tileBMax[1] = p.bmax[1];
	tileBMax[2] = p.bmin[2] + ( ty + 1 ) * tcs;

	rcVcopy( cfg.bmin, tileBMin );
	rcVcopy( cfg.bmax, tileBMax );
	cfg.bmin[0] -= cfg.borderSize * cfg.cs;
	cfg.bmin[2] -= cfg.borderSize * cfg.cs;
	cfg.bmax[0] += cfg.borderSize * cfg.cs;
	cfg.bmax[2] += cfg.borderSize * cfg.cs;

	// Gather geometry for this tile (+border) in Source space.
	Vector srcMins, srcMaxs;
	RecastBoundsFromRC( cfg.bmin, cfg.bmax, srcMins, srcMaxs );

	CUtlVector<float> verts;
	CUtlVector<int> tris;
	CUtlVector<unsigned char> areas;
	int nTris = geom.CollectAABB( srcMins, srcMaxs, verts, tris, areas );
	*pInputTris += nTris;
	if ( nTris <= 0 )
		return NULL;

	const int nVerts = verts.Count() / 3;

	CRecastTileScratch s;

	s.solid = rcAllocHeightfield();
	if ( !s.solid || !rcCreateHeightfield( &ctx, *s.solid, cfg.width, cfg.height, cfg.bmin, cfg.bmax, cfg.cs, cfg.ch ) )
		return NULL;

	rcClearUnwalkableTriangles( &ctx, cfg.walkableSlopeAngle, verts.Base(), nVerts, tris.Base(), nTris, areas.Base() );
	if ( !rcRasterizeTriangles( &ctx, verts.Base(), nVerts, tris.Base(), areas.Base(), nTris, *s.solid, cfg.walkableClimb ) )
		return NULL;

	rcFilterLowHangingWalkableObstacles( &ctx, cfg.walkableClimb, *s.solid );
	rcFilterLedgeSpans( &ctx, cfg.walkableHeight, cfg.walkableClimb, *s.solid );
	rcFilterWalkableLowHeightSpans( &ctx, cfg.walkableHeight, *s.solid );

	s.chf = rcAllocCompactHeightfield();
	if ( !s.chf || !rcBuildCompactHeightfield( &ctx, cfg.walkableHeight, cfg.walkableClimb, *s.solid, *s.chf ) )
		return NULL;

	rcFreeHeightField( s.solid );
	s.solid = NULL;

	if ( !rcErodeWalkableArea( &ctx, cfg.walkableRadius, *s.chf ) )
		return NULL;

	if ( !rcBuildDistanceField( &ctx, *s.chf ) )
		return NULL;
	if ( !rcBuildRegions( &ctx, *s.chf, cfg.borderSize, cfg.minRegionArea, cfg.mergeRegionArea ) )
		return NULL;

	s.cset = rcAllocContourSet();
	if ( !s.cset || !rcBuildContours( &ctx, *s.chf, cfg.maxSimplificationError, cfg.maxEdgeLen, *s.cset ) )
		return NULL;
	if ( s.cset->nconts == 0 )
		return NULL;

	s.pmesh = rcAllocPolyMesh();
	if ( !s.pmesh || !rcBuildPolyMesh( &ctx, *s.cset, cfg.maxVertsPerPoly, *s.pmesh ) )
		return NULL;

	s.dmesh = rcAllocPolyMeshDetail();
	if ( !s.dmesh || !rcBuildPolyMeshDetail( &ctx, *s.pmesh, *s.chf, cfg.detailSampleDist, cfg.detailSampleMaxError, *s.dmesh ) )
		return NULL;

	if ( s.pmesh->npolys <= 0 )
		return NULL;
	if ( s.pmesh->nverts >= 0xffff )
	{
		Warning( "[Recast] tile %d,%d has too many vertices (%d)\n", tx, ty, s.pmesh->nverts );
		return NULL;
	}

	for ( int i = 0; i < s.pmesh->npolys; ++i )
	{
		if ( s.pmesh->areas[i] == RC_WALKABLE_AREA )
		{
			s.pmesh->areas[i] = RECAST_AREA_GROUND;
			s.pmesh->flags[i] = RECAST_FLAG_WALK;
		}
	}

	dtNavMeshCreateParams params;
	memset( &params, 0, sizeof( params ) );
	params.verts			= s.pmesh->verts;
	params.vertCount		= s.pmesh->nverts;
	params.polys			= s.pmesh->polys;
	params.polyAreas		= s.pmesh->areas;
	params.polyFlags		= s.pmesh->flags;
	params.polyCount		= s.pmesh->npolys;
	params.nvp				= s.pmesh->nvp;
	params.detailMeshes		= s.dmesh->meshes;
	params.detailVerts		= s.dmesh->verts;
	params.detailVertsCount	= s.dmesh->nverts;
	params.detailTris		= s.dmesh->tris;
	params.detailTriCount	= s.dmesh->ntris;
	params.walkableHeight	= p.agentHeight;
	params.walkableRadius	= p.agentRadius;
	params.walkableClimb	= p.agentMaxClimb;
	params.tileX			= tx;
	params.tileY			= ty;
	params.tileLayer		= 0;
	rcVcopy( params.bmin, s.pmesh->bmin );
	rcVcopy( params.bmax, s.pmesh->bmax );
	params.cs				= cfg.cs;
	params.ch				= cfg.ch;
	params.buildBvTree		= true;

	unsigned char *pData = NULL;
	int dataSize = 0;
	if ( !dtCreateNavMeshData( &params, &pData, &dataSize ) )
		return NULL;

	*pPolys += s.pmesh->npolys;
	*pDataSize = dataSize;
	return pData;
}

bool RecastBuildTiled( const RecastBuildParams &paramsIn, dtNavMesh **ppNavMesh, RecastBuildStats_t *pStats, RecastBuildParams *pResolvedParams )
{
	if ( !ppNavMesh )
		return false;
	*ppNavMesh = NULL;

	RecastBuildParams p = paramsIn;
	if ( p.cellSize <= 0.0f || p.cellHeight <= 0.0f || p.tileSize <= 0 )
	{
		Warning( "[Recast] invalid build parameters\n" );
		return false;
	}

	if ( !p.HasBounds() )
	{
		Vector mins, maxs;
		CRecastGeomCollector::GetWorldBounds( mins, maxs );
		mins.z -= p.cellHeight * 4.0f;
		maxs.z += p.agentHeight;
		RecastBoundsToRC( mins, maxs, p.bmin, p.bmax );
	}

	if ( ( p.bmax[1] - p.bmin[1] ) / p.cellHeight >= (float)( ( 1 << RC_SPAN_HEIGHT_BITS ) - 1 ) )
		Warning( "[Recast] world is taller than the span height limit; upper geometry may be clipped\n" );

	int tw, th, maxTiles, maxPolys;
	RecastComputeMeshLimits( p, &tw, &th, &maxTiles, &maxPolys );

	dtNavMeshParams nmParams;
	memset( &nmParams, 0, sizeof( nmParams ) );
	rcVcopy( nmParams.orig, p.bmin );
	nmParams.tileWidth	= p.tileSize * p.cellSize;
	nmParams.tileHeight	= p.tileSize * p.cellSize;
	nmParams.maxTiles	= maxTiles;
	nmParams.maxPolys	= maxPolys;

	dtNavMesh *pMesh = dtAllocNavMesh();
	if ( !pMesh )
		return false;
	if ( dtStatusFailed( pMesh->init( &nmParams ) ) )
	{
		dtFreeNavMesh( pMesh );
		Warning( "[Recast] dtNavMesh::init failed\n" );
		return false;
	}

	const double flStart = Plat_FloatTime();

	CRecastBuildContext ctx;
	CRecastGeomCollector geom;
	geom.Init( p.includeStaticProps != 0, p.includeDisplacements != 0 );

	int nBuilt = 0, nInputTris = 0, nPolys = 0;
	for ( int y = 0; y < th; ++y )
	{
		for ( int x = 0; x < tw; ++x )
		{
			int dataSize = 0;
			unsigned char *pData = RecastBuildTile( ctx, geom, p, x, y, &dataSize, &nInputTris, &nPolys );
			if ( !pData )
				continue;

			if ( dtStatusFailed( pMesh->addTile( pData, dataSize, DT_TILE_FREE_DATA, 0, 0 ) ) )
			{
				dtFree( pData );
				continue;
			}
			++nBuilt;
		}
	}

	geom.Shutdown();

	if ( pStats )
	{
		pStats->tilesTotal	= tw * th;
		pStats->tilesBuilt	= nBuilt;
		pStats->polys		= nPolys;
		pStats->inputTris	= nInputTris;
		pStats->seconds		= (float)( Plat_FloatTime() - flStart );
	}

	if ( nBuilt == 0 )
	{
		dtFreeNavMesh( pMesh );
		return false;
	}

	if ( pResolvedParams )
		*pResolvedParams = p;

	*ppNavMesh = pMesh;
	return true;
}
