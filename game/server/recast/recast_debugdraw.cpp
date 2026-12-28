//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Debug overlay drawing of the Recast navmesh (recast_debug).
//
//=============================================================================//

#include "cbase.h"
#include "recast_include.h"
#include "recast_navmesh.h"
#include "recast_coords.h"
#include "ndebugoverlay.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

// Overlay messages are not free: cap what one refresh may emit.
#define RECAST_DEBUG_MAX_TRIS	1500
#define RECAST_DEBUG_MAX_LINES	3000

static inline const float *RecastDetailVert( const dtMeshTile *pTile, const dtPoly *pPoly, const dtPolyDetail *pDetail, unsigned char idx )
{
	if ( idx < pPoly->vertCount )
		return &pTile->verts[pPoly->verts[idx] * 3];
	return &pTile->detailVerts[( pDetail->vertBase + idx - pPoly->vertCount ) * 3];
}

void CRecastNavMesh::DebugDraw( const Vector &vCenter, float flRadius, int nMode, float flDuration ) const
{
	if ( !m_pNavMesh )
		return;

	const dtNavMesh *pMesh = m_pNavMesh;

	// Query box in Recast space
	Vector vMins = vCenter - Vector( flRadius, flRadius, flRadius );
	Vector vMaxs = vCenter + Vector( flRadius, flRadius, flRadius );
	float qmin[3], qmax[3];
	RecastBoundsToRC( vMins, vMaxs, qmin, qmax );

	const Vector lift( 0, 0, 2 );
	int nTris = 0, nLines = 0;

	for ( int t = 0; t < pMesh->getMaxTiles(); ++t )
	{
		const dtMeshTile *pTile = pMesh->getTile( t );
		if ( !pTile || !pTile->header )
			continue;
		if ( !dtOverlapBounds( qmin, qmax, pTile->header->bmin, pTile->header->bmax ) )
			continue;

		for ( int i = 0; i < pTile->header->polyCount; ++i )
		{
			const dtPoly *pPoly = &pTile->polys[i];
			if ( pPoly->getType() == DT_POLYTYPE_OFFMESH_CONNECTION )
				continue;

			// Cull polys whose first vertex is outside the radius
			Vector v0 = RecastFromRC( &pTile->verts[pPoly->verts[0] * 3] );
			if ( ( v0 - vCenter ).LengthSqr() > flRadius * flRadius )
				continue;

			bool bDisabled = ( pPoly->flags & RECAST_FLAG_DISABLED ) != 0;

			if ( nMode >= 2 && nTris < RECAST_DEBUG_MAX_TRIS )
			{
				const dtPolyDetail *pDetail = &pTile->detailMeshes[i];
				for ( int j = 0; j < pDetail->triCount && nTris < RECAST_DEBUG_MAX_TRIS; ++j )
				{
					const unsigned char *tri = &pTile->detailTris[( pDetail->triBase + j ) * 4];
					Vector a = RecastFromRC( RecastDetailVert( pTile, pPoly, pDetail, tri[0] ) ) + lift;
					Vector b = RecastFromRC( RecastDetailVert( pTile, pPoly, pDetail, tri[1] ) ) + lift;
					Vector c = RecastFromRC( RecastDetailVert( pTile, pPoly, pDetail, tri[2] ) ) + lift;
					// Recast CCW from +Y == CCW from +Z in Source; overlay
					// triangles are one-sided, so draw both windings.
					NDebugOverlay::Triangle( a, b, c, bDisabled ? 255 : 0, bDisabled ? 0 : 160, 255, 48, false, flDuration );
					NDebugOverlay::Triangle( a, c, b, bDisabled ? 255 : 0, bDisabled ? 0 : 160, 255, 48, false, flDuration );
					++nTris;
				}
			}

			if ( nLines < RECAST_DEBUG_MAX_LINES )
			{
				for ( int j = 0; j < pPoly->vertCount && nLines < RECAST_DEBUG_MAX_LINES; ++j )
				{
					const float *pa = &pTile->verts[pPoly->verts[j] * 3];
					const float *pb = &pTile->verts[pPoly->verts[( j + 1 ) % pPoly->vertCount] * 3];
					// Boundary edges (no neighbour) in red, internal edges in cyan.
					bool bBoundary = pPoly->neis[j] == 0;
					NDebugOverlay::Line( RecastFromRC( pa ) + lift, RecastFromRC( pb ) + lift,
						bBoundary ? 255 : 0, bBoundary ? 64 : 200, bBoundary ? 64 : 255, false, flDuration );
					++nLines;
				}
			}
		}
	}
}
