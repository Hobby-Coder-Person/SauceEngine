//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Collects world collision geometry for the Recast builder.
//
//=============================================================================//

#include "cbase.h"
#include "recast_include.h"
#include "recast_geometry.h"
#include "recast_coords.h"
#include "world.h"
#include "engine/IEngineTrace.h"
#include "engine/IStaticPropMgr.h"
#include "engine/ICollideable.h"
#include "engine/ivmodelinfo.h"
#include "vphysics_interface.h"
#include "vcollide.h"
#include "physics_shared.h"
#include "mathlib/polyhedron.h"
#include "mathlib/vector4d.h"
#include "collisionutils.h"
#include "worldsize.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

#define RECAST_BRUSH_MASK	(CONTENTS_SOLID|CONTENTS_MOVEABLE|CONTENTS_WINDOW|CONTENTS_MONSTERCLIP|CONTENTS_GRATE)
#define RECAST_BRUSH_SKIP	(CONTENTS_WATER|CONTENTS_SLIME)
#define RECAST_DISP_QUERY_PAD	512.0f	// > longest displacement triangle edge

//-----------------------------------------------------------------------------
// Appends one Source-space triangle, oriented so that its geometric normal
// agrees with vecWantNormal (when non-zero). Walkable (upward) faces end up
// counter-clockwise seen from +Y in Recast space.
//-----------------------------------------------------------------------------
static bool RecastAddTriangle( const Vector &a, const Vector &b, const Vector &c, const Vector *pWantNormal,
	CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas )
{
	Vector n = CrossProduct( b - a, c - a );
	if ( n.LengthSqr() < 1e-6f )
		return false;	// degenerate

	bool bSwap = false;
	if ( pWantNormal && DotProduct( n, *pWantNormal ) < 0.0f )
		bSwap = true;

	const Vector &v1 = bSwap ? c : b;
	const Vector &v2 = bSwap ? b : c;

	int base = verts.Count() / 3;
	int idx = verts.AddMultipleToTail( 9 );
	float *p = verts.Base() + idx;
	RecastToRC( a, p );
	RecastToRC( v1, p + 3 );
	RecastToRC( v2, p + 6 );

	tris.AddToTail( base );
	tris.AddToTail( base + 1 );
	tris.AddToTail( base + 2 );
	areas.AddToTail( (unsigned char)RC_WALKABLE_AREA );
	return true;
}

CRecastGeomCollector::CRecastGeomCollector()
{
	m_bStaticProps = true;
	m_bDisplacements = true;
}

CRecastGeomCollector::~CRecastGeomCollector()
{
	Shutdown();
}

void CRecastGeomCollector::Init( bool bStaticProps, bool bDisplacements )
{
	Shutdown();
	m_bStaticProps = bStaticProps;
	m_bDisplacements = bDisplacements;
	if ( m_bStaticProps )
		CacheStaticProps();
}

void CRecastGeomCollector::Shutdown()
{
	m_PropMeshes.Purge();
	m_PropVerts.Purge();
}

void CRecastGeomCollector::GetWorldBounds( Vector &mins, Vector &maxs )
{
	CWorld *pWorld = GetWorldEntity();
	if ( pWorld )
	{
		pWorld->GetWorldBounds( mins, maxs );
	}
	else
	{
		mins.Init( -MAX_COORD_INTEGER, -MAX_COORD_INTEGER, -MAX_COORD_INTEGER );
		maxs.Init( MAX_COORD_INTEGER, MAX_COORD_INTEGER, MAX_COORD_INTEGER );
	}
}

int CRecastGeomCollector::CollectAABB( const Vector &mins, const Vector &maxs,
	CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas )
{
	int n = CollectBrushes( mins, maxs, verts, tris, areas );
	if ( m_bDisplacements )
		n += CollectDisplacements( mins, maxs, verts, tris, areas );
	if ( m_bStaticProps )
		n += CollectStaticProps( mins, maxs, verts, tris, areas );
	return n;
}

//-----------------------------------------------------------------------------
// Brushes: rebuild each convex brush from its (outward facing) planes.
//-----------------------------------------------------------------------------
int CRecastGeomCollector::CollectBrushes( const Vector &mins, const Vector &maxs,
	CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas )
{
	if ( !enginetrace )
		return 0;

	CUtlVector<int> brushes;
	enginetrace->GetBrushesInAABB( mins, maxs, &brushes, RECAST_BRUSH_MASK );

	int nAdded = 0;
	CUtlVector<Vector4D> planes;
	for ( int i = 0; i < brushes.Count(); ++i )
	{
		int contents = 0;
		if ( !enginetrace->GetBrushInfo( brushes[i], &planes, &contents ) )
			continue;
		if ( !( contents & RECAST_BRUSH_MASK ) || ( contents & RECAST_BRUSH_SKIP ) )
			continue;
		if ( planes.Count() < 4 )
			continue;

		CPolyhedron *pPoly = GeneratePolyhedronFromPlanes( (const float *)planes.Base(), planes.Count(), 0.01f, false );
		if ( !pPoly )
			continue;

		for ( int p = 0; p < pPoly->iPolygonCount; ++p )
		{
			const Polyhedron_IndexedPolygon_t &poly = pPoly->pPolygons[p];
			if ( poly.iIndexCount < 3 )
				continue;

			// Gather the polygon's vertex loop
			Vector loop[64];
			int nLoop = 0;
			for ( int k = 0; k < poly.iIndexCount && nLoop < ARRAYSIZE( loop ); ++k )
			{
				const Polyhedron_IndexedLineReference_t &ref = pPoly->pIndices[poly.iFirstIndex + k];
				const Polyhedron_IndexedLine_t &line = pPoly->pLines[ref.iLineIndex];
				loop[nLoop++] = pPoly->pVertices[line.iPointIndices[ref.iEndPointIndex]];
			}

			for ( int k = 1; k + 1 < nLoop; ++k )
			{
				if ( RecastAddTriangle( loop[0], loop[k], loop[k + 1], &poly.polyNormal, verts, tris, areas ) )
					++nAdded;
			}
		}

		pPoly->Release();
	}
	return nAdded;
}

//-----------------------------------------------------------------------------
// Displacements: one collide per query (engine caps it at 65535 triangles,
// which is why the builder queries per tile).
//-----------------------------------------------------------------------------
int CRecastGeomCollector::CollectDisplacements( const Vector &mins, const Vector &maxs,
	CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas )
{
	if ( !enginetrace || !physcollision )
		return 0;

	// The engine keeps a displacement triangle only when one of its
	// vertices is inside the box, so widen the query by more than the
	// longest displacement triangle edge (Recast clips to the tile anyway).
	const Vector vPad( RECAST_DISP_QUERY_PAD, RECAST_DISP_QUERY_PAD, 0.0f );
	CPhysCollide *pCollide = enginetrace->GetCollidableFromDisplacementsInAABB( mins - vPad, maxs + vPad );
	if ( !pCollide )
	{
		// NULL means either no displacements here or the 65535 triangle cap was hit
		// (developer 2 only: empty tiles are common).
		DevWarning( 2, "[Recast] no displacement collide for (%.0f %.0f %.0f)-(%.0f %.0f %.0f) (none present, or over the 65535 triangle cap)\n",
			mins.x, mins.y, mins.z, maxs.x, maxs.y, maxs.z );
		return 0;
	}

	int nAdded = 0;
	Vector *pVerts = NULL;
	int nVerts = physcollision->CreateDebugMesh( pCollide, &pVerts );
	const Vector up( 0, 0, 1 );
	for ( int i = 0; i + 2 < nVerts; i += 3 )
	{
		// Displacements are one-sided terrain: face them upward.
		if ( RecastAddTriangle( pVerts[i], pVerts[i + 1], pVerts[i + 2], &up, verts, tris, areas ) )
			++nAdded;
	}
	physcollision->DestroyDebugMesh( nVerts, pVerts );
	physcollision->DestroyCollide( pCollide );
	return nAdded;
}

//-----------------------------------------------------------------------------
// Static props: cached once per build in world space.
//-----------------------------------------------------------------------------
void CRecastGeomCollector::CacheStaticProps()
{
	if ( !staticpropmgr || !modelinfo || !physcollision )
		return;

	CUtlVector<ICollideable *> props;
	staticpropmgr->GetAllStaticProps( &props );

	for ( int i = 0; i < props.Count(); ++i )
	{
		ICollideable *pProp = props[i];
		if ( !pProp )
			continue;

		SolidType_t solid = pProp->GetSolid();
		if ( solid == SOLID_NONE )
			continue;

		const matrix3x4_t &xform = pProp->CollisionToWorldTransform();

		PropMesh_t mesh;
		mesh.firstVert = m_PropVerts.Count();
		mesh.numVerts = 0;
		mesh.mins.Init( FLT_MAX, FLT_MAX, FLT_MAX );
		mesh.maxs.Init( -FLT_MAX, -FLT_MAX, -FLT_MAX );

		vcollide_t *pVCollide = NULL;
		const model_t *pModel = pProp->GetCollisionModel();
		if ( solid == SOLID_VPHYSICS && pModel )
			pVCollide = modelinfo->GetVCollide( pModel );

		if ( pVCollide && pVCollide->solidCount > 0 )
		{
			for ( int s = 0; s < pVCollide->solidCount; ++s )
			{
				// A solid can be a compound of several convex pieces (stairs,
				// arches...). Orient each triangle away from the centroid of
				// its own convex piece, which is exact for convex hulls.
				ICollisionQuery *pQuery = physcollision->CreateQueryModel( pVCollide->solids[s] );
				if ( !pQuery )
					continue;

				for ( int cvx = 0; cvx < pQuery->ConvexCount(); ++cvx )
				{
					const int nTris = pQuery->TriangleCount( cvx );
					if ( nTris <= 0 )
						continue;

					Vector center( 0, 0, 0 );
					for ( int t = 0; t < nTris; ++t )
					{
						Vector tv[3];
						pQuery->GetTriangleVerts( cvx, t, tv );
						center += tv[0] + tv[1] + tv[2];
					}
					center /= (float)( nTris * 3 );

					for ( int t = 0; t < nTris; ++t )
					{
						Vector tv[3];
						pQuery->GetTriangleVerts( cvx, t, tv );
						Vector a = tv[0], b = tv[1], c = tv[2];
						Vector n = CrossProduct( b - a, c - a );
						if ( DotProduct( n, ( a + b + c ) * ( 1.0f / 3.0f ) - center ) < 0.0f )
							V_swap( b, c );

						Vector w[3];
						VectorTransform( a, xform, w[0] );
						VectorTransform( b, xform, w[1] );
						VectorTransform( c, xform, w[2] );
						for ( int k = 0; k < 3; ++k )
						{
							m_PropVerts.AddToTail( w[k] );
							VectorMin( mesh.mins, w[k], mesh.mins );
							VectorMax( mesh.maxs, w[k], mesh.maxs );
						}
						mesh.numVerts += 3;
					}
				}
				physcollision->DestroyQueryModel( pQuery );
			}
		}
		else if ( solid == SOLID_BBOX || solid == SOLID_OBB || solid == SOLID_OBB_YAW || solid == SOLID_VPHYSICS )
		{
			// Box fallback from the collision OBB.
			const Vector &bmin = pProp->OBBMins();
			const Vector &bmax = pProp->OBBMaxs();
			Vector c[8];
			for ( int k = 0; k < 8; ++k )
			{
				Vector local( ( k & 1 ) ? bmax.x : bmin.x, ( k & 2 ) ? bmax.y : bmin.y, ( k & 4 ) ? bmax.z : bmin.z );
				VectorTransform( local, xform, c[k] );
			}
			// 6 faces as quads (outward when viewed from outside, oriented again at collect time)
			static const int faces[6][4] = { {0,2,3,1}, {4,5,7,6}, {0,1,5,4}, {2,6,7,3}, {0,4,6,2}, {1,3,7,5} };
			for ( int f = 0; f < 6; ++f )
			{
				const int *q = faces[f];
				int tri[2][3] = { { q[0], q[1], q[2] }, { q[0], q[2], q[3] } };
				for ( int t = 0; t < 2; ++t )
				{
					for ( int k = 0; k < 3; ++k )
					{
						m_PropVerts.AddToTail( c[tri[t][k]] );
						VectorMin( mesh.mins, c[tri[t][k]], mesh.mins );
						VectorMax( mesh.maxs, c[tri[t][k]], mesh.maxs );
					}
					mesh.numVerts += 3;
				}
			}
			// Box faces: re-orient away from the box center
			Vector center = ( mesh.mins + mesh.maxs ) * 0.5f;
			for ( int v = mesh.firstVert; v < mesh.firstVert + mesh.numVerts; v += 3 )
			{
				Vector &a = m_PropVerts[v], &b = m_PropVerts[v + 1], &cc = m_PropVerts[v + 2];
				Vector n = CrossProduct( b - a, cc - a );
				if ( DotProduct( n, ( a + b + cc ) * ( 1.0f / 3.0f ) - center ) < 0.0f )
					V_swap( b, cc );
			}
		}

		if ( mesh.numVerts > 0 )
			m_PropMeshes.AddToTail( mesh );
	}
}

int CRecastGeomCollector::CollectStaticProps( const Vector &mins, const Vector &maxs,
	CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas )
{
	int nAdded = 0;
	for ( int i = 0; i < m_PropMeshes.Count(); ++i )
	{
		const PropMesh_t &mesh = m_PropMeshes[i];
		if ( !IsBoxIntersectingBox( mins, maxs, mesh.mins, mesh.maxs ) )
			continue;

		for ( int v = mesh.firstVert; v < mesh.firstVert + mesh.numVerts; v += 3 )
		{
			// Already oriented outward: no wanted normal needed.
			if ( RecastAddTriangle( m_PropVerts[v], m_PropVerts[v + 1], m_PropVerts[v + 2], NULL, verts, tris, areas ) )
				++nAdded;
		}
	}
	return nAdded;
}
