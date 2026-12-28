//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Collects world collision geometry (brushes, displacements and
//          static props) inside an AABB as a Recast-space triangle soup.
//
//=============================================================================//

#ifndef RECAST_GEOMETRY_H
#define RECAST_GEOMETRY_H
#ifdef _WIN32
#pragma once
#endif

#include "utlvector.h"
#include "mathlib/vector.h"

class CRecastGeomCollector
{
public:
	CRecastGeomCollector();
	~CRecastGeomCollector();

	// Caches static prop collision meshes (in world space). Call once
	// before a series of CollectAABB() calls.
	void Init( bool bStaticProps = true, bool bDisplacements = true );
	void Shutdown();

	// Appends all solid geometry touching [mins,maxs] (Source space).
	// verts are Recast-space xyz floats, tris index into verts (3 per tri),
	// areas has one entry per triangle (RC_WALKABLE_AREA, steep faces are
	// cleared later by the builder). Returns number of triangles added.
	int CollectAABB( const Vector &mins, const Vector &maxs,
		CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas );

	// World bounds of all cached geometry sources (brush world model).
	static void GetWorldBounds( Vector &mins, Vector &maxs );

private:
	int CollectBrushes( const Vector &mins, const Vector &maxs, CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas );
	int CollectDisplacements( const Vector &mins, const Vector &maxs, CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas );
	int CollectStaticProps( const Vector &mins, const Vector &maxs, CUtlVector<float> &verts, CUtlVector<int> &tris, CUtlVector<unsigned char> &areas );

	void CacheStaticProps();

	struct PropMesh_t
	{
		Vector	mins;
		Vector	maxs;
		int		firstVert;	// into m_PropVerts, 3 verts per triangle, already oriented
		int		numVerts;
	};

	CUtlVector<PropMesh_t>	m_PropMeshes;
	CUtlVector<Vector>		m_PropVerts;
	bool					m_bStaticProps;
	bool					m_bDisplacements;
};

#endif // RECAST_GEOMETRY_H
