//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Per-level Recast/Detour navigation mesh (g_RecastNav).
//          Loads maps/<map>.rcnav, optionally auto-builds, and exposes
//          path queries for the AI.
//
//=============================================================================//

#ifndef RECAST_NAVMESH_H
#define RECAST_NAVMESH_H
#ifdef _WIN32
#pragma once
#endif

#include "igamesystem.h"
#include "utlvector.h"
#include "mathlib/vector.h"
#include "recast_builder.h"

class dtNavMesh;
class dtNavMeshQuery;
class dtQueryFilter;

#define RECAST_NAV_MAGIC	( ('R' << 24) | ('C' << 16) | ('N' << 8) | 'V' )
#define RECAST_NAV_VERSION	2	// 2: map identity includes BSP size + world bounds

class CRecastNavMesh : public CAutoGameSystemPerFrame
{
public:
	CRecastNavMesh();
	virtual ~CRecastNavMesh();

	// IGameSystem
	virtual char const *Name() { return "CRecastNavMesh"; }
	virtual void LevelInitPostEntity();
	virtual void LevelShutdownPostEntity();
	virtual void Shutdown();
	virtual void FrameUpdatePostEntityThink();

	// Lifetime
	bool	IsLoaded() const { return m_pNavMesh != NULL && m_pQuery != NULL; }
	bool	Build();
	bool	Save( const char *pszFile = NULL ) const;
	bool	Load( const char *pszFile = NULL, bool bIgnoreMapCRC = false );
	void	Clear();

	// Queries (Source space). All return false when no mesh is loaded.
	// FindPath fills out with the straight path including start and end
	// points. *pbPartial is set when the goal was unreachable and the path
	// ends at the closest reachable point.
	bool	FindPath( const Vector &vStart, const Vector &vEnd, CUtlVector<Vector> &out, bool *pbPartial = NULL ) const;
	bool	FindNearestPoint( const Vector &vPos, Vector *pOut, float flSearchRadius = 64.0f ) const;
	// Returns true if the navmesh surface is obstructed between start and
	// end; *pHit receives the hit position (or end when unobstructed).
	bool	Raycast( const Vector &vStart, const Vector &vEnd, Vector *pHit = NULL ) const;
	bool	RandomPoint( Vector *pOut ) const;
	bool	RandomPointAround( const Vector &vCenter, float flRadius, Vector *pOut ) const;	// connected to the polygon nearest vCenter

	const dtNavMesh			*GetNavMesh() const { return m_pNavMesh; }
	const RecastBuildParams	&GetBuildParams() const { return m_Params; }

	void	DebugDraw( const Vector &vCenter, float flRadius, int nMode, float flDuration ) const;
	void	GetDefaultFileName( char *pszOut, int nOutLen ) const;
	// Maps a user-supplied name to "maps/<name>.rcnav"; rejects "..",
	// absolute paths and drive letters. NULL/empty -> current map.
	bool	ResolveFileName( const char *pszFile, char *pszOut, int nOutLen ) const;

	static unsigned int ComputeMapCRC();

private:
	bool	InitQuery();

	dtNavMesh			*m_pNavMesh;
	dtNavMeshQuery		*m_pQuery;
	dtQueryFilter		*m_pFilter;
	RecastBuildParams	m_Params;
	unsigned int		m_nMapCRC;
	float				m_flNextDebugDraw;
};

extern CRecastNavMesh g_RecastNav;

#endif // RECAST_NAVMESH_H
