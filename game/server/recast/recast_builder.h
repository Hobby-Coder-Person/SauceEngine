//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Tiled Recast navmesh builder working on Source world geometry.
//
//=============================================================================//

#ifndef RECAST_BUILDER_H
#define RECAST_BUILDER_H
#ifdef _WIN32
#pragma once
#endif

class dtNavMesh;

// Plain-old-data so it can be written verbatim into the .rcnav file.
// All lengths are in Source units (inches); bounds are in Recast space.
struct RecastBuildParams
{
	float	cellSize;				// xz voxel size
	float	cellHeight;				// y voxel size
	float	agentHeight;
	float	agentRadius;
	float	agentMaxClimb;
	float	agentMaxSlope;			// degrees
	float	regionMinSize;			// voxels (sqrt of area)
	float	regionMergeSize;		// voxels (sqrt of area)
	float	edgeMaxLen;				// world units
	float	edgeMaxError;			// voxels
	float	detailSampleDist;		// cells
	float	detailSampleMaxError;	// cell heights
	int		vertsPerPoly;
	int		tileSize;				// voxels
	int		includeStaticProps;
	int		includeDisplacements;
	float	bmin[3];				// Recast-space bounds (0 = use world bounds)
	float	bmax[3];

	void SetDefaults();
	bool HasBounds() const { return bmax[0] > bmin[0] && bmax[1] > bmin[1] && bmax[2] > bmin[2]; }
};

struct RecastBuildStats_t
{
	int		tilesTotal;
	int		tilesBuilt;
	int		polys;
	int		inputTris;
	float	seconds;
};

// Builds a complete tiled navmesh. On success *ppNavMesh receives a new
// mesh that must be released with dtFreeNavMesh(). params.bmin/bmax are
// filled from the world when not set.
bool RecastBuildTiled( const RecastBuildParams &params, dtNavMesh **ppNavMesh, RecastBuildStats_t *pStats = 0, RecastBuildParams *pResolvedParams = 0 );

// Initialises dtNavMeshParams-compatible values for a grid (shared by load/build).
void RecastComputeMeshLimits( const RecastBuildParams &params, int *pTilesX, int *pTilesY, int *pMaxTiles, int *pMaxPolys );

#endif // RECAST_BUILDER_H
