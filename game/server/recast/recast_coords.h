//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Coordinate conversion between Source (Z-up, inches) and
//          Recast (Y-up). Units are kept in inches.
//          ToRC(v)   = ( v.x, v.z, -v.y )
//          FromRC(r) = Vector( r[0], -r[2], r[1] )
//          The mapping is a proper rotation (det = +1), so triangle windings
//          and cross products are preserved.
//
//=============================================================================//

#ifndef RECAST_COORDS_H
#define RECAST_COORDS_H
#ifdef _WIN32
#pragma once
#endif

#include "mathlib/vector.h"

inline void RecastToRC( const Vector &v, float *out )
{
	out[0] = v.x;
	out[1] = v.z;
	out[2] = -v.y;
}

inline void RecastToRC( float x, float y, float z, float *out )
{
	out[0] = x;
	out[1] = z;
	out[2] = -y;
}

inline Vector RecastFromRC( const float *r )
{
	return Vector( r[0], -r[2], r[1] );
}

// Converts a Source-space AABB to a Recast-space AABB (handles the Y flip).
inline void RecastBoundsToRC( const Vector &mins, const Vector &maxs, float *bmin, float *bmax )
{
	bmin[0] = mins.x; bmin[1] = mins.z; bmin[2] = -maxs.y;
	bmax[0] = maxs.x; bmax[1] = maxs.z; bmax[2] = -mins.y;
}

inline void RecastBoundsFromRC( const float *bmin, const float *bmax, Vector &mins, Vector &maxs )
{
	mins.Init( bmin[0], -bmax[2], bmin[1] );
	maxs.Init( bmax[0], -bmin[2], bmax[1] );
}

#endif // RECAST_COORDS_H
