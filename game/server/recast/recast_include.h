//========= [SEC-RECAST] Recast/Detour integration ===========================//
//
// Purpose: Safe inclusion of the Recast/Detour headers inside Source code.
//          Source defines min/max as macros (and memdbgon may redefine
//          allocation functions), which breaks the Recast templates. Include
//          this AFTER cbase.h and BEFORE tier0/memdbgon.h.
//
//=============================================================================//

#ifndef RECAST_INCLUDE_H
#define RECAST_INCLUDE_H
#ifdef _WIN32
#pragma once
#endif

#pragma push_macro("min")
#pragma push_macro("max")
#undef min
#undef max

#include "Recast.h"
#include "DetourAlloc.h"
#include "DetourStatus.h"
#include "DetourCommon.h"
#include "DetourNavMesh.h"
#include "DetourNavMeshBuilder.h"
#include "DetourNavMeshQuery.h"

#pragma pop_macro("max")
#pragma pop_macro("min")

// Poly area / flag conventions used by the Source integration.
enum RecastPolyAreas_t
{
	RECAST_AREA_GROUND = 63,	// == RC_WALKABLE_AREA
};

enum RecastPolyFlags_t
{
	RECAST_FLAG_WALK		= 0x01,
	RECAST_FLAG_DISABLED	= 0x10,
	RECAST_FLAG_ALL			= 0xffff,
};

#endif // RECAST_INCLUDE_H
