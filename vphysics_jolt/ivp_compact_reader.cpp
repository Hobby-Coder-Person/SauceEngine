//=============================================================================
// vphysics_jolt - IVP compact surface reader / writer.
//
//   * JoltCreateCollideFromBuffer: VPHY (+IVPS compact surface) or legacy raw
//     IVPS bytes -> CPhysCollide with one convex hull per terminal ledge.
//   * JoltGetCollideSerializeSize / JoltSerializeCollide: CollideSize /
//     CollideWrite. Loaded models return their original bytes unchanged;
//     runtime built models get a freshly generated, IVP loadable surface
//     (self contained ledges, median-split ledge tree, IVP style mass center,
//     rotation inertia, radius and deviation values).
//
// Layout notes are in ivp_compact_reader.h.
//=============================================================================

#include "jolt_internal.h"
#include "ivp_compact_reader.h"

namespace
{
	// Mutex for lazily filling CPhysCollide::m_serialized from CollideSize.
	std::mutex	s_SerializeCacheMutex;

	template <typename T>
	inline bool ReadAt( const char *pBase, int size, int offset, T &out )
	{
		if ( offset < 0 || offset > size - (int)sizeof( T ) )
			return false;
		memcpy( &out, pBase + offset, sizeof( T ) );
		return true;
	}

	template <typename T>
	inline void AppendBytes( CUtlVector<char> &out, const T &value )
	{
		int base = out.AddMultipleToTail( (int)sizeof( T ) );
		memcpy( out.Base() + base, &value, sizeof( T ) );
	}

	// Parses one terminal ledge into a convex (owned by pCollide).
	bool ReadLedge( const char *pSurface, int size, int ledgeOffset, CPhysCollide *pCollide, std::vector<int> &remap )
	{
		ivpcompactledge_t ledge;
		if ( !ReadAt( pSurface, size, ledgeOffset, ledge ) )
			return false;

		const int triCount = ledge.n_triangles;
		if ( triCount <= 0 )
			return true;	// empty ledge, ignore
		if ( triCount > 8192 )
			return false;

		const int triOffset = ledgeOffset + (int)sizeof( ivpcompactledge_t );
		if ( triOffset + triCount * (int)sizeof( ivpcompacttriangle_t ) > size )
			return false;
		const int pointOffset = ledgeOffset + ledge.c_point_offset;

		CPhysConvex *pConvex = new CPhysConvex;
		pConvex->m_gameData = (unsigned int)ledge.client_data;
		pConvex->m_bOwnedByCollide = true;
		pConvex->m_triangles.EnsureCapacity( triCount * 3 );
		pConvex->m_triangleMaterials.EnsureCapacity( triCount );

		// remap: IVP point index -> index in m_verts (-1 = not yet used)
		CUtlVector<int> used;
		for ( int t = 0; t < triCount; ++t )
		{
			ivpcompacttriangle_t tri;
			memcpy( &tri, pSurface + triOffset + t * (int)sizeof( tri ), sizeof( tri ) );
			for ( int k = 0; k < 3; ++k )
			{
				const int ivpIndex = ivpcompacttriangle_t::EdgeStartPoint( tri.edges[k] );
				if ( ivpIndex >= (int)remap.size() )
					remap.resize( ivpIndex + 1, -1 );
				if ( remap[ivpIndex] < 0 )
				{
					ivpcompactpolypoint_t pt;
					if ( !ReadAt( pSurface, size, pointOffset + ivpIndex * (int)sizeof( pt ), pt ) )
					{
						for ( int i = 0; i < used.Count(); ++i )
							remap[used[i]] = -1;
						delete pConvex;
						return false;
					}
					remap[ivpIndex] = pConvex->m_verts.AddToTail( IVPToSourcePosition( pt.k ) );
					used.AddToTail( ivpIndex );
				}
				pConvex->m_triangles.AddToTail( (unsigned short)remap[ivpIndex] );
			}
			pConvex->m_triangleMaterials.AddToTail( (unsigned char)tri.GetMaterialIndex() );
		}

		// reset the remap entries for the next ledge (points can be shared)
		for ( int i = 0; i < used.Count(); ++i )
			remap[used[i]] = -1;

		pCollide->m_convexes.AddToTail( pConvex );
		return true;
	}
}

//-----------------------------------------------------------------------------
// Reader
//-----------------------------------------------------------------------------
bool IVPReadCompactSurface( const char *pSurface, int size, CPhysCollide *pCollide )
{
	ivpcompactsurface_t surf;
	if ( !pSurface || !ReadAt( pSurface, size, 0, surf ) )
		return false;

	const int byteSize = surf.GetByteSize();
	if ( byteSize > (int)sizeof( surf ) && byteSize < size )
		size = byteSize;	// trust the surface's own size when it is smaller

	pCollide->m_massCenter = IVPToSourcePosition( surf.mass_center );
	JPH::Vec3 inertia = IVPToJoltInertia( surf.rotation_inertia );
	pCollide->m_rotationInertia.Init( inertia.GetX(), inertia.GetY(), inertia.GetZ() );

	// Walk the ledge tree: left son is node+1, right son node+offset_right_node.
	// Same order as IVP_Compact_Ledge_Solver::get_all_ledges (left first).
	CUtlVector<int> stack;
	stack.AddToTail( surf.offset_ledgetree_root );
	std::vector<int> remap;
	const int maxNodes = size / (int)sizeof( ivpcompactledgenode_t ) + 1;
	int visited = 0;

	while ( stack.Count() )
	{
		const int nodeOffset = stack.Tail();
		stack.RemoveMultipleFromTail( 1 );

		if ( ++visited > maxNodes )
			return false;	// cycle / corrupt tree

		ivpcompactledgenode_t node;
		if ( !ReadAt( pSurface, size, nodeOffset, node ) )
			return false;

		if ( node.offset_right_node == 0 )
		{
			if ( !ReadLedge( pSurface, size, nodeOffset + node.offset_compact_ledge, pCollide, remap ) )
				return false;
		}
		else
		{
			// push right first so that left is processed first
			stack.AddToTail( nodeOffset + node.offset_right_node );
			stack.AddToTail( nodeOffset + (int)sizeof( ivpcompactledgenode_t ) );
		}
	}

	return pCollide->m_convexes.Count() > 0;
}

//-----------------------------------------------------------------------------
// Unserialize (VPHY header or legacy raw compact surface)
//-----------------------------------------------------------------------------
CPhysCollide *JoltCreateCollideFromBuffer( const char *pBuffer, unsigned int sizeIn, int index, bool swap )
{
	JoltEnsureInitialized();

	const int size = (int)sizeIn;
	if ( !pBuffer || size < (int)sizeof( int32 ) )
		return nullptr;

	if ( swap )
	{
		// Only console (big endian) tooling swaps; the IVP bit packed ledges
		// would need a full structural byte swap that is not implemented.
		Warning( "vphysics_jolt: byte swapped collision models are not supported\n" );
		return nullptr;
	}

	int32 id;
	memcpy( &id, pBuffer, sizeof( id ) );

	CUtlVector<char> bytes;
	Vector orthoAreas( 1, 1, 1 );

	if ( id == JOLT_VPHYSICS_COLLISION_ID )
	{
		joltcompactsurfaceheader_t hdr;
		if ( !ReadAt( pBuffer, size, 0, hdr ) )
			return nullptr;
		Assert( hdr.version == JOLT_VPHYSICS_COLLISION_VERSION );

		switch ( hdr.modelType )
		{
		case JOLT_COLLIDE_POLY:
			break;
		case JOLT_COLLIDE_MOPP:
			DevMsg( 2, "Null physics model\n" );
			return nullptr;
		default:
			Assert( 0 );
			return nullptr;
		}

		int surfaceSize = hdr.surfaceSize;
		if ( surfaceSize <= 0 || surfaceSize > size - (int)sizeof( hdr ) )
			surfaceSize = size - (int)sizeof( hdr );
		if ( surfaceSize < (int)sizeof( ivpcompactsurface_t ) )
			return nullptr;

		orthoAreas.Init( hdr.dragAxisAreas[0], hdr.dragAxisAreas[1], hdr.dragAxisAreas[2] );
		hdr.surfaceSize = surfaceSize;
		bytes.SetCount( (int)sizeof( hdr ) + surfaceSize );
		memcpy( bytes.Base(), &hdr, sizeof( hdr ) );
		memcpy( bytes.Base() + sizeof( hdr ), pBuffer + sizeof( hdr ), surfaceSize );
	}
	else
	{
		ivpcompactsurface_t surf;
		if ( !ReadAt( pBuffer, size, 0, surf ) )
			return nullptr;

		if ( surf.dummy[2] == JOLT_IVP_COMPACT_MOPP_ID )
		{
			Assert( 0 );
			return nullptr;
		}
		if ( surf.dummy[2] == JOLT_IVP_COMPACT_SURFACE_ID_SWAPPED )
		{
			Warning( "vphysics_jolt: byte swapped collision models are not supported\n" );
			return nullptr;
		}
		if ( surf.dummy[2] != JOLT_IVP_COMPACT_SURFACE_ID && surf.dummy[2] != 0 )
		{
			Assert( 0 );
			return nullptr;
		}
		if ( surf.dummy[2] == 0 )
		{
			DevMsg( 1, "Old format .PHY file loaded!!!\n" );
		}

		// Store it with a VPHY header so CollideWrite emits the modern format
		// (exactly what IVP's SerializeToBuffer did for legacy models).
		joltcompactsurfaceheader_t hdr;
		hdr.vphysicsID = JOLT_VPHYSICS_COLLISION_ID;
		hdr.version = JOLT_VPHYSICS_COLLISION_VERSION;
		hdr.modelType = JOLT_COLLIDE_POLY;
		hdr.surfaceSize = size;
		hdr.dragAxisAreas[0] = hdr.dragAxisAreas[1] = hdr.dragAxisAreas[2] = 1.0f;
		hdr.axisMapSize = 0;
		bytes.SetCount( (int)sizeof( hdr ) + size );
		memcpy( bytes.Base(), &hdr, sizeof( hdr ) );
		memcpy( bytes.Base() + sizeof( hdr ), pBuffer, size );
	}

	// IVP stores the vcollide index in dummy[0] of the in-memory surface.
	int32 index32 = index;
	memcpy( bytes.Base() + kVPHYOffsetDummy0, &index32, sizeof( index32 ) );

	CPhysCollide *pCollide = new CPhysCollide;
	pCollide->m_modelType = JOLT_COLLIDE_POLY;
	pCollide->m_nVCollideIndex = index;
	pCollide->m_orthoAreas = orthoAreas;

	const char *pSurface = bytes.Base() + kVPHYOffsetSurface;
	const int surfaceSize = bytes.Count() - kVPHYOffsetSurface;
	if ( !IVPReadCompactSurface( pSurface, surfaceSize, pCollide ) )
	{
		DevWarning( "vphysics_jolt: malformed collision model (index %d)\n", index );
		delete pCollide;
		return nullptr;
	}

	JoltBuildConvexShapes( pCollide->m_convexes.Base(), pCollide->m_convexes.Count() );
	// Never hand a null solid to game code for valid input: fall back to the
	// bounding box of the model's vertices when every hull failed.
	if ( !JoltBuildCollideShape( pCollide ) && !JoltFallbackToBoundingBox( pCollide, index ) )
	{
		DevWarning( "vphysics_jolt: could not build a shape for collision model (index %d)\n", index );
		delete pCollide;
		return nullptr;
	}

	pCollide->m_serialized.Swap( bytes );
	return pCollide;
}

//-----------------------------------------------------------------------------
// Writer
//-----------------------------------------------------------------------------
namespace
{
	struct LedgeBuild_t
	{
		CUtlVector<char>	bytes;
		float				mins[3];
		float				maxs[3];
		float				center[3];
	};

	inline JPH::Vec3 ToIVP( const Vector &src )
	{
		float k[3];
		SourceToIVPPosition( src, k );
		return JPH::Vec3( k[0], k[1], k[2] );
	}

	// Builds one self contained IVP_Compact_Ledge (header, triangles, points).
	bool BuildLedge( const CPhysConvex *pConvex, LedgeBuild_t &out )
	{
		const int triCount = pConvex->m_triangles.Count() / 3;
		if ( triCount <= 0 || triCount > 4000 )	// opposite_index is 15 bit (edge units)
			return false;

		// compact the vertex set to the used vertices
		CUtlVector<int> remap;
		remap.SetCount( pConvex->m_verts.Count() );
		for ( int i = 0; i < remap.Count(); ++i )
			remap[i] = -1;
		CUtlVector<JPH::Vec3> points;
		CUtlVector<int> tris;
		tris.SetCount( triCount * 3 );
		for ( int i = 0; i < triCount * 3; ++i )
		{
			int v = pConvex->m_triangles[i];
			if ( v >= remap.Count() )
				return false;
			if ( remap[v] < 0 )
				remap[v] = points.AddToTail( ToIVP( pConvex->m_verts[v] ) );
			tris[i] = remap[v];
		}
		if ( points.Count() > 0xFFFF )
			return false;

		const int ledgeSize = (int)sizeof( ivpcompactledge_t ) + triCount * (int)sizeof( ivpcompacttriangle_t ) + points.Count() * (int)sizeof( ivpcompactpolypoint_t );

		ivpcompactledge_t ledge;
		ledge.c_point_offset = (int)sizeof( ivpcompactledge_t ) + triCount * (int)sizeof( ivpcompacttriangle_t );
		ledge.client_data = (int32)pConvex->m_gameData;
		// has_children = 0, is_compact = IVP_TRUE, size_div_16
		ledge.flags = ( 1u << 2 ) | ( (uint32)( ledgeSize / 16 ) << 8 );
		ledge.n_triangles = (int16)triCount;
		ledge.for_future_use = 0;

		// edge (a -> b) => edge unit index. Edge k of triangle t lives at unit
		// t*4 + 1 + k (a triangle is 16 bytes = 4 edge units, flags first).
		std::unordered_map<uint32, int> edgeMap;
		edgeMap.reserve( triCount * 3 );
		for ( int t = 0; t < triCount; ++t )
		{
			for ( int k = 0; k < 3; ++k )
			{
				uint32 a = (uint32)tris[t * 3 + k];
				uint32 b = (uint32)tris[t * 3 + ( k + 1 ) % 3];
				edgeMap[( a << 16 ) | b] = t * 4 + 1 + k;
			}
		}

		// triangle normals (for the pierce index)
		CUtlVector<JPH::Vec3> normals;
		normals.SetCount( triCount );
		for ( int t = 0; t < triCount; ++t )
		{
			JPH::Vec3 p0 = points[tris[t * 3 + 0]], p1 = points[tris[t * 3 + 1]], p2 = points[tris[t * 3 + 2]];
			JPH::Vec3 n = ( p1 - p0 ).Cross( p2 - p0 );
			float len = n.Length();
			normals[t] = len > 1e-12f ? n / len : JPH::Vec3::sZero();
		}

		out.bytes.SetCount( ledgeSize );
		char *pDest = out.bytes.Base();
		memcpy( pDest, &ledge, sizeof( ledge ) );
		pDest += sizeof( ledge );

		bool bManifold = true;
		for ( int t = 0; t < triCount; ++t )
		{
			// pierce: the most opposing triangle (start point of IVP's pierce search)
			int pierce = 0;
			float best = FLT_MAX;
			for ( int u = 0; u < triCount; ++u )
			{
				if ( u == t )
					continue;
				float d = normals[t].Dot( normals[u] );
				if ( d < best )
				{
					best = d;
					pierce = u;
				}
			}
			const int material = pConvex->m_triangleMaterials.IsValidIndex( t ) ? pConvex->m_triangleMaterials[t] : 0;

			ivpcompacttriangle_t tri;
			tri.flags = ivpcompacttriangle_t::MakeFlags( t, pierce, material );
			for ( int k = 0; k < 3; ++k )
			{
				uint32 a = (uint32)tris[t * 3 + k];
				uint32 b = (uint32)tris[t * 3 + ( k + 1 ) % 3];
				int self = t * 4 + 1 + k;
				int opposite = 0;
				auto it = edgeMap.find( ( b << 16 ) | a );
				if ( it != edgeMap.end() )
					opposite = it->second - self;
				else
					bManifold = false;
				tri.edges[k] = ivpcompacttriangle_t::MakeEdge( (int)a, opposite );
			}
			memcpy( pDest, &tri, sizeof( tri ) );
			pDest += sizeof( tri );
		}
		if ( !bManifold )
		{
			DevWarning( "vphysics_jolt: CollideWrite: convex hull is not closed, IVP may reject it\n" );
		}

		out.mins[0] = out.mins[1] = out.mins[2] = FLT_MAX;
		out.maxs[0] = out.maxs[1] = out.maxs[2] = -FLT_MAX;
		for ( int i = 0; i < points.Count(); ++i )
		{
			ivpcompactpolypoint_t pt;
			pt.k[0] = points[i].GetX();
			pt.k[1] = points[i].GetY();
			pt.k[2] = points[i].GetZ();
			pt.hesse = 0.0f;
			memcpy( pDest, &pt, sizeof( pt ) );
			pDest += sizeof( pt );
			for ( int a = 0; a < 3; ++a )
			{
				out.mins[a] = Min( out.mins[a], pt.k[a] );
				out.maxs[a] = Max( out.maxs[a], pt.k[a] );
			}
		}
		for ( int a = 0; a < 3; ++a )
			out.center[a] = 0.5f * ( out.mins[a] + out.maxs[a] );
		return true;
	}

	struct TreeBuilder_t
	{
		const CUtlVector<LedgeBuild_t *>	*pLedges;
		CUtlVector<ivpcompactledgenode_t>	nodes;
		CUtlVector<int>						nodeLedge;	// ledge index for terminal nodes, -1 otherwise

		int Build( int *pIndices, int count )
		{
			const int nodeIndex = nodes.AddToTail();
			nodeLedge.AddToTail( -1 );

			float mins[3] = { FLT_MAX, FLT_MAX, FLT_MAX }, maxs[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
			float cmins[3] = { FLT_MAX, FLT_MAX, FLT_MAX }, cmaxs[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
			for ( int i = 0; i < count; ++i )
			{
				const LedgeBuild_t *pL = ( *pLedges )[pIndices[i]];
				for ( int a = 0; a < 3; ++a )
				{
					mins[a] = Min( mins[a], pL->mins[a] );
					maxs[a] = Max( maxs[a], pL->maxs[a] );
					cmins[a] = Min( cmins[a], pL->center[a] );
					cmaxs[a] = Max( cmaxs[a], pL->center[a] );
				}
			}

			ivpcompactledgenode_t node;
			memset( &node, 0, sizeof( node ) );
			float rad2 = 0.0f;
			for ( int a = 0; a < 3; ++a )
			{
				node.center[a] = 0.5f * ( mins[a] + maxs[a] );
				float h = maxs[a] - node.center[a];
				rad2 += h * h;
			}
			node.radius = sqrtf( rad2 );
			// IVP: box_sizes = int( halfextent / (radius / 250) ) + 1
			const float work = node.radius * ( 1.0f / 250.0f );
			for ( int a = 0; a < 3; ++a )
			{
				int bs = 1;
				if ( work > 0.0f )
					bs = (int)( ( maxs[a] - node.center[a] ) / work ) + 1;
				node.box_sizes[a] = (unsigned char)Clamp( bs, 1, 255 );
			}

			if ( count == 1 )
			{
				nodes[nodeIndex] = node;
				nodeLedge[nodeIndex] = pIndices[0];
				return nodeIndex;
			}

			// median split along the longest axis of the ledge centers
			int axis = 0;
			for ( int a = 1; a < 3; ++a )
			{
				if ( cmaxs[a] - cmins[a] > cmaxs[axis] - cmins[axis] )
					axis = a;
			}
			const int half = count / 2;
			const CUtlVector<LedgeBuild_t *> &ledges = *pLedges;
			std::nth_element( pIndices, pIndices + half, pIndices + count, [&]( int l, int r ) { return ledges[l]->center[axis] < ledges[r]->center[axis]; } );

			nodes[nodeIndex] = node;
			Build( pIndices, half );		// left son = nodeIndex + 1
			int right = Build( pIndices + half, count - half );
			nodes[nodeIndex].offset_right_node = ( right - nodeIndex ) * (int)sizeof( ivpcompactledgenode_t );
			return nodeIndex;
		}
	};
}

bool IVPWriteCollide( const CPhysCollide *pCollide, CUtlVector<char> &out )
{
	out.RemoveAll();
	if ( !pCollide || pCollide->m_convexes.Count() == 0 )
		return false;

	const int convexCount = pCollide->m_convexes.Count();
	CUtlVector<LedgeBuild_t *> ledges;
	ledges.EnsureCapacity( convexCount );
	for ( int i = 0; i < convexCount; ++i )
	{
		LedgeBuild_t *pBuild = new LedgeBuild_t;
		if ( BuildLedge( pCollide->m_convexes[i], *pBuild ) )
			ledges.AddToTail( pBuild );
		else
			delete pBuild;
	}
	if ( !ledges.Count() )
		return false;

	TreeBuilder_t tree;
	tree.pLedges = &ledges;
	CUtlVector<int> indices;
	indices.SetCount( ledges.Count() );
	for ( int i = 0; i < indices.Count(); ++i )
		indices[i] = i;
	tree.Build( indices.Base(), indices.Count() );

	// layout: [surface header][ledges...][tree nodes]
	CUtlVector<int> ledgeOffset;
	ledgeOffset.SetCount( ledges.Count() );
	int offset = (int)sizeof( ivpcompactsurface_t );
	for ( int i = 0; i < ledges.Count(); ++i )
	{
		ledgeOffset[i] = offset;
		offset += ledges[i]->bytes.Count();
	}
	const int treeOffset = offset;
	const int surfaceSize = treeOffset + tree.nodes.Count() * (int)sizeof( ivpcompactledgenode_t );

	for ( int n = 0; n < tree.nodes.Count(); ++n )
	{
		if ( tree.nodeLedge[n] >= 0 )
		{
			const int nodeOffset = treeOffset + n * (int)sizeof( ivpcompactledgenode_t );
			tree.nodes[n].offset_compact_ledge = ledgeOffset[tree.nodeLedge[n]] - nodeOffset;
			tree.nodes[n].offset_right_node = 0;
		}
	}

	// mass center, rotation inertia, radius and deviation (IVP definitions)
	ivpcompactsurface_t surf;
	memset( &surf, 0, sizeof( surf ) );
	SourceToIVPPosition( pCollide->m_massCenter, surf.mass_center );
	JoltToIVPInertia( JPH::Vec3( pCollide->m_rotationInertia.x, pCollide->m_rotationInertia.y, pCollide->m_rotationInertia.z ), surf.rotation_inertia );

	const JPH::Vec3 massCenter( surf.mass_center[0], surf.mass_center[1], surf.mass_center[2] );
	float qMax = 0.0f, devMax = 0.0f;
	for ( int i = 0; i < convexCount; ++i )
	{
		const CPhysConvex *pConvex = pCollide->m_convexes[i];
		const int triCount = pConvex->m_triangles.Count() / 3;
		for ( int t = 0; t < triCount; ++t )
		{
			JPH::Vec3 p[3];
			for ( int k = 0; k < 3; ++k )
				p[k] = ToIVP( pConvex->m_verts[pConvex->m_triangles[t * 3 + k]] );
			JPH::Vec3 hesse = ( p[1] - p[0] ).Cross( p[2] - p[0] );
			float hlen2 = hesse.LengthSq();
			for ( int k = 0; k < 3; ++k )
			{
				JPH::Vec3 d = p[k] - massCenter;
				qMax = Max( qMax, d.LengthSq() );
				if ( hlen2 > 1e-20f )
					devMax = Max( devMax, d.Cross( hesse ).LengthSq() / hlen2 );
			}
		}
	}
	const float radius = sqrtf( qMax );
	const float dev = sqrtf( devMax );
	surf.upper_limit_radius = radius;
	int devFactor = 1;
	if ( radius > 0.0f )
		devFactor = (int)( 1.0f + dev / ( radius * ( 1.0f / 250.0f ) ) );
	surf.SetSizeAndDeviation( surfaceSize, Clamp( devFactor, 0, 255 ) );
	surf.offset_ledgetree_root = treeOffset;
	surf.dummy[0] = pCollide->m_nVCollideIndex;
	surf.dummy[1] = 0;
	surf.dummy[2] = JOLT_IVP_COMPACT_SURFACE_ID;

	joltcompactsurfaceheader_t hdr;
	hdr.vphysicsID = JOLT_VPHYSICS_COLLISION_ID;
	hdr.version = JOLT_VPHYSICS_COLLISION_VERSION;
	hdr.modelType = JOLT_COLLIDE_POLY;
	hdr.surfaceSize = surfaceSize;
	hdr.dragAxisAreas[0] = pCollide->m_orthoAreas.x;
	hdr.dragAxisAreas[1] = pCollide->m_orthoAreas.y;
	hdr.dragAxisAreas[2] = pCollide->m_orthoAreas.z;
	hdr.axisMapSize = 0;

	out.EnsureCapacity( (int)sizeof( hdr ) + surfaceSize );
	AppendBytes( out, hdr );
	AppendBytes( out, surf );
	for ( int i = 0; i < ledges.Count(); ++i )
	{
		int base = out.AddMultipleToTail( ledges[i]->bytes.Count() );
		memcpy( out.Base() + base, ledges[i]->bytes.Base(), ledges[i]->bytes.Count() );
	}
	for ( int n = 0; n < tree.nodes.Count(); ++n )
		AppendBytes( out, tree.nodes[n] );

	Assert( out.Count() == (int)sizeof( hdr ) + surfaceSize );
	ledges.PurgeAndDeleteElements();
	return true;
}

//-----------------------------------------------------------------------------
// CollideSize / CollideWrite backends
//-----------------------------------------------------------------------------
static bool EnsureSerialized( const CPhysCollide *pCollide )
{
	std::lock_guard<std::mutex> lock( s_SerializeCacheMutex );
	if ( pCollide->m_serialized.Count() )
		return true;
	CUtlVector<char> bytes;
	if ( !IVPWriteCollide( pCollide, bytes ) )
		return false;
	// Cache: the same bytes are returned by the following CollideWrite.
	const_cast<CPhysCollide *>( pCollide )->m_serialized.Swap( bytes );
	return true;
}

int JoltGetCollideSerializeSize( const CPhysCollide *pCollide )
{
	if ( !pCollide )
		return 0;
	if ( !EnsureSerialized( pCollide ) )
	{
		DevWarning( "vphysics_jolt: CollideSize: this collision model type cannot be serialized\n" );
		return 0;
	}
	return pCollide->m_serialized.Count();
}

int JoltSerializeCollide( const CPhysCollide *pCollide, char *pDest, bool bSwap )
{
	if ( !pCollide || !pDest )
		return 0;
	if ( !EnsureSerialized( pCollide ) )
		return 0;
	if ( bSwap )
	{
		Warning( "vphysics_jolt: CollideWrite: byte swapping is not supported, writing native byte order\n" );
	}
	memcpy( pDest, pCollide->m_serialized.Base(), pCollide->m_serialized.Count() );
	return pCollide->m_serialized.Count();
}
