//=============================================================================
// vphysics_jolt - IPhysicsCollision ("VPhysicsCollision007"), CPhysConvex,
// CPhysCollide, CPhysPolysoup and the ICollisionQuery implementation.
//
// Reference: ../vphysics/physics_collide.cpp (IVP).
//
// Model representation
//   * CPhysConvex: one Jolt ConvexHullShape (a thin slab for flat
//     polygons and triangles) in object space, meters, plus the IVP-style topology
//     (m_verts in inches, m_triangles CCW from outside, per triangle 7 bit
//     materials) used by ICollisionQuery, CreateDebugMesh, volume/area and
//     CollideWrite.
//   * CPhysCollide (convex set): the single convex shape, or a
//     StaticCompoundShape whose sub shape user data is the convex index. The
//     convex shapes carry the convex game data as Shape user data.
//     m_pShape wraps m_pBaseShape in an OffsetCenterOfMassShape when the
//     model's mass center (from the .phy or CollideSetMassCenter) differs
//     from the COM Jolt computes.
//   * Polysoup collides: a MeshShape (static use only, Jolt meshes have no
//     mass) plus one two sided triangle CPhysConvex per triangle (no Jolt
//     shape) so that queries and CollideWrite behave like IVP's ledge soup.
//
// Thread safety: every entry point is re-entrant. The only shared state is
// the bbox and sphere caches (guarded by their mutexes) and the lazily
// filled serialization cache (ivp_compact_reader.cpp).
//=============================================================================

#include "jolt_internal.h"
#include "ivp_compact_reader.h"

//-----------------------------------------------------------------------------
// Interface export
//-----------------------------------------------------------------------------
CJoltCollision g_JoltCollision;
EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CJoltCollision, IPhysicsCollision, VPHYSICS_COLLISION_INTERFACE_VERSION, g_JoltCollision );

//=============================================================================
// Hull construction helpers
//=============================================================================
namespace
{
	// Thickness given to flat (coplanar) point sets with more than 3 points.
	constexpr float kFlatSlabThickness = 0.002f;	// meters (~0.08 in)

	inline JPH::Vec3 ToJolt( const Vector &v )	{ return SourceToJoltPosition( v ); }
	inline Vector    ToSource( JPH::Vec3Arg v )	{ return JoltToSourcePosition( v ); }

	// Finds a plane through the point set: returns false if the points are
	// (nearly) collinear. outNormal is unit length.
	bool FindSupportPlane( const JPH::Vec3 *pts, int n, JPH::Vec3 &outOrigin, JPH::Vec3 &outNormal, int outTri[3] )
	{
		if ( n < 3 )
			return false;
		int i0 = 0, i1 = -1, i2 = -1;
		float best = 0.0f;
		for ( int i = 1; i < n; ++i )
		{
			float d = ( pts[i] - pts[i0] ).LengthSq();
			if ( d > best ) { best = d; i1 = i; }
		}
		if ( i1 < 0 || best < 1e-12f )
			return false;
		JPH::Vec3 axis = pts[i1] - pts[i0];
		best = 0.0f;
		for ( int i = 1; i < n; ++i )
		{
			float a = axis.Cross( pts[i] - pts[i0] ).LengthSq();
			if ( a > best ) { best = a; i2 = i; }
		}
		if ( i2 < 0 || best < 1e-14f )
			return false;
		outOrigin = pts[i0];
		outNormal = axis.Cross( pts[i2] - pts[i0] ).Normalized();
		outTri[0] = i0; outTri[1] = i1; outTri[2] = i2;
		return true;
	}

	// Extracts hull vertices (inches) and fan triangulated faces (CCW outward).
	void ExtractHullTopology( const JPH::ConvexHullShape *pHull, CUtlVector<Vector> &verts, CUtlVector<unsigned short> &tris )
	{
		const JPH::Vec3 com = pHull->GetCenterOfMass();
		const uint numPoints = pHull->GetNumPoints();
		verts.SetCount( (int)numPoints );
		for ( uint i = 0; i < numPoints; ++i )
			verts[(int)i] = ToSource( pHull->GetPoint( i ) + com );

		tris.RemoveAll();
		uint faceVerts[256];
		const uint numFaces = pHull->GetNumFaces();
		for ( uint f = 0; f < numFaces; ++f )
		{
			uint count = pHull->GetFaceVertices( f, 256, faceVerts );
			for ( uint k = 2; k < count; ++k )
			{
				tris.AddToTail( (unsigned short)faceVerts[0] );
				tris.AddToTail( (unsigned short)faceVerts[k - 1] );
				tris.AddToTail( (unsigned short)faceVerts[k] );
			}
		}
	}

	// Builds the Jolt convex for a point set (meters). Optionally outputs the
	// resulting topology. Returns null for degenerate (collinear) input.
	JPH::RefConst<JPH::ConvexShape> BuildConvexHull( const JPH::Vec3 *pts, int n, CUtlVector<Vector> *pOutVerts, CUtlVector<unsigned short> *pOutTris )
	{
		if ( n < 3 )
			return nullptr;

		JPH::Vec3 planeOrigin, planeNormal;
		int tri[3];
		if ( !FindSupportPlane( pts, n, planeOrigin, planeNormal, tri ) )
			return nullptr;

		// Flat?
		float maxPlaneDist = 0.0f;
		for ( int i = 0; i < n; ++i )
			maxPlaneDist = Max( maxPlaneDist, fabsf( planeNormal.Dot( pts[i] - planeOrigin ) ) );

		if ( maxPlaneDist < 1e-4f )
		{
			// Count distinct points: three -> two sided triangle like IVP's
			// convert_triangle_to_compact_ledge. A Jolt TriangleShape is one sided
			// under simulation, so the collision shape is the same thin slab as the
			// >3 coplanar case; only the reported topology stays the IVP triangle.
			int distinct = 0;
			for ( int i = 0; i < n && distinct <= 3; ++i )
			{
				bool dup = false;
				for ( int j = 0; j < i && !dup; ++j )
					dup = ( pts[i] - pts[j] ).LengthSq() < 1e-10f;
				if ( !dup )
					++distinct;
			}
			const bool bTriangle = ( distinct == 3 );

			// Thin slab behind the polygon.
			CUtlVector<JPH::Vec3> slab;
			slab.SetCount( n * 2 );
			for ( int i = 0; i < n; ++i )
			{
				slab[i] = pts[i];
				slab[n + i] = pts[i] - planeNormal * kFlatSlabThickness;
			}
			JPH::ConvexHullShapeSettings settings( slab.Base(), slab.Count(), 0.0f );
			JPH::ShapeSettings::ShapeResult result = settings.Create();
			if ( !result.IsValid() )
				return nullptr;
			const JPH::ConvexHullShape *pHull = static_cast<const JPH::ConvexHullShape *>( result.Get().GetPtr() );
			if ( pOutVerts && pOutTris )
			{
				if ( bTriangle )
				{
					pOutVerts->SetCount( 3 );
					for ( int k = 0; k < 3; ++k )
						( *pOutVerts )[k] = ToSource( pts[tri[k]] );
					static const unsigned short twoSided[6] = { 0, 1, 2, 0, 2, 1 };
					pOutTris->CopyArray( twoSided, 6 );
				}
				else
				{
					ExtractHullTopology( pHull, *pOutVerts, *pOutTris );
				}
			}
			return pHull;
		}

		JPH::ConvexHullShapeSettings settings( pts, n, kJoltMaxConvexRadius );
		JPH::ShapeSettings::ShapeResult result = settings.Create();
		if ( !result.IsValid() )
		{
			// Retry without convex radius (very small hulls)
			JPH::ConvexHullShapeSettings settings2( pts, n, 0.0f );
			result = settings2.Create();
			if ( !result.IsValid() )
				return nullptr;
		}
		const JPH::ConvexHullShape *pHull = static_cast<const JPH::ConvexHullShape *>( result.Get().GetPtr() );
		if ( pOutVerts && pOutTris )
			ExtractHullTopology( pHull, *pOutVerts, *pOutTris );
		return pHull;
	}

	inline void SetShapeUserData( const JPH::Shape *pShape, JPH::uint64 data )
	{
		// Each CPhysConvex owns its shape exclusively, writing the user data
		// through const is safe.
		if ( pShape )
			const_cast<JPH::Shape *>( pShape )->SetUserData( data );
	}

	CPhysConvex *CloneConvex( const CPhysConvex *pSrc )
	{
		CPhysConvex *pConvex = new CPhysConvex;
		pConvex->m_pShape = pSrc->m_pShape;
		pConvex->m_verts = pSrc->m_verts;
		pConvex->m_triangles = pSrc->m_triangles;
		pConvex->m_triangleMaterials = pSrc->m_triangleMaterials;
		pConvex->m_gameData = pSrc->m_gameData;
		pConvex->m_bOwnedByCollide = false;
		if ( pConvex->m_pShape )
		{
			// the shape user data must stay per convex: rebuild a private shape
			pConvex->RebuildShape();
		}
		return pConvex;
	}

	void InitBoxVerts( Vector *boxVerts, const Vector &mins, const Vector &maxs )
	{
		for ( int i = 0; i < 8; ++i )
		{
			boxVerts[i][0] = ( i & 0x1 ) ? maxs[0] : mins[0];
			boxVerts[i][1] = ( i & 0x2 ) ? maxs[1] : mins[1];
			boxVerts[i][2] = ( i & 0x4 ) ? maxs[2] : mins[2];
		}
	}

	// Calls fn(v0, v1, v2) (Jolt CCW, meters, shape space) for every triangle of a shape.
	template <typename FN>
	void ForEachShapeTriangle( const JPH::Shape *pShape, FN &&fn )
	{
		if ( !pShape )
			return;
		JPH::Shape::GetTrianglesContext context;
		pShape->GetTrianglesStart( context, JPH::AABox::sBiggest(), pShape->GetCenterOfMass(), JPH::Quat::sIdentity(), JPH::Vec3::sReplicate( 1.0f ) );
		constexpr int kBatch = JPH::Shape::cGetTrianglesMinTrianglesRequested;
		JPH::Float3 verts[kBatch * 3];
		for ( ;; )
		{
			int count = pShape->GetTrianglesNext( context, kBatch, verts );
			if ( count <= 0 )
				break;
			for ( int i = 0; i < count; ++i )
				fn( JPH::Vec3( verts[i * 3 + 0] ), JPH::Vec3( verts[i * 3 + 1] ), JPH::Vec3( verts[i * 3 + 2] ) );
		}
	}

	// Port of CPhysCollideCompactSurface::ComputeOrthographicAreas.
	void ComputeOrthographicAreas( CPhysCollide *pCollide, float epsilon )
	{
		Vector mins, maxs;
		g_JoltCollision.CollideGetAABB( &mins, &maxs, pCollide, vec3_origin, vec3_angle );
		float side = sqrtf( epsilon );
		if ( side < 1e-4f )
			side = 1e-4f;

		pCollide->m_orthoAreas.Init( 1, 1, 1 );
		trace_t tr;
		for ( int axis = 0; axis < 3; axis++ )
		{
			int u = ( axis + 1 ) % 3;
			int v = ( axis + 2 ) % 3;
			int hits = 0;
			int total = 0;
			float halfSide = side * 0.5f;
			for ( float u0 = mins[u] + halfSide; u0 < maxs[u]; u0 += side )
			{
				for ( float v0 = mins[v] + halfSide; v0 < maxs[v]; v0 += side )
				{
					Vector start, end;
					start[axis] = mins[axis] - 1;
					end[axis] = maxs[axis] + 1;
					start[u] = u0;
					end[u] = u0;
					start[v] = v0;
					end[v] = v0;

					g_JoltCollision.TraceBox( start, end, vec3_origin, vec3_origin, pCollide, vec3_origin, vec3_angle, &tr );
					if ( tr.DidHit() )
						hits++;
					total++;
				}
			}
			if ( total <= 0 )
				total = 1;
			pCollide->m_orthoAreas[axis] = (float)hits / (float)total;
		}
		pCollide->m_serialized.Purge();
	}
}

//=============================================================================
// Shared helpers (ivp_compact_reader.h)
//=============================================================================
CPhysConvex *JoltConvexFromJoltPoints( const JPH::Vec3 *pPoints, int count )
{
	JoltEnsureInitialized();
	CPhysConvex *pConvex = new CPhysConvex;
	pConvex->m_pShape = BuildConvexHull( pPoints, count, &pConvex->m_verts, &pConvex->m_triangles );
	if ( !pConvex->m_pShape || pConvex->m_triangles.Count() < 3 )
	{
		delete pConvex;
		return nullptr;
	}
	pConvex->m_triangleMaterials.SetCount( pConvex->m_triangles.Count() / 3 );
	for ( int i = 0; i < pConvex->m_triangleMaterials.Count(); ++i )
		pConvex->m_triangleMaterials[i] = 0;
	SetShapeUserData( pConvex->m_pShape.GetPtr(), 0 );
	return pConvex;
}

void JoltBuildConvexShapes( CPhysConvex **ppConvexes, int count )
{
	if ( count <= 0 )
		return;
	JoltEnsureInitialized();

	// Hull building dominates world / large model load times; spread large
	// sets over a few threads (shape creation is thread safe in Jolt).
	const int kParallelThreshold = 128;
	int threadCount = (int)std::thread::hardware_concurrency();
	threadCount = Clamp( threadCount, 1, kJoltMaxWorkerThreads );
	if ( count < kParallelThreshold || threadCount <= 1 )
	{
		for ( int i = 0; i < count; ++i )
		{
			if ( ppConvexes[i] )
				ppConvexes[i]->RebuildShape();
		}
		return;
	}

	std::atomic<int> next( 0 );
	auto worker = [&]()
	{
		for ( ;; )
		{
			int begin = next.fetch_add( 32 );
			if ( begin >= count )
				break;
			int end = Min( begin + 32, count );
			for ( int i = begin; i < end; ++i )
			{
				if ( ppConvexes[i] )
					ppConvexes[i]->RebuildShape();
			}
		}
	};
	threadCount = Min( threadCount, count / 32 + 1 );
	std::vector<std::thread> threads;
	threads.reserve( threadCount - 1 );
	for ( int t = 1; t < threadCount; ++t )
		threads.emplace_back( worker );
	worker();
	for ( std::thread &t : threads )
		t.join();
}

bool JoltIsSoupCollide( const CPhysCollide *pCollide )
{
	return pCollide && !pCollide->IsVirtualMesh() && pCollide->m_pBaseShape &&
		pCollide->m_pBaseShape->GetSubType() == JPH::EShapeSubType::Mesh;
}

void JoltApplyMassCenter( CPhysCollide *pCollide )
{
	if ( !pCollide )
		return;
	pCollide->m_pShape = pCollide->m_pBaseShape;
	const JPH::Shape *pBase = pCollide->m_pBaseShape.GetPtr();
	if ( !pBase || pCollide->m_modelType == JOLT_COLLIDE_BALL || pCollide->IsVirtualMesh() || JoltIsSoupCollide( pCollide ) )
		return;

	const JPH::Vec3 offset = SourceToJoltPosition( pCollide->m_massCenter ) - pBase->GetCenterOfMass();
	if ( offset.LengthSq() < 1e-5f * 1e-5f )
		return;

	JPH::OffsetCenterOfMassShapeSettings settings( offset, pBase );
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	if ( result.IsValid() )
		pCollide->m_pShape = result.Get();
}

static bool BuildSoupMeshShape( CPhysCollide *pCollide )
{
	JPH::VertexList vertices;
	JPH::IndexedTriangleList triangles;
	vertices.reserve( pCollide->m_convexes.Count() * 3 );
	triangles.reserve( pCollide->m_convexes.Count() * 2 );
	for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
	{
		const CPhysConvex *pConvex = pCollide->m_convexes[i];
		if ( pConvex->m_triangles.Count() < 3 )
			continue;
		JPH::uint32 base = (JPH::uint32)vertices.size();
		for ( int k = 0; k < 3; ++k )
			vertices.push_back( SourceToJoltFloat3( pConvex->m_verts[pConvex->m_triangles[k]] ) );
		const int material = pConvex->m_triangleMaterials.Count() ? pConvex->m_triangleMaterials[0] : 0;
		// IVP polysoup triangles are two-sided: emit both windings so contacts
		// and traces work from either side regardless of the source winding.
		triangles.push_back( JPH::IndexedTriangle( base, base + 1, base + 2, 0, (JPH::uint32)material ) );
		triangles.push_back( JPH::IndexedTriangle( base, base + 2, base + 1, 0, (JPH::uint32)material ) );
	}
	if ( triangles.empty() )
		return false;

	JPH::MeshShapeSettings settings( std::move( vertices ), std::move( triangles ) );
	settings.mPerTriangleUserData = true;
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	if ( !result.IsValid() )
		return false;
	pCollide->m_pBaseShape = result.Get();
	pCollide->m_pShape = pCollide->m_pBaseShape;
	return true;
}

bool JoltBuildCollideShape( CPhysCollide *pCollide )
{
	if ( !pCollide )
		return false;
	JoltEnsureInitialized();
	pCollide->m_flVolume = -1.0f;
	pCollide->m_flSurfaceArea = -1.0f;

	if ( JoltIsSoupCollide( pCollide ) )
		return BuildSoupMeshShape( pCollide );

	int valid = 0, lastValid = -1;
	for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
	{
		if ( pCollide->m_convexes[i]->m_pShape )
		{
			++valid;
			lastValid = i;
		}
	}
	if ( !valid )
		return false;

	// One valid hull (even among several convexes whose other hulls failed):
	// use it directly, a 1-child StaticCompoundShape is rejected by Jolt.
	if ( valid == 1 )
	{
		pCollide->m_pBaseShape = pCollide->m_convexes[lastValid]->m_pShape.GetPtr();
	}
	else
	{
		JPH::StaticCompoundShapeSettings settings;
		settings.mSubShapes.reserve( valid );
		for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
		{
			const JPH::ConvexShape *pShape = pCollide->m_convexes[i]->m_pShape.GetPtr();
			if ( pShape )
				settings.AddShape( JPH::Vec3::sZero(), JPH::Quat::sIdentity(), pShape, (JPH::uint32)i );
		}
		JPH::ShapeSettings::ShapeResult result = settings.Create();
		if ( !result.IsValid() )
		{
			DevWarning( "vphysics_jolt: compound shape creation failed: %s\n", result.GetError().c_str() );
			return false;
		}
		pCollide->m_pBaseShape = result.Get();
	}

	JoltApplyMassCenter( pCollide );
	return true;
}

JPH::Mat44 JoltCollideTransform( const Vector &origin, const QAngle &angles )
{
	return JPH::Mat44::sRotationTranslation( SourceToJoltRotation( angles ), SourceToJoltPosition( origin ) );
}

unsigned int JoltContentsForSubShape( const JPH::Shape *pShape, const JPH::SubShapeID &id, IConvexInfo *pConvexInfo )
{
	if ( !pConvexInfo )
		return CONTENTS_SOLID;
	unsigned int gameData = 0;
	if ( pShape )
	{
		JPH::SubShapeID remainder;
		const JPH::Shape *pLeaf = pShape->GetLeafShape( id, remainder );
		if ( pLeaf && pLeaf->GetType() == JPH::EShapeType::Convex )
			gameData = (unsigned int)pLeaf->GetUserData();
	}
	return pConvexInfo->GetContents( (int)gameData );
}

//=============================================================================
// CPhysConvex
//=============================================================================
bool CPhysConvex::RebuildShape()
{
	CUtlVector<JPH::Vec3> pts;
	pts.SetCount( m_verts.Count() );
	for ( int i = 0; i < m_verts.Count(); ++i )
		pts[i] = ToJolt( m_verts[i] );
	m_pShape = BuildConvexHull( pts.Base(), pts.Count(), nullptr, nullptr );
	SetShapeUserData( m_pShape.GetPtr(), m_gameData );
	return m_pShape != nullptr;
}

float CPhysConvex::GetVolume() const
{
	const int triCount = m_triangles.Count() / 3;
	if ( triCount <= 0 )
		return 0.0f;
	const Vector &ref = m_verts[m_triangles[0]];
	double volume = 0.0;
	for ( int t = 0; t < triCount; ++t )
	{
		Vector a = m_verts[m_triangles[t * 3 + 0]] - ref;
		Vector b = m_verts[m_triangles[t * 3 + 1]] - ref;
		Vector c = m_verts[m_triangles[t * 3 + 2]] - ref;
		volume += DotProduct( a, CrossProduct( b, c ) );
	}
	return (float)( fabs( volume ) / 6.0 );
}

float CPhysConvex::GetSurfaceArea() const
{
	const int triCount = m_triangles.Count() / 3;
	double area = 0.0;
	for ( int t = 0; t < triCount; ++t )
	{
		const Vector &a = m_verts[m_triangles[t * 3 + 0]];
		const Vector &b = m_verts[m_triangles[t * 3 + 1]];
		const Vector &c = m_verts[m_triangles[t * 3 + 2]];
		area += 0.5 * CrossProduct( b - a, c - a ).Length();
	}
	return (float)area;
}

bool JoltFallbackToBoundingBox( CPhysCollide *pCollide, int index )
{
	if ( !pCollide || pCollide->IsVirtualMesh() )
		return false;

	Vector mins( FLT_MAX, FLT_MAX, FLT_MAX ), maxs( -FLT_MAX, -FLT_MAX, -FLT_MAX );
	unsigned int gameData = 0;
	bool bAny = false;
	for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
	{
		const CPhysConvex *pConvex = pCollide->m_convexes[i];
		for ( int k = 0; k < pConvex->m_verts.Count(); ++k )
		{
			if ( !bAny )
				gameData = pConvex->m_gameData;
			AddPointToBounds( pConvex->m_verts[k], mins, maxs );
			bAny = true;
		}
	}
	if ( !bAny )
		return false;

	// keep the box a valid hull on flat/degenerate input (0.5 in minimum)
	for ( int axis = 0; axis < 3; ++axis )
	{
		if ( maxs[axis] - mins[axis] < 0.5f )
		{
			const float c = 0.5f * ( mins[axis] + maxs[axis] );
			mins[axis] = c - 0.25f;
			maxs[axis] = c + 0.25f;
		}
	}

	CPhysConvex *pBox = g_JoltCollision.BBoxToConvex( mins, maxs );
	if ( !pBox || !pBox->m_pShape )
	{
		delete pBox;
		return false;
	}
	pBox->m_gameData = gameData;
	SetShapeUserData( pBox->m_pShape.GetPtr(), gameData );
	pBox->m_bOwnedByCollide = true;

	for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
		delete pCollide->m_convexes[i];
	pCollide->m_convexes.RemoveAll();
	pCollide->m_convexes.AddToTail( pBox );
	pCollide->m_pBaseShape = nullptr;
	pCollide->m_pShape = nullptr;

	DevWarning( "vphysics_jolt: collision model (index %d) has no valid hull, using its bounding box (%.1f %.1f %.1f) - (%.1f %.1f %.1f)\n",
		index, mins.x, mins.y, mins.z, maxs.x, maxs.y, maxs.z );
	return JoltBuildCollideShape( pCollide );
}

//=============================================================================
// CPhysCollide
//=============================================================================
CPhysCollide::~CPhysCollide()
{
	for ( int i = 0; i < m_convexes.Count(); ++i )
		delete m_convexes[i];
	m_convexes.RemoveAll();
}

void CPhysCollide::SetMassCenter( const Vector &massCenter )
{
	m_massCenter = massCenter;
	JoltApplyMassCenter( this );
	if ( m_serialized.Count() >= kVPHYOffsetMassCenter + (int)sizeof( float ) * 3 )
	{
		float k[3];
		SourceToIVPPosition( massCenter, k );
		memcpy( m_serialized.Base() + kVPHYOffsetMassCenter, k, sizeof( k ) );
	}
}

float CPhysCollide::GetVolume() const
{
	if ( m_flVolume >= 0.0f )
		return m_flVolume;
	float volume = 0.0f;
	if ( m_modelType == JOLT_COLLIDE_BALL )
	{
		volume = ( 4.0f / 3.0f ) * M_PI_F * m_flSphereRadius * m_flSphereRadius * m_flSphereRadius;
	}
	else
	{
		for ( int i = 0; i < m_convexes.Count(); ++i )
			volume += m_convexes[i]->GetVolume();
	}
	m_flVolume = volume;
	return volume;
}

float CPhysCollide::GetSurfaceArea() const
{
	if ( m_flSurfaceArea >= 0.0f )
		return m_flSurfaceArea;
	float area = 0.0f;
	if ( m_modelType == JOLT_COLLIDE_BALL )
	{
		area = 4.0f * M_PI_F * m_flSphereRadius * m_flSphereRadius;
	}
	else if ( m_convexes.Count() )
	{
		for ( int i = 0; i < m_convexes.Count(); ++i )
			area += m_convexes[i]->GetSurfaceArea();
	}
	else
	{
		ForEachShapeTriangle( m_pBaseShape.GetPtr(), [&]( JPH::Vec3Arg a, JPH::Vec3Arg b, JPH::Vec3Arg c )
		{
			area += JoltToSourceArea( 0.5f * ( b - a ).Cross( c - a ).Length() );
		} );
	}
	m_flSurfaceArea = area;
	return area;
}

//=============================================================================
// CJoltCollisionQuery
//=============================================================================
CJoltCollisionQuery::CJoltCollisionQuery( CPhysCollide *pCollide ) : m_pCollide( pCollide ), m_bDirty( false )
{
}

CJoltCollisionQuery::~CJoltCollisionQuery()
{
}

int CJoltCollisionQuery::ConvexCount( void )
{
	return m_pCollide ? m_pCollide->m_convexes.Count() : 0;
}

int CJoltCollisionQuery::TriangleCount( int convexIndex )
{
	if ( !m_pCollide || !m_pCollide->m_convexes.IsValidIndex( convexIndex ) )
		return 0;
	return m_pCollide->m_convexes[convexIndex]->m_triangles.Count() / 3;
}

unsigned int CJoltCollisionQuery::GetGameData( int convexIndex )
{
	if ( !m_pCollide || !m_pCollide->m_convexes.IsValidIndex( convexIndex ) )
		return 0;
	return m_pCollide->m_convexes[convexIndex]->m_gameData;
}

void CJoltCollisionQuery::GetTriangleVerts( int convexIndex, int triangleIndex, Vector *verts )
{
	if ( TriangleCount( convexIndex ) <= triangleIndex || triangleIndex < 0 )
		return;
	const CPhysConvex *pConvex = m_pCollide->m_convexes[convexIndex];
	// IVP returned the edges in reverse order (k = 2..0)
	for ( int k = 0; k < 3; ++k )
		verts[k] = pConvex->m_verts[pConvex->m_triangles[triangleIndex * 3 + ( 2 - k )]];
}

void CJoltCollisionQuery::SetTriangleVerts( int convexIndex, int triangleIndex, const Vector *verts )
{
	// NOTE: IVP ignored this ("UNDONE: This doesn't work!!!"). We move the
	// referenced hull vertices and rebuild the shapes in DestroyQueryModel.
	if ( TriangleCount( convexIndex ) <= triangleIndex || triangleIndex < 0 )
		return;
	CPhysConvex *pConvex = m_pCollide->m_convexes[convexIndex];
	for ( int k = 0; k < 3; ++k )
		pConvex->m_verts[pConvex->m_triangles[triangleIndex * 3 + ( 2 - k )]] = verts[k];
	m_bDirty = true;
}

int CJoltCollisionQuery::GetTriangleMaterialIndex( int convexIndex, int triangleIndex )
{
	if ( TriangleCount( convexIndex ) <= triangleIndex || triangleIndex < 0 )
		return 0;
	const CPhysConvex *pConvex = m_pCollide->m_convexes[convexIndex];
	return pConvex->m_triangleMaterials.IsValidIndex( triangleIndex ) ? pConvex->m_triangleMaterials[triangleIndex] : 0;
}

void CJoltCollisionQuery::SetTriangleMaterialIndex( int convexIndex, int triangleIndex, int index7bits )
{
	if ( TriangleCount( convexIndex ) <= triangleIndex || triangleIndex < 0 )
		return;
	CPhysConvex *pConvex = m_pCollide->m_convexes[convexIndex];
	while ( pConvex->m_triangleMaterials.Count() <= triangleIndex )
		pConvex->m_triangleMaterials.AddToTail( 0 );
	pConvex->m_triangleMaterials[triangleIndex] = (unsigned char)( index7bits & 0x7F );
	// The serialized bytes are regenerated on the next CollideWrite.
	m_pCollide->m_serialized.Purge();
	if ( JoltIsSoupCollide( m_pCollide ) )
		m_bDirty = true;	// soup materials live in the mesh triangle user data
}

void CJoltCollisionQuery::ApplyChanges()
{
	if ( !m_bDirty || !m_pCollide )
		return;
	m_bDirty = false;
	if ( !JoltIsSoupCollide( m_pCollide ) )
		JoltBuildConvexShapes( m_pCollide->m_convexes.Base(), m_pCollide->m_convexes.Count() );
	JoltBuildCollideShape( m_pCollide );
	m_pCollide->m_serialized.Purge();
}

//=============================================================================
// CJoltCollision
//=============================================================================
CJoltCollision::CJoltCollision()
{
}

CJoltCollision::~CJoltCollision()
{
	for ( int i = 0; i < m_bboxCache.Count(); ++i )
		delete m_bboxCache[i].pCollide;
	m_bboxCache.Purge();
	for ( int i = 0; i < m_sphereCache.Count(); ++i )
		delete m_sphereCache[i];
	m_sphereCache.Purge();
}

//-----------------------------------------------------------------------------
// Convexes
//-----------------------------------------------------------------------------
CPhysConvex *CJoltCollision::ConvexFromVerts( Vector **pVerts, int vertCount )
{
	JoltEnsureInitialized();
	if ( !pVerts || vertCount < 3 )
		return nullptr;
	CUtlVector<JPH::Vec3> pts;
	pts.SetCount( vertCount );
	for ( int i = 0; i < vertCount; ++i )
		pts[i] = ToJolt( *pVerts[i] );
	return JoltConvexFromJoltPoints( pts.Base(), vertCount );
}

CPhysConvex *CJoltCollision::ConvexFromPlanes( float *pPlanes, int planeCount, float mergeDistance )
{
	JoltEnsureInitialized();
	if ( !pPlanes || planeCount < 4 )
		return nullptr;

	// Planes have outward facing normals: dot(n, p) <= d inside (inches).
	struct listplane_t { float normal[3]; float dist; };
	const listplane_t *pList = (const listplane_t *)pPlanes;

	const double planeTolerance = 0.01;							// inches
	const double mergeTolerance = Max( (double)mergeDistance, 0.001 );
	const double mergeTolSq = mergeTolerance * mergeTolerance;

	struct dvec { double x, y, z; };
	auto cross = []( const dvec &a, const dvec &b ) { return dvec{ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; };
	auto dot = []( const dvec &a, const dvec &b ) { return a.x * b.x + a.y * b.y + a.z * b.z; };

	CUtlVector<dvec> normals;
	normals.SetCount( planeCount );
	for ( int i = 0; i < planeCount; ++i )
		normals[i] = dvec{ pList[i].normal[0], pList[i].normal[1], pList[i].normal[2] };

	CUtlVector<dvec> points;
	for ( int i = 0; i < planeCount - 2; ++i )
	{
		for ( int j = i + 1; j < planeCount - 1; ++j )
		{
			const dvec nij = cross( normals[i], normals[j] );
			if ( dot( nij, nij ) < 1e-12 )
				continue;
			for ( int k = j + 1; k < planeCount; ++k )
			{
				const dvec njk = cross( normals[j], normals[k] );
				const double det = dot( normals[i], njk );
				if ( fabs( det ) < 1e-9 )
					continue;
				const dvec nki = cross( normals[k], normals[i] );
				const double di = pList[i].dist, dj = pList[j].dist, dk = pList[k].dist;
				dvec p{ ( di * njk.x + dj * nki.x + dk * nij.x ) / det,
						( di * njk.y + dj * nki.y + dk * nij.y ) / det,
						( di * njk.z + dj * nki.z + dk * nij.z ) / det };

				bool inside = true;
				for ( int m = 0; m < planeCount && inside; ++m )
					inside = dot( normals[m], p ) - pList[m].dist <= planeTolerance;
				if ( !inside )
					continue;

				bool merged = false;
				for ( int q = 0; q < points.Count() && !merged; ++q )
				{
					dvec d{ points[q].x - p.x, points[q].y - p.y, points[q].z - p.z };
					merged = dot( d, d ) < mergeTolSq;
				}
				if ( !merged )
					points.AddToTail( p );
			}
		}
	}

	if ( points.Count() < 4 )
		return nullptr;

	CUtlVector<JPH::Vec3> pts;
	pts.SetCount( points.Count() );
	for ( int i = 0; i < points.Count(); ++i )
		pts[i] = ToJolt( Vector( (float)points[i].x, (float)points[i].y, (float)points[i].z ) );
	return JoltConvexFromJoltPoints( pts.Base(), pts.Count() );
}

float CJoltCollision::ConvexVolume( CPhysConvex *pConvex )
{
	return pConvex ? pConvex->GetVolume() : 0.0f;
}

float CJoltCollision::ConvexSurfaceArea( CPhysConvex *pConvex )
{
	return pConvex ? pConvex->GetSurfaceArea() : 0.0f;
}

void CJoltCollision::SetConvexGameData( CPhysConvex *pConvex, unsigned int gameData )
{
	if ( !pConvex )
		return;
	pConvex->m_gameData = gameData;
	SetShapeUserData( pConvex->m_pShape.GetPtr(), gameData );
}

void CJoltCollision::ConvexFree( CPhysConvex *pConvex )
{
	if ( !pConvex )
		return;
	if ( pConvex->m_bOwnedByCollide )
	{
		// Convexes from GetConvexesUsedInCollideable belong to their collide.
		Assert( 0 );
		return;
	}
	delete pConvex;
}

CPhysConvex *CJoltCollision::BBoxToConvex( const Vector &mins, const Vector &maxs )
{
	Vector boxVerts[8];
	InitBoxVerts( boxVerts, mins, maxs );
	Vector *ppVerts[8];
	for ( int i = 0; i < 8; ++i )
		ppVerts[i] = &boxVerts[i];
	return ConvexFromVerts( ppVerts, 8 );
}

CPhysConvex *CJoltCollision::ConvexFromConvexPolyhedron( const CPolyhedron &ConvexPolyhedron )
{
	JoltEnsureInitialized();
	const int count = ConvexPolyhedron.iVertexCount;
	if ( count < 3 )
		return nullptr;
	CUtlVector<JPH::Vec3> pts;
	pts.SetCount( count );
	for ( int i = 0; i < count; ++i )
		pts[i] = ToJolt( ConvexPolyhedron.pVertices[i] );
	return JoltConvexFromJoltPoints( pts.Base(), count );
}

void CJoltCollision::ConvexesFromConvexPolygon( const Vector &vPolyNormal, const Vector *pPoints, int iPointCount, CPhysConvex **pOutput )
{
	JoltEnsureInitialized();
	if ( !pPoints || !pOutput || iPointCount < 3 )
		return;

	// Same strip ordering as IVP: (0, n-1, 1), (n-1, 1, n-2), (1, n-2, 2), ...
	CUtlVector<int> order;
	order.EnsureCapacity( iPointCount );
	int forward = 1, reverse = iPointCount - 1;
	order.AddToTail( 0 );
	order.AddToTail( reverse-- );
	while ( forward <= reverse )
	{
		order.AddToTail( forward++ );
		if ( forward > reverse )
			break;
		order.AddToTail( reverse-- );
	}

	int outCount = 0;
	for ( int i = 0; i + 2 < order.Count(); ++i )
	{
		JPH::Vec3 tri[3] = { ToJolt( pPoints[order[i]] ), ToJolt( pPoints[order[i + 1]] ), ToJolt( pPoints[order[i + 2]] ) };
		pOutput[outCount++] = JoltConvexFromJoltPoints( tri, 3 );
		Assert( pOutput[outCount - 1] );
	}
}

//-----------------------------------------------------------------------------
// Polysoup
//-----------------------------------------------------------------------------
CPhysPolysoup *CJoltCollision::PolysoupCreate( void )
{
	return new CPhysPolysoup;
}

void CJoltCollision::PolysoupDestroy( CPhysPolysoup *pSoup )
{
	delete pSoup;
}

void CJoltCollision::PolysoupAddTriangle( CPhysPolysoup *pSoup, const Vector &a, const Vector &b, const Vector &c, int materialIndex7bits )
{
	if ( !pSoup )
		return;
	if ( CrossProduct( b - a, c - a ).LengthSqr() < 1e-8f )
	{
		Warning( "Degenerate Triangle\n" );
		Warning( "(%.2f, %.2f, %.2f), ", a.x, a.y, a.z );
		Warning( "(%.2f, %.2f, %.2f), ", b.x, b.y, b.z );
		Warning( "(%.2f, %.2f, %.2f)\n", c.x, c.y, c.z );
		return;
	}
	pSoup->m_verts.AddToTail( a );
	pSoup->m_verts.AddToTail( b );
	pSoup->m_verts.AddToTail( c );
	pSoup->m_materialIndex.AddToTail( materialIndex7bits & 0x7F );
}

CPhysCollide *CJoltCollision::ConvertPolysoupToCollide( CPhysPolysoup *pSoup, bool useMOPP )
{
	JoltEnsureInitialized();
	if ( !pSoup || pSoup->m_materialIndex.Count() == 0 )
		return nullptr;

	// (useMOPP is ignored: Jolt's MeshShape has its own BVH)
	CPhysCollide *pCollide = new CPhysCollide;
	pCollide->m_modelType = JOLT_COLLIDE_POLY;

	const int triCount = pSoup->m_materialIndex.Count();
	pCollide->m_convexes.EnsureCapacity( triCount );
	Vector centroid = vec3_origin;
	float totalArea = 0.0f;
	for ( int t = 0; t < triCount; ++t )
	{
		CPhysConvex *pConvex = new CPhysConvex;
		pConvex->m_bOwnedByCollide = true;
		pConvex->m_verts.AddToTail( pSoup->m_verts[t * 3 + 0] );
		pConvex->m_verts.AddToTail( pSoup->m_verts[t * 3 + 1] );
		pConvex->m_verts.AddToTail( pSoup->m_verts[t * 3 + 2] );
		static const unsigned short twoSided[6] = { 0, 1, 2, 0, 2, 1 };
		pConvex->m_triangles.CopyArray( twoSided, 6 );
		const unsigned char material = (unsigned char)pSoup->m_materialIndex[t];
		pConvex->m_triangleMaterials.AddToTail( material );
		pConvex->m_triangleMaterials.AddToTail( material );
		pCollide->m_convexes.AddToTail( pConvex );

		const float area = 0.5f * CrossProduct( pConvex->m_verts[1] - pConvex->m_verts[0], pConvex->m_verts[2] - pConvex->m_verts[0] ).Length();
		centroid += ( pConvex->m_verts[0] + pConvex->m_verts[1] + pConvex->m_verts[2] ) * ( area / 3.0f );
		totalArea += area;
	}
	if ( totalArea > 0.0f )
		pCollide->m_massCenter = centroid / totalArea;

	if ( !BuildSoupMeshShape( pCollide ) )
	{
		delete pCollide;
		return nullptr;
	}
	return pCollide;
}

//-----------------------------------------------------------------------------
// Convex -> collide
//-----------------------------------------------------------------------------
CPhysCollide *CJoltCollision::BuildCollideFromConvexes( CPhysConvex **pConvex, int convexCount, const convertconvexparams_t *pParams )
{
	JoltEnsureInitialized();
	if ( !pConvex || convexCount <= 0 )
		return nullptr;

	CPhysCollide *pCollide = new CPhysCollide;
	pCollide->m_modelType = JOLT_COLLIDE_POLY;
	pCollide->m_convexes.EnsureCapacity( convexCount );
	for ( int i = 0; i < convexCount; ++i )
	{
		CPhysConvex *pIn = pConvex[i];
		if ( !pIn )
			continue;
		// IVP took ownership of the ledges (and freed them). A convex that
		// already belongs to another collide is copied instead.
		CPhysConvex *pOwned = pIn->m_bOwnedByCollide ? CloneConvex( pIn ) : pIn;
		pOwned->m_bOwnedByCollide = true;
		if ( !pOwned->m_pShape )
			pOwned->RebuildShape();
		pCollide->m_convexes.AddToTail( pOwned );
	}

	if ( !pCollide->m_convexes.Count() )
	{
		delete pCollide;
		return nullptr;
	}

	// Natural mass center / unit-mass inertia (what IVP's ledge soup builder computed).
	pCollide->m_massCenter = vec3_origin;
	if ( !JoltBuildCollideShape( pCollide ) )
	{
		delete pCollide;
		return nullptr;
	}
	const JPH::Shape *pBase = pCollide->m_pBaseShape.GetPtr();
	pCollide->m_massCenter = JoltToSourcePosition( pBase->GetCenterOfMass() );
	pCollide->m_pShape = pCollide->m_pBaseShape;	// already at the natural COM
	JPH::MassProperties mp = pBase->GetMassProperties();
	if ( mp.mMass > 0.0f )
	{
		pCollide->m_rotationInertia.Init( mp.mInertia( 0, 0 ) / mp.mMass, mp.mInertia( 1, 1 ) / mp.mMass, mp.mInertia( 2, 2 ) / mp.mMass );
	}

	// NOTE: buildOuterConvexHull / pForcedOuterHull / buildOptimizedTraceTables
	// only accelerated IVP's collision detection; Jolt's compound BVH replaces them.
	if ( pParams && pParams->buildDragAxisAreas )
	{
		ComputeOrthographicAreas( pCollide, pParams->dragAreaEpsilon );
	}
	return pCollide;
}

CPhysCollide *CJoltCollision::ConvertConvexToCollide( CPhysConvex **pConvex, int convexCount )
{
	convertconvexparams_t convertParams;
	convertParams.Defaults();
	return BuildCollideFromConvexes( pConvex, convexCount, &convertParams );
}

CPhysCollide *CJoltCollision::ConvertConvexToCollideParams( CPhysConvex **pConvex, int convexCount, const convertconvexparams_t &convertParams )
{
	return BuildCollideFromConvexes( pConvex, convexCount, &convertParams );
}

void CJoltCollision::DestroyCollide( CPhysCollide *pCollide )
{
	if ( !pCollide )
		return;
	{
		AUTO_LOCK( m_bboxCacheMutex );
		for ( int i = m_bboxCache.Count() - 1; i >= 0; --i )
		{
			if ( m_bboxCache[i].pCollide == pCollide )
				return;	// cached, shared, never freed (IVP behavior)
		}
	}
	{
		AUTO_LOCK( m_sphereCacheMutex );
		if ( m_sphereCache.Find( pCollide ) >= 0 )
			return;
	}
	delete pCollide;
}

//-----------------------------------------------------------------------------
// Serialization
//-----------------------------------------------------------------------------
int CJoltCollision::CollideSize( CPhysCollide *pCollide )
{
	return JoltGetCollideSerializeSize( pCollide );
}

int CJoltCollision::CollideWrite( char *pDest, CPhysCollide *pCollide, bool bSwap )
{
	return JoltSerializeCollide( pCollide, pDest, bSwap );
}

CPhysCollide *CJoltCollision::UnserializeCollide( char *pBuffer, int size, int index )
{
	return JoltCreateCollideFromBuffer( pBuffer, (unsigned int)Max( size, 0 ), index, false );
}

//-----------------------------------------------------------------------------
// Queries
//-----------------------------------------------------------------------------
float CJoltCollision::CollideVolume( CPhysCollide *pCollide )
{
	return pCollide ? pCollide->GetVolume() : 0.0f;
}

float CJoltCollision::CollideSurfaceArea( CPhysCollide *pCollide )
{
	return pCollide ? pCollide->GetSurfaceArea() : 0.0f;
}

Vector CJoltCollision::CollideGetExtent( const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, const Vector &direction )
{
	if ( !pCollide )
		return collideOrigin;

	matrix3x4_t xform;
	AngleMatrix( collideAngles, collideOrigin, xform );

	if ( pCollide->m_modelType == JOLT_COLLIDE_BALL )
	{
		Vector dir = direction;
		VectorNormalize( dir );
		return collideOrigin + dir * pCollide->m_flSphereRadius;
	}

	Vector best = collideOrigin;
	float bestDot = -FLT_MAX;
	if ( pCollide->m_convexes.Count() )
	{
		for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
		{
			const CPhysConvex *pConvex = pCollide->m_convexes[i];
			for ( int v = 0; v < pConvex->m_verts.Count(); ++v )
			{
				Vector world;
				VectorTransform( pConvex->m_verts[v], xform, world );
				float d = DotProduct( world, direction );
				if ( d > bestDot )
				{
					bestDot = d;
					best = world;
				}
			}
		}
		return best;
	}

	ForEachShapeTriangle( pCollide->m_pBaseShape.GetPtr(), [&]( JPH::Vec3Arg a, JPH::Vec3Arg b, JPH::Vec3Arg c )
	{
		const JPH::Vec3 pts[3] = { a, b, c };
		for ( int k = 0; k < 3; ++k )
		{
			Vector world;
			VectorTransform( ToSource( pts[k] ), xform, world );
			float d = DotProduct( world, direction );
			if ( d > bestDot )
			{
				bestDot = d;
				best = world;
			}
		}
	} );
	return best;
}

void CJoltCollision::CollideGetAABB( Vector *pMins, Vector *pMaxs, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles )
{
	Vector mins( FLT_MAX, FLT_MAX, FLT_MAX ), maxs( -FLT_MAX, -FLT_MAX, -FLT_MAX );
	if ( !pCollide || !pCollide->m_pBaseShape )
	{
		if ( pMins ) *pMins = collideOrigin;
		if ( pMaxs ) *pMaxs = collideOrigin;
		return;
	}

	if ( pCollide->m_modelType == JOLT_COLLIDE_BALL )
	{
		const Vector r( pCollide->m_flSphereRadius, pCollide->m_flSphereRadius, pCollide->m_flSphereRadius );
		mins = collideOrigin - r;
		maxs = collideOrigin + r;
	}
	else if ( collideAngles == vec3_angle || pCollide->m_convexes.Count() == 0 )
	{
		// Exact for axis aligned queries: Jolt's local bounds are the tight
		// bounds of the hull points / compound tree root / mesh.
		const JPH::Shape *pShape = pCollide->m_pBaseShape.GetPtr();
		JPH::Mat44 xform = JoltCollideTransform( collideOrigin, collideAngles ) * JPH::Mat44::sTranslation( pShape->GetCenterOfMass() );
		JPH::AABox box = pShape->GetWorldSpaceBounds( xform, JPH::Vec3::sReplicate( 1.0f ) );
		JoltToSourceAABox( box, &mins, &maxs );
	}
	else
	{
		matrix3x4_t xform;
		AngleMatrix( collideAngles, collideOrigin, xform );
		for ( int i = 0; i < pCollide->m_convexes.Count(); ++i )
		{
			const CPhysConvex *pConvex = pCollide->m_convexes[i];
			for ( int v = 0; v < pConvex->m_verts.Count(); ++v )
			{
				Vector world;
				VectorTransform( pConvex->m_verts[v], xform, world );
				VectorMin( world, mins, mins );
				VectorMax( world, maxs, maxs );
			}
		}
	}

	if ( pMins ) *pMins = mins;
	if ( pMaxs ) *pMaxs = maxs;
}

void CJoltCollision::CollideGetMassCenter( CPhysCollide *pCollide, Vector *pOutMassCenter )
{
	if ( pOutMassCenter )
		*pOutMassCenter = pCollide ? pCollide->GetMassCenter() : vec3_origin;
}

void CJoltCollision::CollideSetMassCenter( CPhysCollide *pCollide, const Vector &massCenter )
{
	JoltEnsureInitialized();
	if ( pCollide )
		pCollide->SetMassCenter( massCenter );
}

Vector CJoltCollision::CollideGetOrthographicAreas( const CPhysCollide *pCollide )
{
	if ( !pCollide )
		return vec3_origin;
	return pCollide->m_orthoAreas;
}

void CJoltCollision::CollideSetOrthographicAreas( CPhysCollide *pCollide, const Vector &areas )
{
	if ( !pCollide )
		return;
	pCollide->m_orthoAreas = areas;
	if ( pCollide->m_serialized.Count() >= kVPHYOffsetDragAxisAreas + (int)sizeof( float ) * 3 )
	{
		float a[3] = { areas.x, areas.y, areas.z };
		memcpy( pCollide->m_serialized.Base() + kVPHYOffsetDragAxisAreas, a, sizeof( a ) );
	}
}

int CJoltCollision::CollideIndex( const CPhysCollide *pCollide )
{
	return pCollide ? pCollide->m_nVCollideIndex : 0;
}

CPhysCollide *CJoltCollision::BBoxToCollide( const Vector &mins, const Vector &maxs )
{
	// can't create a collision model for an empty box !
	if ( mins == maxs )
	{
		Assert( 0 );
		return nullptr;
	}

	AUTO_LOCK( m_bboxCacheMutex );
	for ( int i = m_bboxCache.Count() - 1; i >= 0; --i )
	{
		if ( m_bboxCache[i].mins == mins && m_bboxCache[i].maxs == maxs )
			return m_bboxCache[i].pCollide;
	}

	CPhysConvex *pConvex = BBoxToConvex( mins, maxs );
	if ( !pConvex )
		return nullptr;
	CPhysCollide *pCollide = ConvertConvexToCollide( &pConvex, 1 );
	if ( !pCollide )
		return nullptr;

	BBoxCacheEntry_t entry;
	entry.mins = mins;
	entry.maxs = maxs;
	entry.pCollide = pCollide;
	m_bboxCache.AddToTail( entry );
	return pCollide;
}

int CJoltCollision::GetConvexesUsedInCollideable( const CPhysCollide *pCollideable, CPhysConvex **pOutputArray, int iOutputArrayLimit )
{
	if ( !pCollideable || !pOutputArray )
		return 0;
	int count = Min( pCollideable->m_convexes.Count(), iOutputArrayLimit );
	for ( int i = 0; i < count; ++i )
		pOutputArray[i] = pCollideable->m_convexes[i];
	return count;
}

//-----------------------------------------------------------------------------
// VCollide
//-----------------------------------------------------------------------------
void CJoltCollision::VCollideLoad( vcollide_t *pOutput, int solidCount, const char *pBuffer, int bufferSize, bool swap )
{
	JoltEnsureInitialized();
	memset( pOutput, 0, sizeof( *pOutput ) );
	if ( solidCount <= 0 || !pBuffer )
		return;

	int position = 0;
	pOutput->solidCount = solidCount;
	pOutput->solids = new CPhysCollide *[solidCount];

	for ( int i = 0; i < solidCount; i++ )
	{
		pOutput->solids[i] = nullptr;
		if ( position + (int)sizeof( int ) > bufferSize )
			continue;
		int size;
		memcpy( &size, pBuffer + position, sizeof( int ) );
		position += sizeof( int );
		if ( size < 0 || position + size > bufferSize )
		{
			position = bufferSize;
			continue;
		}
		pOutput->solids[i] = JoltCreateCollideFromBuffer( pBuffer + position, (unsigned int)size, i, swap );
		position += size;
	}

	pOutput->isPacked = false;
	int keySize = Max( bufferSize - position, 0 );
	pOutput->pKeyValues = new char[keySize + 1];
	if ( keySize )
		memcpy( pOutput->pKeyValues, pBuffer + position, keySize );
	pOutput->pKeyValues[keySize] = 0;
	pOutput->descSize = 0;
}

void CJoltCollision::VCollideUnload( vcollide_t *pVCollide )
{
	if ( !pVCollide )
		return;
	for ( int i = 0; i < pVCollide->solidCount; i++ )
	{
		DestroyCollide( pVCollide->solids[i] );
	}
	delete[] pVCollide->solids;
	delete[] pVCollide->pKeyValues;
	memset( pVCollide, 0, sizeof( *pVCollide ) );
}

IVPhysicsKeyParser *CJoltCollision::VPhysicsKeyParserCreate( const char *pKeyData )
{
	return CreateVPhysicsKeyParser( pKeyData );
}

void CJoltCollision::VPhysicsKeyParserDestroy( IVPhysicsKeyParser *pParser )
{
	DestroyVPhysicsKeyParser( pParser );
}

//-----------------------------------------------------------------------------
// Debug mesh / query model
//-----------------------------------------------------------------------------
int CJoltCollision::CreateDebugMesh( CPhysCollide const *pCollisionModel, Vector **outVerts )
{
	*outVerts = nullptr;
	if ( !pCollisionModel )
		return 0;

	if ( pCollisionModel->m_convexes.Count() )
	{
		int vertCount = 0;
		for ( int i = 0; i < pCollisionModel->m_convexes.Count(); ++i )
			vertCount += ( pCollisionModel->m_convexes[i]->m_triangles.Count() / 3 ) * 3;
		if ( !vertCount )
			return 0;

		Vector *verts = new Vector[vertCount];
		int vertIndex = 0;
		for ( int i = 0; i < pCollisionModel->m_convexes.Count(); ++i )
		{
			const CPhysConvex *pConvex = pCollisionModel->m_convexes[i];
			const int triCount = pConvex->m_triangles.Count() / 3;
			for ( int t = 0; t < triCount; ++t )
			{
				// IVP emitted the edges in reverse order (k = 2..0)
				for ( int k = 2; k >= 0; --k )
					verts[vertIndex++] = pConvex->m_verts[pConvex->m_triangles[t * 3 + k]];
			}
		}
		*outVerts = verts;
		return vertCount;
	}

	// Ball / virtual mesh: triangulate the Jolt shape.
	CUtlVector<Vector> tmp;
	ForEachShapeTriangle( pCollisionModel->m_pBaseShape.GetPtr(), [&]( JPH::Vec3Arg a, JPH::Vec3Arg b, JPH::Vec3Arg c )
	{
		// Jolt is CCW, emit in the reversed (IVP debug mesh) order
		tmp.AddToTail( ToSource( c ) );
		tmp.AddToTail( ToSource( b ) );
		tmp.AddToTail( ToSource( a ) );
	} );
	if ( !tmp.Count() )
		return 0;
	Vector *verts = new Vector[tmp.Count()];
	memcpy( verts, tmp.Base(), tmp.Count() * sizeof( Vector ) );
	*outVerts = verts;
	return tmp.Count();
}

void CJoltCollision::DestroyDebugMesh( int vertCount, Vector *outVerts )
{
	delete[] outVerts;
}

ICollisionQuery *CJoltCollision::CreateQueryModel( CPhysCollide *pCollide )
{
	JoltEnsureInitialized();
	return new CJoltCollisionQuery( pCollide );
}

void CJoltCollision::DestroyQueryModel( ICollisionQuery *pQuery )
{
	if ( !pQuery )
		return;
	CJoltCollisionQuery *pJoltQuery = static_cast<CJoltCollisionQuery *>( pQuery );
	pJoltQuery->ApplyChanges();
	delete pJoltQuery;
}

IPhysicsCollision *CJoltCollision::ThreadContextCreate( void )
{
	return this;
}

void CJoltCollision::ThreadContextDestroy( IPhysicsCollision *pThreadContex )
{
}

//-----------------------------------------------------------------------------
// Misc
//-----------------------------------------------------------------------------
bool CJoltCollision::GetBBoxCacheSize( int *pCachedSize, int *pCachedCount )
{
	AUTO_LOCK( m_bboxCacheMutex );
	int size = 0;
	for ( int i = 0; i < m_bboxCache.Count(); ++i )
	{
		const CPhysCollide *pCollide = m_bboxCache[i].pCollide;
		size += (int)sizeof( CPhysCollide );
		if ( pCollide->m_pShape )
			size += (int)pCollide->m_pShape->GetStats().mSizeBytes;
	}
	if ( pCachedSize )
		*pCachedSize = size;
	if ( pCachedCount )
		*pCachedCount = m_bboxCache.Count();
	return true;
}

CPolyhedron *CJoltCollision::PolyhedronFromConvex( CPhysConvex * const pConvex, bool bUseTempPolyhedron )
{
	if ( !pConvex )
		return nullptr;
	const int triCount = pConvex->m_triangles.Count() / 3;
	if ( triCount <= 0 )
		return nullptr;

	// compact the used vertices
	CUtlVector<int> remap;
	remap.SetCount( pConvex->m_verts.Count() );
	for ( int i = 0; i < remap.Count(); ++i )
		remap[i] = -1;
	CUtlVector<int> usedVerts;
	for ( int i = 0; i < triCount * 3; ++i )
	{
		int v = pConvex->m_triangles[i];
		if ( remap[v] < 0 )
			remap[v] = usedVerts.AddToTail( v );
	}

	// Polygons use IVP's reversed point order (tri[2], tri[1], tri[0]).
	struct line_t { unsigned short a, b; };
	CUtlVector<line_t> lines;
	std::unordered_map<uint32, int> lineMap;
	CUtlVector<int> polyPoints;
	polyPoints.SetCount( triCount * 3 );
	for ( int t = 0; t < triCount; ++t )
	{
		for ( int k = 0; k < 3; ++k )
			polyPoints[t * 3 + k] = remap[pConvex->m_triangles[t * 3 + ( 2 - k )]];
		for ( int k = 0; k < 3; ++k )
		{
			int p = polyPoints[t * 3 + k], q = polyPoints[t * 3 + ( k + 1 ) % 3];
			uint32 key = ( (uint32)Min( p, q ) << 16 ) | (uint32)Max( p, q );
			if ( lineMap.find( key ) == lineMap.end() )
			{
				line_t line = { (unsigned short)Min( p, q ), (unsigned short)Max( p, q ) };
				lineMap[key] = lines.AddToTail( line );
			}
		}
	}

	if ( usedVerts.Count() > 0xFFFF || lines.Count() > 0xFFFF || triCount * 3 > 0xFFFF )
		return nullptr;

	CPolyhedron *pReturn;
	if ( bUseTempPolyhedron )
		pReturn = GetTempPolyhedron( (unsigned short)usedVerts.Count(), (unsigned short)lines.Count(), (unsigned short)( triCount * 3 ), (unsigned short)triCount );
	else
		pReturn = CPolyhedron_AllocByNew::Allocate( (unsigned short)usedVerts.Count(), (unsigned short)lines.Count(), (unsigned short)( triCount * 3 ), (unsigned short)triCount );
	if ( !pReturn )
		return nullptr;

	for ( int i = 0; i < usedVerts.Count(); ++i )
		pReturn->pVertices[i] = pConvex->m_verts[usedVerts[i]];
	for ( int i = 0; i < lines.Count(); ++i )
	{
		pReturn->pLines[i].iPointIndices[0] = lines[i].a;
		pReturn->pLines[i].iPointIndices[1] = lines[i].b;
	}
	for ( int t = 0; t < triCount; ++t )
	{
		Polyhedron_IndexedPolygon_t &poly = pReturn->pPolygons[t];
		poly.iFirstIndex = (unsigned short)( t * 3 );
		poly.iIndexCount = 3;
		const Vector &p1 = pReturn->pVertices[polyPoints[t * 3 + 0]];
		const Vector &p2 = pReturn->pVertices[polyPoints[t * 3 + 1]];
		const Vector &p3 = pReturn->pVertices[polyPoints[t * 3 + 2]];
		poly.polyNormal = CrossProduct( p3 - p1, p2 - p1 );
		poly.polyNormal.NormalizeInPlace();

		for ( int k = 0; k < 3; ++k )
		{
			int p = polyPoints[t * 3 + k], q = polyPoints[t * 3 + ( k + 1 ) % 3];
			uint32 key = ( (uint32)Min( p, q ) << 16 ) | (uint32)Max( p, q );
			int lineIndex = lineMap[key];
			Polyhedron_IndexedLineReference_t &ref = pReturn->pIndices[t * 3 + k];
			ref.iLineIndex = (unsigned short)lineIndex;
			ref.iEndPointIndex = ( lines[lineIndex].b == q ) ? 1 : 0;
		}
	}
	return pReturn;
}

void CJoltCollision::OutputDebugInfo( const CPhysCollide *pCollide )
{
	if ( !pCollide )
		return;
	const char *pType = "Compact Surface";
	if ( pCollide->m_modelType == JOLT_COLLIDE_BALL )
		pType = "Sphere";
	else if ( pCollide->IsVirtualMesh() )
		pType = "Virtual Mesh";
	else if ( JoltIsSoupCollide( pCollide ) )
		pType = "Mesh (polysoup)";
	Msg( "CollisionModel: %s: %d convex pieces, %s (Jolt)\n", pType, pCollide->m_convexes.Count(),
		pCollide->m_pShape != pCollide->m_pBaseShape ? "mass center offset" : "natural mass center" );
}

unsigned int CJoltCollision::ReadStat( int statID )
{
	return 0;
}

//-----------------------------------------------------------------------------
// Sphere collide (CreateSphereObject)
//-----------------------------------------------------------------------------
CPhysCollide *CJoltCollision::CreateSphereCollide( float radiusInches )
{
	JoltEnsureInitialized();
	radiusInches = Max( radiusInches, 0.01f );

	AUTO_LOCK( m_sphereCacheMutex );
	for ( int i = 0; i < m_sphereCache.Count(); ++i )
	{
		if ( m_sphereCache[i]->m_flSphereRadius == radiusInches )
			return m_sphereCache[i];
	}

	CPhysCollide *pCollide = new CPhysCollide;
	pCollide->m_modelType = JOLT_COLLIDE_BALL;
	pCollide->m_flSphereRadius = radiusInches;
	pCollide->m_pBaseShape = new JPH::SphereShape( SourceToJoltDistance( radiusInches ) );
	pCollide->m_pShape = pCollide->m_pBaseShape;
	const float r = SourceToJoltDistance( radiusInches );
	const float unitInertia = 0.4f * r * r;
	pCollide->m_rotationInertia.Init( unitInertia, unitInertia, unitInertia );
	m_sphereCache.AddToTail( pCollide );
	return pCollide;
}
