//=============================================================================
// vphysics_jolt - virtual meshes (displacement / terrain collision).
//
// IVP pulled triangles lazily from IVirtualMeshEvent::GetTrianglesInSphere
// during collision detection. Jolt needs a shape up front, so we fetch the
// whole mesh once with GetVirtualMesh() and build a static MeshShape (Jolt's
// own BVH then gives the same locality). The packed hull cache (pHull) and
// buildOuterHull are not used. The surfacePropsIndex of the list is stored as
// the per triangle user data of the mesh.
//=============================================================================

#include "jolt_internal.h"
#include "ivp_compact_reader.h"

CPhysCollideVirtualMesh::CPhysCollideVirtualMesh( const virtualmeshparams_t &params ) : m_params( params )
{
	m_modelType = JOLT_COLLIDE_VIRTUAL;
}

CPhysCollideVirtualMesh::~CPhysCollideVirtualMesh()
{
}

bool CPhysCollideVirtualMesh::BuildShape()
{
	if ( !m_params.pMeshEventHandler )
		return false;

	// virtualmeshlist_t holds a MAX_VIRTUAL_TRIANGLES index array: keep it off the stack.
	virtualmeshlist_t *pList = new virtualmeshlist_t;
	memset( pList, 0, sizeof( *pList ) );
	m_params.pMeshEventHandler->GetVirtualMesh( m_params.userData, pList );

	const int triangleCount = Min( pList->triangleCount, MAX_VIRTUAL_TRIANGLES );
	if ( !pList->pVerts || pList->vertexCount <= 0 || triangleCount <= 0 )
	{
		delete pList;
		return false;
	}

	JPH::VertexList vertices;
	vertices.resize( pList->vertexCount );
	for ( int i = 0; i < pList->vertexCount; ++i )
		vertices[i] = SourceToJoltFloat3( pList->pVerts[i] );

	JPH::IndexedTriangleList triangles;
	triangles.reserve( triangleCount );
	const JPH::uint32 userData = (JPH::uint32)Max( pList->surfacePropsIndex, 0 );
	Vector centroid = vec3_origin;
	float totalArea = 0.0f;
	for ( int t = 0; t < triangleCount; ++t )
	{
		const int i0 = pList->indices[t * 3 + 0], i1 = pList->indices[t * 3 + 1], i2 = pList->indices[t * 3 + 2];
		if ( i0 >= pList->vertexCount || i1 >= pList->vertexCount || i2 >= pList->vertexCount )
			continue;
		// Source displacement triangles are clockwise seen from the walkable
		// side: CDispCollTri::CalcPlane (dispcoll_common.cpp) takes the normal as
		// (v2-v0) x (v1-v0). Jolt's front face is (v1-v0) x (v2-v0) and
		// SourceToJoltFloat3 keeps handedness, so swap i1/i2 to point up.
		triangles.push_back( JPH::IndexedTriangle( (JPH::uint32)i0, (JPH::uint32)i2, (JPH::uint32)i1, 0, userData ) );

		const Vector &a = pList->pVerts[i0], &b = pList->pVerts[i1], &c = pList->pVerts[i2];
		const float area = 0.5f * CrossProduct( b - a, c - a ).Length();
		centroid += ( a + b + c ) * ( area / 3.0f );
		totalArea += area;
	}
	delete pList;

	if ( triangles.empty() )
		return false;

	JPH::MeshShapeSettings settings( std::move( vertices ), std::move( triangles ) );
	settings.mPerTriangleUserData = true;
	JPH::ShapeSettings::ShapeResult result = settings.Create();
	if ( !result.IsValid() )
	{
		DevWarning( "vphysics_jolt: virtual mesh creation failed: %s\n", result.GetError().c_str() );
		return false;
	}

	m_pBaseShape = result.Get();
	m_pShape = m_pBaseShape;
	m_massCenter = totalArea > 0.0f ? centroid / totalArea : vec3_origin;
	m_flVolume = 0.0f;			// open surface
	m_flSurfaceArea = -1.0f;	// computed lazily from the mesh triangles
	return true;
}

CPhysCollide *CJoltCollision::CreateVirtualMesh( const virtualmeshparams_t &params )
{
	JoltEnsureInitialized();
	CPhysCollideVirtualMesh *pMesh = new CPhysCollideVirtualMesh( params );
	if ( !pMesh->BuildShape() )
	{
		// IVP still returned a (lazily empty) model; an empty shape keeps the
		// caller's bookkeeping identical and collides with nothing.
		pMesh->m_pBaseShape = new JPH::EmptyShape();
		pMesh->m_pShape = pMesh->m_pBaseShape;
	}
	return pMesh;
}

bool CJoltCollision::SupportsVirtualMesh()
{
	return true;
}
