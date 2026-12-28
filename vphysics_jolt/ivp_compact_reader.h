//=============================================================================
// vphysics_jolt - IVP compact surface (.phy / BSP physics lump) binary layout,
// reader and writer, plus the internal helpers shared by the collision group
// (physics_collide.cpp, ivp_compact_reader.cpp, physics_trace.cpp,
// virtual_mesh.cpp).
//
// The IVP structures are re-declared here as plain PODs (no IVP headers are
// on the include path of this module). Bitfields are decoded with explicit
// shifts so the layout does not depend on compiler bitfield ordering. Values
// match a little-endian IVP build (MSVC/GCC lay the first bitfield member in
// the least significant bits):
//
//   IVP_Compact_Surface (48 bytes)
//     float mass_center[3], rotation_inertia[3], upper_limit_radius
//     uint32 { max_factor_surface_deviation:8, byte_size:24 (signed) }
//     int offset_ledgetree_root, dummy[3]   (dummy[0] = vcollide index,
//                                            dummy[2] = 'IVPS' / 0 / 'MOPP')
//   IVP_Compact_Ledge (16 bytes)
//     int c_point_offset (from the ledge), int client_data / ledgetree offset
//     uint32 { has_children:2, is_compact:2, dummy:4, size_div_16:24 }
//     short n_triangles, short for_future_use
//   IVP_Compact_Triangle (16 bytes)
//     uint32 { tri_index:12, pierce_index:12, material_index:7, is_virtual:1 }
//     IVP_Compact_Edge c_three_edges[3]  (uint32 { start_point_index:16,
//                                          opposite_index:15 (signed, in
//                                          edge units), is_virtual:1 })
//   IVP_Compact_Poly_Point (16 bytes) float k[3], hesse_val
//   IVP_Compact_Ledgetree_Node (28 bytes)
//     int offset_right_node (0 = terminal), int offset_compact_ledge,
//     float center[3], float radius, uchar box_sizes[3], uchar free_0
//
// Edge order 0,1,2 of an IVP triangle is counter clockwise seen from outside.
// CPhysConvex::m_triangles keeps that order (convert.h: the IVP<->Source axis
// map is a proper rotation, so winding is preserved).
//=============================================================================

#ifndef VPHYSICS_JOLT_IVP_COMPACT_READER_H
#define VPHYSICS_JOLT_IVP_COMPACT_READER_H
#ifdef _WIN32
#pragma once
#endif

#include "jolt_internal.h"

//-----------------------------------------------------------------------------
// Raw layouts
//-----------------------------------------------------------------------------
struct ivpcompactsurface_t
{
	float	mass_center[3];
	float	rotation_inertia[3];
	float	upper_limit_radius;
	uint32	sizeAndDeviation;		// max_factor_surface_deviation:8 | byte_size:24
	int32	offset_ledgetree_root;
	int32	dummy[3];

	int		GetByteSize() const			{ return (int32)sizeAndDeviation >> 8; }
	int		GetMaxDeviation() const		{ return (int)( sizeAndDeviation & 0xFF ); }
	void	SetSizeAndDeviation( int byteSize, int dev ) { sizeAndDeviation = ( (uint32)byteSize << 8 ) | ( (uint32)dev & 0xFF ); }
};

struct ivpcompactledge_t
{
	int32	c_point_offset;
	int32	client_data;
	uint32	flags;					// has_children:2 | is_compact:2 | dummy:4 | size_div_16:24
	int16	n_triangles;
	int16	for_future_use;

	bool	IsTerminal() const		{ return ( flags & 0x3 ) == 0; }
	int		GetSize() const			{ return (int)( flags >> 8 ) * 16; }
};

struct ivpcompacttriangle_t
{
	uint32	flags;					// tri_index:12 | pierce_index:12 | material_index:7 | is_virtual:1
	uint32	edges[3];				// start_point_index:16 | opposite_index:15 (signed) | is_virtual:1

	int		GetMaterialIndex() const		{ return (int)( ( flags >> 24 ) & 0x7F ); }
	static int EdgeStartPoint( uint32 e )	{ return (int)( e & 0xFFFF ); }
	static int EdgeOpposite( uint32 e )		{ int v = (int)( ( e >> 16 ) & 0x7FFF ); return ( v & 0x4000 ) ? v - 0x8000 : v; }
	static uint32 MakeEdge( int startPoint, int opposite ) { return ( (uint32)startPoint & 0xFFFF ) | ( ( (uint32)opposite & 0x7FFF ) << 16 ); }
	static uint32 MakeFlags( int triIndex, int pierceIndex, int material ) { return ( (uint32)triIndex & 0xFFF ) | ( ( (uint32)pierceIndex & 0xFFF ) << 12 ) | ( ( (uint32)material & 0x7F ) << 24 ); }
};

struct ivpcompactpolypoint_t
{
	float	k[3];
	float	hesse;
};

struct ivpcompactledgenode_t
{
	int32			offset_right_node;
	int32			offset_compact_ledge;
	float			center[3];
	float			radius;
	unsigned char	box_sizes[3];
	unsigned char	free_0;
};

// VPHY header that precedes each serialized solid (vphysics physcollideheader_t +
// compactsurfaceheader_t, 28 bytes).
struct joltcompactsurfaceheader_t
{
	int32	vphysicsID;
	int16	version;
	int16	modelType;
	int32	surfaceSize;
	float	dragAxisAreas[3];
	int32	axisMapSize;
};

static_assert( sizeof( ivpcompactsurface_t ) == 48, "IVP_Compact_Surface layout" );
static_assert( sizeof( ivpcompactledge_t ) == 16, "IVP_Compact_Ledge layout" );
static_assert( sizeof( ivpcompacttriangle_t ) == 16, "IVP_Compact_Triangle layout" );
static_assert( sizeof( ivpcompactpolypoint_t ) == 16, "IVP_Compact_Poly_Point layout" );
static_assert( sizeof( ivpcompactledgenode_t ) == 28, "IVP_Compact_Ledgetree_Node layout" );
static_assert( sizeof( joltcompactsurfaceheader_t ) == 28, "compactsurfaceheader_t layout" );

// Offsets inside a serialized VPHY blob (header + surface), used to patch the
// cached bytes in place (SetMassCenter / SetOrthographicAreas).
constexpr int kVPHYOffsetDragAxisAreas	= 12;
constexpr int kVPHYOffsetSurface		= (int)sizeof( joltcompactsurfaceheader_t );
constexpr int kVPHYOffsetMassCenter		= kVPHYOffsetSurface + 0;
constexpr int kVPHYOffsetDummy0			= kVPHYOffsetSurface + 36;

//-----------------------------------------------------------------------------
// ivp_compact_reader.cpp
//-----------------------------------------------------------------------------
// Parses one IVP compact surface (pSurface points at IVP_Compact_Surface) into
// pCollide: one owned CPhysConvex per terminal ledge (topology, materials and
// client data preserved), m_massCenter, m_rotationInertia. Does not build the
// Jolt shapes. Returns false on malformed data.
bool	IVPReadCompactSurface( const char *pSurface, int size, CPhysCollide *pCollide );

// Generates a fresh VPHY + IVP compact surface for a collide that has convexes
// (runtime built, or edited through ICollisionQuery). Returns false if the
// collide cannot be expressed (no convexes: ball / virtual mesh).
bool	IVPWriteCollide( const CPhysCollide *pCollide, CUtlVector<char> &out );

//-----------------------------------------------------------------------------
// physics_collide.cpp (shared helpers)
//-----------------------------------------------------------------------------
// Creates a convex from Jolt-space points (meters). The hull replaces the
// input: m_verts / m_triangles are the hull's (interior points removed).
// Flat input (3+ coplanar points) produces a two sided triangle / thin slab.
CPhysConvex	*JoltConvexFromJoltPoints( const JPH::Vec3 *pPoints, int count );

// Builds the Jolt shapes of many convexes (uses worker threads for large
// sets). Convexes that fail keep a null shape.
void		JoltBuildConvexShapes( CPhysConvex **ppConvexes, int count );

// (Re)builds pCollide->m_pBaseShape from m_convexes (single convex shape or a
// StaticCompoundShape whose sub-shape user data is the convex index), then
// applies m_massCenter (m_pShape). Soup collides rebuild their MeshShape.
bool		JoltBuildCollideShape( CPhysCollide *pCollide );

// Fallback for a loaded collide whose hulls all failed to build: replaces its
// convexes with one bounding box convex of their vertices (DevWarning) and
// rebuilds the shape. False when there is no geometry to bound.
bool		JoltFallbackToBoundingBox( CPhysCollide *pCollide, int index );

// Wraps m_pBaseShape in an OffsetCenterOfMassShape so that its COM equals
// m_massCenter (no wrapper when they already match).
void		JoltApplyMassCenter( CPhysCollide *pCollide );

// True for collides whose base shape is a MeshShape built from a polysoup.
bool		JoltIsSoupCollide( const CPhysCollide *pCollide );

// World transform (meters) of a collide placed at a Source origin/angles.
JPH::Mat44	JoltCollideTransform( const Vector &origin, const QAngle &angles );

// Contents of the leaf sub shape hit by a query (IConvexInfo or CONTENTS_SOLID).
unsigned int JoltContentsForSubShape( const JPH::Shape *pShape, const JPH::SubShapeID &id, IConvexInfo *pConvexInfo );

#endif // VPHYSICS_JOLT_IVP_COMPACT_READER_H
