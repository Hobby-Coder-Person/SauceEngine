//=============================================================================
// vphysics_jolt - surface property database (IPhysicsSurfaceProps,
// "VPhysicsSurfaceProps001"). IVP-free port of vphysics/physics_material.cpp:
// same parse rules, same index layout (reserved $MATERIAL_INDEX_SHADOW slot
// appended after the first file), same 7-bit world material remap table.
//
// Each surface also owns a CJoltPhysicsMaterial (JPH::PhysicsMaterial
// carrying the surface index) used on MeshShape triangles / convex sub-shapes.
//=============================================================================

#include "jolt_internal.h"
#include "filesystem_helpers.h"

namespace
{
	const int kMaxKeyValue = 1024;

	// Index of "default", cached at parse time (main thread) so lookups made
	// from Jolt worker threads (contact listener -> GetCombinedFriction ->
	// GetPhysicsProperties) never touch the symbol table. 0 until parsed,
	// which is IVP's documented fallback ("Zero is always the default").
	int s_defaultSurfaceIndex = 0;

	// vphysics/vcollide_parse.cpp ParseKeyvalue (local copy; that one is not
	// part of the vphysics_jolt shared contract).
	const char *SurfParseKeyvalue( const char *pBuffer, char ( &key )[kMaxKeyValue], char ( &value )[kMaxKeyValue] )
	{
		// Make sure value is always null-terminated.
		value[0] = 0;
		pBuffer = ParseFile( pBuffer, key, nullptr );

		// no value on a close brace
		if ( key[0] == '}' && key[1] == 0 )
		{
			value[0] = 0;
			return pBuffer;
		}

		Q_strlower( key );
		pBuffer = ParseFile( pBuffer, value, nullptr );
		Q_strlower( value );
		return pBuffer;
	}
}

// Singleton database object
CJoltSurfaceProps g_JoltSurfaceProps;
EXPOSE_SINGLE_INTERFACE_GLOBALVAR( CJoltSurfaceProps, IPhysicsSurfaceProps, VPHYSICS_SURFACEPROPS_INTERFACE_VERSION, g_JoltSurfaceProps );

//-----------------------------------------------------------------------------
// CJoltPhysicsMaterial
//-----------------------------------------------------------------------------
const char *CJoltPhysicsMaterial::GetDebugName() const
{
	const char *pName = g_JoltSurfaceProps.GetPropName( m_surfaceIndex );
	return pName ? pName : "default";
}

//-----------------------------------------------------------------------------
// CJoltSurfaceProps
//-----------------------------------------------------------------------------
CJoltSurfaceProps::CJoltSurfaceProps() : m_strings( 0, 32, true ), m_fileList( 8, 8 )
{
	// Force index 0 to be the empty string. Allows game code to check for zero,
	// but still resolve to a string.
	m_strings.AddString( "" );
	m_init = false;
	m_shadowFallback = 0;
	for ( int i = 0; i < ARRAYSIZE( m_worldMaterialMap ); i++ )
		m_worldMaterialMap[i] = (unsigned short)i;
}

CJoltSurfaceProps::~CJoltSurfaceProps()
{
	// Surface_t::m_pMaterial refs are released by CUtlVector's destructor.
	// Shapes still referencing a material keep it alive through their own Ref.
}

int CJoltSurfaceProps::SurfacePropCount( void ) const
{
	return m_props.Count();
}

// Add the filename to a list to make sure each file is only processed once
bool CJoltSurfaceProps::AddFileToDatabase( const char *pFilename )
{
	CUtlSymbol id = m_strings.AddString( pFilename );
	for ( int i = 0; i < m_fileList.Count(); i++ )
	{
		if ( m_fileList[i] == id )
			return false;
	}
	m_fileList.AddToTail( id );
	return true;
}

int CJoltSurfaceProps::GetSurfaceIndex( const char *pPropertyName ) const
{
	if ( !pPropertyName )
		return -1;

	if ( pPropertyName[0] == '$' )
	{
		int index = GetReservedSurfaceIndex( pPropertyName );
		if ( index >= 0 )
			return index;
	}

	CUtlSymbol id = m_strings.Find( pPropertyName );
	if ( id.IsValid() )
	{
		// Symbol compare is cheap; the list is ~100 entries.
		for ( int i = 0; i < m_props.Count(); i++ )
		{
			if ( m_props[i].m_name == id )
				return i;
		}
	}
	return -1;
}

const char *CJoltSurfaceProps::GetPropName( int surfaceDataIndex ) const
{
	const Surface_t *pSurface = GetInternalSurface( surfaceDataIndex );
	if ( pSurface )
		return GetNameString( pSurface->m_name );
	return nullptr;
}

CJoltSurfaceProps::Surface_t *CJoltSurfaceProps::GetInternalSurface( int materialIndex )
{
	if ( IsReservedMaterialIndex( materialIndex ) )
		materialIndex = GetReservedFallBack( materialIndex );
	if ( materialIndex < 0 || materialIndex > m_props.Count() - 1 )
		return nullptr;
	return &m_props[materialIndex];
}

// this function is actually const except for the return type, so this is safe
const CJoltSurfaceProps::Surface_t *CJoltSurfaceProps::GetInternalSurface( int materialIndex ) const
{
	return const_cast<CJoltSurfaceProps *>( this )->GetInternalSurface( materialIndex );
}

void CJoltSurfaceProps::GetPhysicsProperties( int materialIndex, float *density, float *thickness, float *friction, float *elasticity ) const
{
	const Surface_t *pSurface = GetInternalSurface( materialIndex );
	if ( !pSurface )
	{
		// Thread safe: no symbol-table lookup here (see s_defaultSurfaceIndex).
		pSurface = GetInternalSurface( s_defaultSurfaceIndex );
		Assert( pSurface || !m_props.Count() );
	}
	if ( pSurface )
	{
		if ( friction )
			*friction = (float)pSurface->data.physics.friction;
		if ( elasticity )
			*elasticity = (float)pSurface->data.physics.elasticity;
		if ( density )
			*density = pSurface->data.physics.density;
		if ( thickness )
			*thickness = pSurface->data.physics.thickness;
	}
}

void CJoltSurfaceProps::GetPhysicsParameters( int surfaceDataIndex, surfacephysicsparams_t *pParamsOut ) const
{
	if ( !pParamsOut )
		return;
	const Surface_t *pSurface = GetInternalSurface( surfaceDataIndex );
	if ( pSurface )
		*pParamsOut = pSurface->data.physics;
}

surfacedata_t *CJoltSurfaceProps::GetSurfaceData( int materialIndex )
{
	Surface_t *pSurface = GetInternalSurface( materialIndex );
	if ( !pSurface )
		pSurface = GetInternalSurface( 0 );	// Zero is always the "default" property

	Assert( pSurface );
	if ( !pSurface )
	{
		// Nothing parsed yet: hand out a zeroed record rather than crash.
		static surfacedata_t s_empty;
		return &s_empty;
	}
	return &pSurface->data;
}

const char *CJoltSurfaceProps::GetString( unsigned short stringTableIndex ) const
{
	return m_strings.String( stringTableIndex );
}

bool CJoltSurfaceProps::IsReservedMaterialIndex( int materialIndex ) const
{
	return materialIndex > 127;
}

const char *CJoltSurfaceProps::GetReservedMaterialName( int materialIndex ) const
{
	// NOTE: All of these must start with '$'
	switch ( materialIndex )
	{
	case MATERIAL_INDEX_SHADOW:
		return "$MATERIAL_INDEX_SHADOW";
	}
	return nullptr;
}

int CJoltSurfaceProps::GetReservedSurfaceIndex( const char *pPropertyName ) const
{
	if ( !Q_stricmp( pPropertyName, "$MATERIAL_INDEX_SHADOW" ) )
		return MATERIAL_INDEX_SHADOW;
	return -1;
}

int CJoltSurfaceProps::GetReservedFallBack( int materialIndex ) const
{
	switch ( materialIndex )
	{
	case MATERIAL_INDEX_SHADOW:
		return m_shadowFallback;
	}
	return 0;
}

void CJoltSurfaceProps::CopyPhysicsProperties( Surface_t *pOut, int baseIndex )
{
	const Surface_t *pSurface = GetInternalSurface( baseIndex );
	if ( pSurface )
		pOut->data = pSurface->data;
}

int CJoltSurfaceProps::ParseSurfaceData( const char *pFileName, const char *pTextfile )
{
	if ( !pFileName || !pTextfile )
		return m_props.Count();

	if ( !AddFileToDatabase( pFileName ) )
		return 0;

	// CJoltPhysicsMaterial uses the Jolt allocator (JPH_OVERRIDE_NEW_DELETE).
	JoltEnsureInitialized();

	const char *pText = pTextfile;
	do
	{
		char key[kMaxKeyValue], value[kMaxKeyValue];

		pText = SurfParseKeyvalue( pText, key, value );
		if ( !strcmp( value, "{" ) )
		{
			Surface_t prop;
			memset( &prop.data, 0, sizeof( prop.data ) );
			prop.m_pad = 0;
			prop.m_name = m_strings.AddString( key );
			int baseMaterial = GetSurfaceIndex( key );
			if ( baseMaterial < 0 )
				baseMaterial = GetSurfaceIndex( "default" );

			CopyPhysicsProperties( &prop, baseMaterial );

			do
			{
				pText = SurfParseKeyvalue( pText, key, value );
				if ( !Q_stricmp( key, "}" ) )
				{
					// already in the database, don't add again, override values instead
					const char *pOverride = m_strings.String( prop.m_name );
					int propIndex = GetSurfaceIndex( pOverride );
					if ( propIndex >= 0 )
					{
						Surface_t *pSurface = GetInternalSurface( propIndex );
						pSurface->data = prop.data;
						break;
					}

					prop.m_pMaterial = new CJoltPhysicsMaterial( m_props.Count() );
					m_props.AddToTail( prop );
					break;
				}
				else if ( !Q_stricmp( key, "base" ) )
				{
					baseMaterial = GetSurfaceIndex( value );
					CopyPhysicsProperties( &prop, baseMaterial );
				}
				else if ( !Q_stricmp( key, "thickness" ) )
				{
					prop.data.physics.thickness = atof( value );
				}
				else if ( !Q_stricmp( key, "density" ) )
				{
					prop.data.physics.density = atof( value );
				}
				else if ( !Q_stricmp( key, "elasticity" ) )
				{
					prop.data.physics.elasticity = atof( value );
				}
				else if ( !Q_stricmp( key, "friction" ) )
				{
					prop.data.physics.friction = atof( value );
				}
				else if ( !Q_stricmp( key, "maxspeedfactor" ) )
				{
					prop.data.game.maxSpeedFactor = atof( value );
				}
				else if ( !Q_stricmp( key, "jumpfactor" ) )
				{
					prop.data.game.jumpFactor = atof( value );
				}
				else if ( !Q_stricmp( key, "climbable" ) )
				{
					prop.data.game.climbable = atoi( value );
				}
				// audio parameters
				else if ( !Q_stricmp( key, "audioReflectivity" ) )
				{
					prop.data.audio.reflectivity = atof( value );
				}
				else if ( !Q_stricmp( key, "audioHardnessFactor" ) )
				{
					prop.data.audio.hardnessFactor = atof( value );
				}
				else if ( !Q_stricmp( key, "audioHardMinVelocity" ) )
				{
					prop.data.audio.hardVelocityThreshold = atof( value );
				}
				else if ( !Q_stricmp( key, "audioRoughnessFactor" ) )
				{
					prop.data.audio.roughnessFactor = atof( value );
				}
				else if ( !Q_stricmp( key, "scrapeRoughThreshold" ) )
				{
					prop.data.audio.roughThreshold = atof( value );
				}
				else if ( !Q_stricmp( key, "impactHardThreshold" ) )
				{
					prop.data.audio.hardThreshold = atof( value );
				}
				// sound names
				else if ( !Q_stricmp( key, "stepleft" ) )
				{
					prop.data.sounds.stepleft = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "stepright" ) )
				{
					prop.data.sounds.stepright = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "impactsoft" ) )
				{
					prop.data.sounds.impactSoft = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "impacthard" ) )
				{
					prop.data.sounds.impactHard = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "scrapesmooth" ) )
				{
					prop.data.sounds.scrapeSmooth = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "scraperough" ) )
				{
					prop.data.sounds.scrapeRough = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "bulletimpact" ) )
				{
					prop.data.sounds.bulletImpact = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "break" ) )
				{
					prop.data.sounds.breakSound = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "strain" ) )
				{
					prop.data.sounds.strainSound = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "rolling" ) )
				{
					prop.data.sounds.rolling = m_strings.AddString( value );
				}
				else if ( !Q_stricmp( key, "gamematerial" ) )
				{
					if ( strlen( value ) == 1 && !V_isdigit( value[0] ) )
						prop.data.game.material = toupper( value[0] );
					else
						prop.data.game.material = atoi( value );
				}
				else if ( !Q_stricmp( key, "dampening" ) )
				{
					prop.data.physics.dampening = atof( value );
				}
				else
				{
					// force a breakpoint
					AssertMsg2( 0, "Bad surfaceprop key %s (%s)\n", key, value );
				}
			} while ( pText );
		}
	} while ( pText );

	{
		const int defaultIndex = GetSurfaceIndex( "default" );
		s_defaultSurfaceIndex = ( defaultIndex >= 0 ) ? defaultIndex : 0;
	}

	if ( !m_init )
	{
		m_init = true;
		// AddReservedMaterials
		Surface_t prop;
		int baseMaterial = GetSurfaceIndex( "default" );
		memset( &prop.data, 0, sizeof( prop.data ) );
		prop.m_pad = 0;
		prop.m_name = m_strings.AddString( GetReservedMaterialName( MATERIAL_INDEX_SHADOW ) );
		CopyPhysicsProperties( &prop, baseMaterial );
		prop.data.physics.elasticity = 1e-3f;
		prop.data.physics.friction = 0.8f;
		prop.m_pMaterial = new CJoltPhysicsMaterial( m_props.Count() );
		m_shadowFallback = m_props.AddToTail( prop );
	}
	return m_props.Count();
}

void CJoltSurfaceProps::SetWorldMaterialIndexTable( int *pMapArray, int mapSize )
{
	if ( !pMapArray )
		return;
	// ??? just ignore any extra bits
	if ( mapSize > 128 )
		mapSize = 128;
	for ( int i = 0; i < mapSize; i++ )
		m_worldMaterialMap[i] = (unsigned short)pMapArray[i];
}

int CJoltSurfaceProps::RemapWorldMaterialIndex( int materialIndex7bits ) const
{
	if ( materialIndex7bits < 0 || materialIndex7bits > 127 )
		return materialIndex7bits;
	return m_worldMaterialMap[materialIndex7bits];
}

const CJoltPhysicsMaterial *CJoltSurfaceProps::GetJoltMaterial( int surfaceIndex ) const
{
	const Surface_t *pSurface = GetInternalSurface( surfaceIndex );
	if ( !pSurface || !pSurface->m_pMaterial )
		pSurface = GetInternalSurface( 0 );
	if ( pSurface && pSurface->m_pMaterial )
		return pSurface->m_pMaterial.GetPtr();

	// Nothing parsed yet (tools): one shared fallback carrying index 0. Never freed.
	// C++11 magic static: thread-safe one-time init (may be reached from workers).
	static CJoltPhysicsMaterial *const s_pFallback = []()
	{
		JoltEnsureInitialized();
		CJoltPhysicsMaterial *pMaterial = new CJoltPhysicsMaterial( 0 );
		pMaterial->AddRef();
		return pMaterial;
	}();
	return s_pFallback;
}

// IVP_Material_Manager: product of both materials, clamped to [0,1].
float CJoltSurfaceProps::GetCombinedFriction( int surface0, int surface1 ) const
{
	float f0 = 1.0f, f1 = 1.0f;
	GetPhysicsProperties( surface0, nullptr, nullptr, &f0, nullptr );
	GetPhysicsProperties( surface1, nullptr, nullptr, &f1, nullptr );
	return clamp( f0 * f1, 0.0f, 1.0f );
}

float CJoltSurfaceProps::GetCombinedElasticity( int surface0, int surface1 ) const
{
	float e0 = 0.0f, e1 = 0.0f;
	GetPhysicsProperties( surface0, nullptr, nullptr, nullptr, &e0 );
	GetPhysicsProperties( surface1, nullptr, nullptr, nullptr, &e1 );
	return clamp( e0 * e1, 0.0f, 1.0f );
}
