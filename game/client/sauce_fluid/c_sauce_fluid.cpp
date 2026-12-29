//========= Sauce Engine ======================================================//
//
// Purpose: Splash fluid in the game client.
//
//          A box of MLS-MPM fluid (mpm_solver.cpp, ported from Splash) placed
//          in the world in front of the player. The box's grid cells are tested
//          against map geometry when it is spawned, so the water pools on
//          floors and stops at walls, and the local player pushes it around the
//          way the mouse does in Splash. It is drawn the way Splash's "particle"
//          mode draws it: lit spheres, here tinted by the map's lighting and
//          turning to foam with speed.
//
//          Client only (visual): every player sees their own fluid.
//
//          sauce_fluid_spawn [particles] [width] [height]   cells; see help
//          sauce_fluid_clear
//          sauce_fluid_stats
//
//=============================================================================//

#include "cbase.h"
#include "mpm_solver.h"
#include "igamesystem.h"
#include "view.h"
#include "materialsystem/imaterial.h"
#include "materialsystem/imaterialsystem.h"
#include "materialsystem/imesh.h"
#include "materialsystem/itexture.h"
#include "pixelwriter.h"
#include "vtf/vtf.h"
#include "engine/IEngineTrace.h"
#include "c_baseplayer.h"
#include "tier1/KeyValues.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

static ConVar sauce_fluid_cellsize( "sauce_fluid_cellsize", "4", FCVAR_ARCHIVE, "World units per fluid grid cell (set before sauce_fluid_spawn).", true, 1, true, 32 );
static ConVar sauce_fluid_radius( "sauce_fluid_radius", "0.75", FCVAR_ARCHIVE, "Drawn particle radius, in cells." );
static ConVar sauce_fluid_stiffness( "sauce_fluid_stiffness", "50", 0, "Splash: Tait stiffness." );
static ConVar sauce_fluid_restdensity( "sauce_fluid_restdensity", "3", 0, "Splash: rest density." );
static ConVar sauce_fluid_viscosity( "sauce_fluid_viscosity", "0.1", 0, "Splash: dynamic viscosity." );
static ConVar sauce_fluid_gravity( "sauce_fluid_gravity", "0.4", 0, "Splash: gravity in grid units." );
static ConVar sauce_fluid_dt( "sauce_fluid_dt", "0.4", 0, "Splash: time step per simulation step (maxDt)." );
static ConVar sauce_fluid_rate( "sauce_fluid_rate", "60", 0, "Simulation steps per second.", true, 10, true, 240 );
static ConVar sauce_fluid_push( "sauce_fluid_push", "0.6", 0, "How strongly the player pushes the fluid (0 = off)." );
static ConVar sauce_fluid_push_radius( "sauce_fluid_push_radius", "24", 0, "Player push radius, world units." );
static ConVar sauce_fluid_color( "sauce_fluid_color", "40 115 210", FCVAR_ARCHIVE, "Fluid colour (r g b)." );

static const char *kSphereTexture = "__sauce_fluid_sphere";

//-----------------------------------------------------------------------------
// Sphere impostor texture: lit sphere in RGB, disc in alpha (alpha-tested).
//-----------------------------------------------------------------------------
class CSauceFluidSphereRegen : public ITextureRegenerator
{
public:
	virtual void RegenerateTextureBits( ITexture *pTexture, IVTFTexture *pVTFTexture, Rect_t *pSubRect )
	{
		CPixelWriter writer;
		writer.SetPixelMemory( pVTFTexture->Format(), pVTFTexture->ImageData(), pVTFTexture->RowSizeInBytes( 0 ) );
		const int w = pVTFTexture->Width(), h = pVTFTexture->Height();
		Vector light( -0.4f, 0.5f, 0.77f );
		VectorNormalize( light );
		for ( int y = 0; y < h; ++y )
		{
			writer.Seek( 0, y );
			for ( int x = 0; x < w; ++x )
			{
				float u = ( ( x + 0.5f ) / w ) * 2.0f - 1.0f;
				float v = 1.0f - ( ( y + 0.5f ) / h ) * 2.0f;
				float r2 = u * u + v * v;
				if ( r2 > 1.0f )
				{
					writer.WritePixel( 0, 0, 0, 0 );
					continue;
				}
				Vector n( u, v, sqrtf( 1.0f - r2 ) );
				float diffuse = MAX( DotProduct( n, light ), 0.0f );
				Vector refl = 2.0f * n.z * n - Vector( 0, 0, 1 );
				float spec = powf( MAX( DotProduct( refl, light ), 0.0f ), 40.0f );
				float fresnel = powf( 1.0f - n.z, 3.0f );
				float c = 0.35f + 0.55f * diffuse + 0.25f * fresnel;
				int ci = (int)clamp( c * 255.0f + spec * 200.0f, 0.0f, 255.0f );
				writer.WritePixel( ci, ci, ci, 255 );
			}
		}
	}
	virtual void Release() {}
};
static CSauceFluidSphereRegen s_SphereRegen;

//-----------------------------------------------------------------------------
// The fluid: solver + renderable + per-frame update.
//-----------------------------------------------------------------------------
class CSauceFluid : public CDefaultClientRenderable, public CAutoGameSystemPerFrame
{
public:
	CSauceFluid() : CAutoGameSystemPerFrame( "CSauceFluid" ), m_bActive( false ), m_flAccum( 0 ), m_flCell( 4 ),
		m_pMaterial( NULL ), m_pTexture( NULL ), m_vecOrigin( vec3_origin ), m_vecSize( vec3_origin ), m_flDrawMs( 0 ) {}

	// CAutoGameSystemPerFrame
	virtual bool Init() { return true; }
	virtual void LevelShutdownPreEntity() { Remove(); }
	virtual void Shutdown() { Remove(); ReleaseMaterial(); }
	virtual void Update( float frametime );

	// IClientRenderable
	virtual const Vector &GetRenderOrigin() { return m_vecOrigin; }
	virtual const QAngle &GetRenderAngles() { return vec3_angle; }
	virtual const matrix3x4_t &RenderableToWorldTransform() { return m_Transform; }
	virtual bool ShouldDraw() { return m_bActive; }
	virtual bool IsTransparent() { return false; }
	virtual bool ShouldReceiveProjectedTextures( int flags ) { return false; }
	virtual void GetRenderBounds( Vector &mins, Vector &maxs ) { mins = vec3_origin; maxs = m_vecSize; }
	virtual int DrawModel( int flags );

	void Spawn( int nParticles, int nWidth, int nHeight );
	void Remove();
	void PrintStats();

private:
	inline Vector GridToWorld( const float *g ) const
	{
		// grid (x, y up, z) -> world (x, y, z up)
		return m_vecOrigin + Vector( g[0], g[2], g[1] ) * m_flCell;
	}
	inline void WorldToGrid( const Vector &w, float *g ) const
	{
		Vector d = ( w - m_vecOrigin ) / m_flCell;
		g[0] = d.x; g[1] = d.z; g[2] = d.y;
	}
	void EnsureMaterial();
	void ReleaseMaterial();

	CMPMSolver	m_Solver;
	bool		m_bActive;
	float		m_flAccum;
	float		m_flCell;
	IMaterial	*m_pMaterial;
	ITexture	*m_pTexture;
	Vector		m_vecOrigin;
	Vector		m_vecSize;
	matrix3x4_t	m_Transform;
	float		m_flDrawMs;
};

static CSauceFluid g_SauceFluid;

void CSauceFluid::EnsureMaterial()
{
	if ( m_pMaterial )
		return;
	m_pTexture = materials->CreateProceduralTexture( kSphereTexture, TEXTURE_GROUP_CLIENT_EFFECTS, 64, 64, IMAGE_FORMAT_RGBA8888,
		TEXTUREFLAGS_CLAMPS | TEXTUREFLAGS_CLAMPT | TEXTUREFLAGS_NOMIP | TEXTUREFLAGS_NOLOD | TEXTUREFLAGS_PROCEDURAL | TEXTUREFLAGS_SINGLECOPY );
	if ( m_pTexture )
	{
		m_pTexture->SetTextureRegenerator( &s_SphereRegen );
		m_pTexture->Download();
	}
	KeyValues *kv = new KeyValues( "UnlitGeneric" );
	kv->SetString( "$basetexture", kSphereTexture );
	kv->SetInt( "$vertexcolor", 1 );
	kv->SetInt( "$alphatest", 1 );
	kv->SetFloat( "$alphatestreference", 0.5f );
	kv->SetInt( "$nocull", 1 );
	m_pMaterial = materials->CreateMaterial( "__sauce_fluid", kv );
	if ( m_pMaterial )
		m_pMaterial->IncrementReferenceCount();
}

void CSauceFluid::ReleaseMaterial()
{
	if ( m_pMaterial )
	{
		m_pMaterial->DecrementReferenceCount();
		m_pMaterial = NULL;
	}
	if ( m_pTexture )
	{
		m_pTexture->SetTextureRegenerator( NULL );
		m_pTexture->DecrementReferenceCount();
		m_pTexture->DeleteIfUnreferenced();
		m_pTexture = NULL;
	}
}

void CSauceFluid::Remove()
{
	if ( m_hRenderHandle != INVALID_CLIENT_RENDER_HANDLE )
		ClientLeafSystem()->RemoveRenderable( m_hRenderHandle );
	m_bActive = false;
	m_Solver.Clear();
}

void CSauceFluid::Spawn( int nParticles, int nWidth, int nHeight )
{
	C_BasePlayer *pPlayer = C_BasePlayer::GetLocalPlayer();
	if ( !pPlayer )
	{
		Msg( "sauce_fluid_spawn: no map loaded\n" );
		return;
	}
	Remove();
	EnsureMaterial();

	m_flCell = sauce_fluid_cellsize.GetFloat();
	m_Solver.Init( nWidth, nHeight, nWidth );

	// Place the box in front of the player, its floor 3 cells below the
	// ground under the box centre (Splash keeps particles 3 cells off the walls).
	Vector fwd;
	AngleVectors( QAngle( 0, pPlayer->EyeAngles().y, 0 ), &fwd );
	const float half = nWidth * m_flCell * 0.5f;
	Vector center = pPlayer->GetAbsOrigin() + fwd * ( half + 32.0f ) + Vector( 0, 0, 32 );
	trace_t tr;
	UTIL_TraceLine( center, center - Vector( 0, 0, 4096 ), MASK_SOLID_BRUSHONLY, NULL, COLLISION_GROUP_NONE, &tr );
	float floorZ = tr.fraction < 1.0f ? tr.endpos.z : pPlayer->GetAbsOrigin().z;
	m_vecOrigin = Vector( center.x - half, center.y - half, floorZ - 3.0f * m_flCell );
	m_vecSize = Vector( nWidth, nWidth, nHeight ) * m_flCell;
	SetIdentityMatrix( m_Transform );
	MatrixSetColumn( m_vecOrigin, 3, m_Transform );

	// Mark cells inside map geometry solid.
	int nSolid = 0;
	for ( int x = 0; x < m_Solver.SizeX(); ++x )
	for ( int y = 0; y < m_Solver.SizeY(); ++y )
	for ( int z = 0; z < m_Solver.SizeZ(); ++z )
	{
		float g[3] = { x + 0.5f, y + 0.5f, z + 0.5f };
		int contents = enginetrace->GetPointContents( GridToWorld( g ) );
		if ( contents & ( CONTENTS_SOLID | CONTENTS_WINDOW | CONTENTS_GRATE ) )
		{
			m_Solver.SetSolid( x, y, z, true );
			++nSolid;
		}
	}

	// Splash's dam break: a block in one corner that collapses.
	float mins[3] = { nWidth * 0.25f, 3.0f, 3.0f };
	float maxs[3] = { nWidth - 4.0f, nHeight * 0.8f, nWidth * 0.5f };
	int nAdded = m_Solver.FillBlock( mins, maxs, nParticles );

	m_bActive = nAdded > 0;
	m_flAccum = 0;
	if ( m_bActive )
		ClientLeafSystem()->AddRenderable( this, RENDER_GROUP_OPAQUE_ENTITY );
	Msg( "Sauce fluid: %d particles, grid %dx%dx%d (%d solid cells), %.0f units per cell\n",
		nAdded, m_Solver.SizeX(), m_Solver.SizeY(), m_Solver.SizeZ(), nSolid, m_flCell );
}

void CSauceFluid::Update( float frametime )
{
	if ( !m_bActive || engine->IsPaused() || !engine->IsInGame() )
		return;

	MPMParams_t params;
	params.dt = sauce_fluid_dt.GetFloat();
	params.stiffness = sauce_fluid_stiffness.GetFloat();
	params.restDensity = sauce_fluid_restdensity.GetFloat();
	params.dynamicViscosity = sauce_fluid_viscosity.GetFloat();
	params.gravity = sauce_fluid_gravity.GetFloat();

	const float stepTime = 1.0f / sauce_fluid_rate.GetFloat();
	C_BasePlayer *pPlayer = C_BasePlayer::GetLocalPlayer();
	if ( pPlayer && sauce_fluid_push.GetFloat() > 0.0f )
	{
		// Splash pushes with the mouse; here the player's body does.
		params.pushActive = true;
		WorldToGrid( pPlayer->GetAbsOrigin() + Vector( 0, 0, 24 ), params.pushPos );
		// world units/s -> grid units per simulation time unit
		Vector vel = pPlayer->GetAbsVelocity() * ( stepTime / ( m_flCell * MAX( params.dt, 0.01f ) ) );
		params.pushVel[0] = vel.x; params.pushVel[1] = vel.z; params.pushVel[2] = vel.y;
		params.pushRadius = sauce_fluid_push_radius.GetFloat() / m_flCell;
		params.pushStrength = sauce_fluid_push.GetFloat();

		// The player's body as a solid cylinder (hull radius 16, 72 tall).
		params.obstacleActive = true;
		WorldToGrid( pPlayer->GetAbsOrigin(), params.obstaclePos );
		params.obstacleVel[0] = params.pushVel[0];
		params.obstacleVel[1] = params.pushVel[1];
		params.obstacleVel[2] = params.pushVel[2];
		params.obstacleRadius = 18.0f / m_flCell;
		params.obstacleHeight = 72.0f / m_flCell;
	}

	m_flAccum = MIN( m_flAccum + frametime, stepTime * 2.0f );	// at most 2 steps a frame: slow frames slow the water, never snowball
	while ( m_flAccum >= stepTime )
	{
		m_Solver.Step( params );
		m_flAccum -= stepTime;
	}
	ClientLeafSystem()->RenderableChanged( m_hRenderHandle );
}

int CSauceFluid::DrawModel( int flags )
{
	if ( !m_bActive || !m_pMaterial || m_Solver.ParticleCount() == 0 )
		return 0;
	double t0 = Plat_FloatTime();

	// Tint by the map's lighting at the box centre, so the water is dark in dark places.
	Vector light = engine->GetLightForPoint( m_vecOrigin + m_vecSize * 0.5f, true );
	float lightScale = clamp( 0.25f + 1.2f * MAX( light.x, MAX( light.y, light.z ) ), 0.25f, 1.4f );
	int cr = 40, cg = 115, cb = 210;
	sscanf( sauce_fluid_color.GetString(), "%d %d %d", &cr, &cg, &cb );
	const Vector base( cr / 255.0f, cg / 255.0f, cb / 255.0f );
	const Vector foam( 0.85f, 0.92f, 1.0f );

	const Vector right = CurrentViewRight() * ( sauce_fluid_radius.GetFloat() * m_flCell );
	const Vector up = CurrentViewUp() * ( sauce_fluid_radius.GetFloat() * m_flCell );

	CMatRenderContextPtr pRenderContext( materials );
	pRenderContext->Bind( m_pMaterial );
	int nMaxVerts, nMaxIndices;
	pRenderContext->GetMaxToRender( pRenderContext->GetDynamicMesh(), false, &nMaxVerts, &nMaxIndices );
	const int nBatch = MAX( 1, MIN( nMaxVerts / 4, nMaxIndices / 6 ) );

	const int nTotal = m_Solver.ParticleCount();
	for ( int first = 0; first < nTotal; first += nBatch )
	{
		const int nCount = MIN( nBatch, nTotal - first );
		IMesh *pMesh = pRenderContext->GetDynamicMesh();
		CMeshBuilder mb;
		mb.Begin( pMesh, MATERIAL_QUADS, nCount );
		for ( int i = first; i < first + nCount; ++i )
		{
			const MPMParticle_t &p = m_Solver.Particle( i );
			Vector pos = GridToWorld( p.pos );
			float speed = sqrtf( p.vel[0] * p.vel[0] + p.vel[1] * p.vel[1] + p.vel[2] * p.vel[2] );
			Vector col = Lerp( clamp( speed * 0.6f, 0.0f, 1.0f ), base, foam ) * lightScale;
			unsigned char r = (unsigned char)clamp( col.x * 255.0f, 0.0f, 255.0f );
			unsigned char g = (unsigned char)clamp( col.y * 255.0f, 0.0f, 255.0f );
			unsigned char b = (unsigned char)clamp( col.z * 255.0f, 0.0f, 255.0f );

			mb.Position3fv( ( pos - right - up ).Base() ); mb.Color4ub( r, g, b, 255 ); mb.TexCoord2f( 0, 0, 1 ); mb.AdvanceVertex();
			mb.Position3fv( ( pos - right + up ).Base() ); mb.Color4ub( r, g, b, 255 ); mb.TexCoord2f( 0, 0, 0 ); mb.AdvanceVertex();
			mb.Position3fv( ( pos + right + up ).Base() ); mb.Color4ub( r, g, b, 255 ); mb.TexCoord2f( 0, 1, 0 ); mb.AdvanceVertex();
			mb.Position3fv( ( pos + right - up ).Base() ); mb.Color4ub( r, g, b, 255 ); mb.TexCoord2f( 0, 1, 1 ); mb.AdvanceVertex();
		}
		mb.End();
		pMesh->Draw();
	}
	m_flDrawMs = (float)( ( Plat_FloatTime() - t0 ) * 1000.0 );
	return 1;
}

void CSauceFluid::PrintStats()
{
	if ( !m_bActive )
	{
		Msg( "Sauce fluid: none (use sauce_fluid_spawn)\n" );
		return;
	}
	Msg( "Sauce fluid: %d particles, grid %dx%dx%d, step %.2f ms, draw %.2f ms\n", m_Solver.ParticleCount(),
		m_Solver.SizeX(), m_Solver.SizeY(), m_Solver.SizeZ(), m_Solver.LastStepMs(), m_flDrawMs );
}

CON_COMMAND( sauce_fluid_spawn, "Spawn Splash fluid in front of you: sauce_fluid_spawn [particles=20000] [width_cells=40] [height_cells=32]" )
{
	int nParticles = args.ArgC() > 1 ? atoi( args[1] ) : 20000;
	int nWidth = args.ArgC() > 2 ? atoi( args[2] ) : 40;
	int nHeight = args.ArgC() > 3 ? atoi( args[3] ) : 32;
	g_SauceFluid.Spawn( clamp( nParticles, 100, 200000 ), clamp( nWidth, 12, 128 ), clamp( nHeight, 12, 128 ) );
}

CON_COMMAND( sauce_fluid_clear, "Remove the Splash fluid." )
{
	g_SauceFluid.Remove();
}

CON_COMMAND( sauce_fluid_stats, "Print Splash fluid particle count and timings." )
{
	g_SauceFluid.PrintStats();
}
