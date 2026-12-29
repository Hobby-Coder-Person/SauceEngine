//========= Sauce Engine ======================================================//
//
// Purpose: CPU port of Splash's MLS-MPM solver. See mpm_solver.h.
//
//          Matrix convention: WGSL mat3x3f is column major. Splash builds
//          B = sum mat3x3f(wv*d.x, wv*d.y, wv*d.z), i.e. B[i][j] = sum wv_i d_j,
//          and uses C * d, i.e. Q_i = sum_j C[i][j] d_j. Here C is stored row
//          major as C[i*3+j] with the same meaning.
//
//          Splash scatters with fixed-point atomics (multiplier 1e7). Here the
//          scatter passes are slab-coloured (see BuildSlabs), so plain floats
//          are written without atomics.
//
//=============================================================================//

#include "cbase.h"
#include "mpm_solver.h"
#include "vstdlib/jobthread.h"
#include "tier0/platform.h"
#include "vstdlib/random.h"

// memdbgon must be the last include file in a .cpp file!!!
#include "tier0/memdbgon.h"

static const int kParallelChunk = 2048;
static const int kSlabWidth = 4;

// Quadratic B-spline weights, as in every Splash kernel.
static inline void Weights( const float pos[3], int base[3], float w[3][3], float diff[3] )
{
	for ( int a = 0; a < 3; ++a )
	{
		float cellIndex = floorf( pos[a] );
		base[a] = (int)cellIndex;
		float d = pos[a] - ( cellIndex + 0.5f );
		diff[a] = d;
		w[0][a] = 0.5f * ( 0.5f - d ) * ( 0.5f - d );
		w[1][a] = 0.75f - d * d;
		w[2][a] = 0.5f * ( 0.5f + d ) * ( 0.5f + d );
	}
}

CMPMSolver::CMPMSolver() : m_nX( 0 ), m_nY( 0 ), m_nZ( 0 ), m_flLastStepMs( 0 )
{
}

void CMPMSolver::Init( int nx, int ny, int nz )
{
	m_nX = MAX( nx, 8 );
	m_nY = MAX( ny, 8 );
	m_nZ = MAX( nz, 8 );
	m_Cells.SetCount( m_nX * m_nY * m_nZ );
	m_Solid.SetCount( m_nX * m_nY * m_nZ );
	memset( m_Solid.Base(), 0, m_Solid.Count() );
	m_Particles.RemoveAll();
}

void CMPMSolver::Clear()
{
	m_Particles.RemoveAll();
}

void CMPMSolver::SetSolid( int x, int y, int z, bool bSolid )
{
	if ( x < 0 || y < 0 || z < 0 || x >= m_nX || y >= m_nY || z >= m_nZ )
		return;
	m_Solid[ Index( x, y, z ) ] = bSolid ? 1 : 0;
}

bool CMPMSolver::IsSolid( int x, int y, int z ) const
{
	if ( x < 0 || y < 0 || z < 0 || x >= m_nX || y >= m_nY || z >= m_nZ )
		return true;
	return m_Solid[ Index( x, y, z ) ] != 0;
}

void CMPMSolver::AddParticle( const float pos[3], const float vel[3] )
{
	MPMParticle_t &p = m_Particles[ m_Particles.AddToTail() ];
	for ( int a = 0; a < 3; ++a )
	{
		p.pos[a] = pos[a];
		p.vel[a] = vel[a];
	}
	memset( p.C, 0, sizeof( p.C ) );
}

int CMPMSolver::FillBlock( const float mins[3], const float maxs[3], int nMaxParticles, float spacing )
{
	// Splash initDambreak: walls keep particles 3 cells from the box edge.
	float lo[3], hi[3];
	const int size[3] = { m_nX, m_nY, m_nZ };
	for ( int a = 0; a < 3; ++a )
	{
		lo[a] = MAX( mins[a], 3.0f );
		hi[a] = MIN( maxs[a], size[a] - 4.0f );
	}

	int nAdded = 0;
	const float zero[3] = { 0, 0, 0 };
	for ( float j = lo[1]; j < hi[1] && nAdded < nMaxParticles; j += spacing )
	{
		for ( float i = lo[0]; i < hi[0] && nAdded < nMaxParticles; i += spacing )
		{
			for ( float k = lo[2]; k < hi[2] && nAdded < nMaxParticles; k += spacing )
			{
				float jitter = 0.5f * RandomFloat( 0.0f, 1.0f );
				float pos[3] = { i + jitter, j + jitter, k + jitter };
				if ( IsSolid( (int)pos[0], (int)pos[1], (int)pos[2] ) )
					continue;
				AddParticle( pos, zero );
				++nAdded;
			}
		}
	}
	m_Stress.SetCount( m_Particles.Count() * 9 );
	return nAdded;
}

void CMPMSolver::RunParallel( int nCount, void (CMPMSolver::*pfn)( Range_t & ) )
{
	int nRanges = ( nCount + kParallelChunk - 1 ) / kParallelChunk;
	if ( nRanges <= 1 || !g_pThreadPool || g_pThreadPool->NumThreads() == 0 )
	{
		Range_t r = { 0, nCount };
		( this->*pfn )( r );
		return;
	}
	CUtlVector<Range_t> ranges;
	ranges.SetCount( nRanges );
	for ( int i = 0; i < nRanges; ++i )
	{
		ranges[i].first = i * kParallelChunk;
		ranges[i].last = MIN( nCount, ( i + 1 ) * kParallelChunk );
	}
	ParallelProcess( "SauceFluid", ranges.Base(), ranges.Count(), this, pfn );
}

void CMPMSolver::Step( const MPMParams_t &params )
{
	if ( m_Particles.Count() == 0 )
		return;
	double t0 = Plat_FloatTime();
	m_Params = params;
	if ( m_Stress.Count() != m_Particles.Count() * 9 )
		m_Stress.SetCount( m_Particles.Count() * 9 );

	memset( m_Cells.Base(), 0, m_Cells.Count() * sizeof( Cell_t ) );	// clearGrid
	BuildSlabs();
	P2GMomentum();
	P2GStress();
	UpdateGrid();
	G2P();
	m_flLastStepMs = (float)( ( Plat_FloatTime() - t0 ) * 1000.0 );
}

void CMPMSolver::BuildSlabs()
{
	const int nSlabs = ( m_nX + kSlabWidth - 1 ) / kSlabWidth;
	m_SlabStart.SetCount( nSlabs + 1 );
	memset( m_SlabStart.Base(), 0, m_SlabStart.Count() * sizeof( int ) );
	const int n = m_Particles.Count();
	m_Order.SetCount( n );
	// counting sort by slab
	for ( int i = 0; i < n; ++i )
		++m_SlabStart[ MIN( (int)m_Particles[i].pos[0] / kSlabWidth, nSlabs - 1 ) + 1 ];
	for ( int s = 0; s < nSlabs; ++s )
		m_SlabStart[s + 1] += m_SlabStart[s];
	CUtlVector<int> fill;
	fill.CopyArray( m_SlabStart.Base(), nSlabs );
	for ( int i = 0; i < n; ++i )
		m_Order[ fill[ MIN( (int)m_Particles[i].pos[0] / kSlabWidth, nSlabs - 1 ) ]++ ] = i;
}

void CMPMSolver::RunSlabs( void (CMPMSolver::*pfn)( Range_t & ) )
{
	const int nSlabs = m_SlabStart.Count() - 1;
	for ( int parity = 0; parity < 2; ++parity )
	{
		CUtlVector<Range_t> slabs;
		for ( int s = parity; s < nSlabs; s += 2 )
		{
			if ( m_SlabStart[s + 1] > m_SlabStart[s] )
			{
				Range_t r = { s, s + 1 };
				slabs.AddToTail( r );
			}
		}
		if ( slabs.Count() == 0 )
			continue;
		if ( slabs.Count() == 1 || !g_pThreadPool || g_pThreadPool->NumThreads() == 0 )
		{
			for ( int i = 0; i < slabs.Count(); ++i )
				( this->*pfn )( slabs[i] );
		}
		else
		{
			ParallelProcess( "SauceFluidScatter", slabs.Base(), slabs.Count(), this, pfn );
		}
	}
}

// p2g_1: scatter mass and APIC momentum.
void CMPMSolver::P2GMomentum()
{
	RunSlabs( &CMPMSolver::MomentumSlab );
}

void CMPMSolver::MomentumSlab( Range_t &r )
{
	Cell_t *cells = m_Cells.Base();
	for ( int o = m_SlabStart[r.first]; o < m_SlabStart[r.first + 1]; ++o )
	{
		const MPMParticle_t &p = m_Particles[ m_Order[o] ];
		int base[3]; float w[3][3], diff[3];
		Weights( p.pos, base, w, diff );
		for ( int gx = 0; gx < 3; ++gx )
		for ( int gy = 0; gy < 3; ++gy )
		for ( int gz = 0; gz < 3; ++gz )
		{
			float weight = w[gx][0] * w[gy][1] * w[gz][2];
			int cx = base[0] + gx - 1, cy = base[1] + gy - 1, cz = base[2] + gz - 1;
			float d0 = ( cx + 0.5f ) - p.pos[0];
			float d1 = ( cy + 0.5f ) - p.pos[1];
			float d2 = ( cz + 0.5f ) - p.pos[2];
			float q0 = p.C[0] * d0 + p.C[1] * d1 + p.C[2] * d2;
			float q1 = p.C[3] * d0 + p.C[4] * d1 + p.C[5] * d2;
			float q2 = p.C[6] * d0 + p.C[7] * d1 + p.C[8] * d2;
			Cell_t &c = cells[ Index( cx, cy, cz ) ];
			c.mass += weight;	// particle mass = 1
			c.vx += weight * ( p.vel[0] + q0 );
			c.vy += weight * ( p.vel[1] + q1 );
			c.vz += weight * ( p.vel[2] + q2 );
		}
	}
}

// p2g_2, gather half: density, Tait pressure (gamma = 1), viscous stress.
void CMPMSolver::StressRange( Range_t &r )
{
	const Cell_t *cells = m_Cells.Base();
	const float dt = m_Params.dt;
	for ( int n = r.first; n < r.last; ++n )
	{
		const MPMParticle_t &p = m_Particles[n];
		int base[3]; float w[3][3], diff[3];
		Weights( p.pos, base, w, diff );
		float density = 0.0f;
		for ( int gx = 0; gx < 3; ++gx )
		for ( int gy = 0; gy < 3; ++gy )
		for ( int gz = 0; gz < 3; ++gz )
		{
			float weight = w[gx][0] * w[gy][1] * w[gz][2];
			density += cells[ Index( base[0] + gx - 1, base[1] + gy - 1, base[2] + gz - 1 ) ].mass * weight;
		}
		float volume = 1.0f / MAX( density, 1e-6f );
		float pressure = MAX( 0.0f, m_Params.stiffness * ( density / m_Params.restDensity - 1.0f ) );

		// stress = -p I + mu (C + C^T);  term = -volume * 4 * stress * dt
		float *s = &m_Stress[ n * 9 ];
		const float k = -volume * 4.0f * dt;
		for ( int i = 0; i < 3; ++i )
		{
			for ( int j = 0; j < 3; ++j )
			{
				float stress = m_Params.dynamicViscosity * ( p.C[i * 3 + j] + p.C[j * 3 + i] );
				if ( i == j )
					stress -= pressure;
				s[i * 3 + j] = k * stress;
			}
		}
	}
}

// p2g_2, scatter half: momentum from the stress term.
void CMPMSolver::P2GStress()
{
	RunParallel( m_Particles.Count(), &CMPMSolver::StressRange );
	RunSlabs( &CMPMSolver::StressSlab );
}

void CMPMSolver::StressSlab( Range_t &r )
{
	Cell_t *cells = m_Cells.Base();
	for ( int o = m_SlabStart[r.first]; o < m_SlabStart[r.first + 1]; ++o )
	{
		const int n = m_Order[o];
		const MPMParticle_t &p = m_Particles[n];
		const float *s = &m_Stress[ n * 9 ];
		int base[3]; float w[3][3], diff[3];
		Weights( p.pos, base, w, diff );
		for ( int gx = 0; gx < 3; ++gx )
		for ( int gy = 0; gy < 3; ++gy )
		for ( int gz = 0; gz < 3; ++gz )
		{
			float weight = w[gx][0] * w[gy][1] * w[gz][2];
			int cx = base[0] + gx - 1, cy = base[1] + gy - 1, cz = base[2] + gz - 1;
			float d0 = ( cx + 0.5f ) - p.pos[0];
			float d1 = ( cy + 0.5f ) - p.pos[1];
			float d2 = ( cz + 0.5f ) - p.pos[2];
			Cell_t &c = cells[ Index( cx, cy, cz ) ];
			c.vx += weight * ( s[0] * d0 + s[1] * d1 + s[2] * d2 );
			c.vy += weight * ( s[3] * d0 + s[4] * d1 + s[5] * d2 );
			c.vz += weight * ( s[6] * d0 + s[7] * d1 + s[8] * d2 );
		}
	}
}

// updateGrid: momentum -> velocity, push force, gravity, walls, solids.
void CMPMSolver::GridRange( Range_t &r )
{
	Cell_t *cells = m_Cells.Base();
	const MPMParams_t &P = m_Params;
	const float r2 = P.pushRadius * P.pushRadius;
	for ( int idx = r.first; idx < r.last; ++idx )
	{
		Cell_t &c = cells[idx];
		if ( c.mass <= 0.0f )
			continue;
		int x = idx / ( m_nY * m_nZ );
		int y = ( idx / m_nZ ) % m_nY;
		int z = idx % m_nZ;

		float inv = 1.0f / c.mass;
		float vx = c.vx * inv, vy = c.vy * inv, vz = c.vz * inv;

		if ( P.pushActive )
		{
			float dx = floorf( P.pushPos[0] ) - x, dy = floorf( P.pushPos[1] ) - y, dz = floorf( P.pushPos[2] ) - z;
			float dist2 = dx * dx + dy * dy + dz * dz;
			if ( dist2 < r2 )
			{
				// smoothstep( r^2, 0, dist^2 )
				float t = clamp( ( r2 - dist2 ) / r2, 0.0f, 1.0f );
				float strength = t * t * ( 3.0f - 2.0f * t ) * P.pushStrength;
				vx += strength * P.pushVel[0];
				vy += strength * P.pushVel[1];
				vz += strength * P.pushVel[2];
			}
		}
		vy -= P.gravity * P.dt;

		// Splash's box walls
		if ( x < 2 || x > m_nX - 3 ) vx = 0;
		if ( y < 2 || y > m_nY - 3 ) vy = 0;
		if ( z < 2 || z > m_nZ - 3 ) vz = 0;

		// Map geometry: no velocity inside solids or into a solid neighbour (free slip).
		if ( m_Solid[idx] )
		{
			vx = vy = vz = 0;
		}
		else
		{
			if ( ( vx < 0 && IsSolid( x - 1, y, z ) ) || ( vx > 0 && IsSolid( x + 1, y, z ) ) ) vx = 0;
			if ( ( vy < 0 && IsSolid( x, y - 1, z ) ) || ( vy > 0 && IsSolid( x, y + 1, z ) ) ) vy = 0;
			if ( ( vz < 0 && IsSolid( x, y, z - 1 ) ) || ( vz > 0 && IsSolid( x, y, z + 1 ) ) ) vz = 0;
		}
		c.vx = vx; c.vy = vy; c.vz = vz;
	}
}

void CMPMSolver::UpdateGrid()
{
	RunParallel( m_Cells.Count(), &CMPMSolver::GridRange );
}

// g2p: gather velocity and APIC matrix, advect, clamp, soft walls.
void CMPMSolver::G2PRange( Range_t &r )
{
	const Cell_t *cells = m_Cells.Base();
	const float dt = m_Params.dt;
	const float size[3] = { (float)m_nX, (float)m_nY, (float)m_nZ };
	for ( int n = r.first; n < r.last; ++n )
	{
		MPMParticle_t &p = m_Particles[n];
		int base[3]; float w[3][3], diff[3];
		Weights( p.pos, base, w, diff );

		float v[3] = { 0, 0, 0 };
		float B[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
		for ( int gx = 0; gx < 3; ++gx )
		for ( int gy = 0; gy < 3; ++gy )
		for ( int gz = 0; gz < 3; ++gz )
		{
			float weight = w[gx][0] * w[gy][1] * w[gz][2];
			int cx = base[0] + gx - 1, cy = base[1] + gy - 1, cz = base[2] + gz - 1;
			const Cell_t &c = cells[ Index( cx, cy, cz ) ];
			float d[3] = { ( cx + 0.5f ) - p.pos[0], ( cy + 0.5f ) - p.pos[1], ( cz + 0.5f ) - p.pos[2] };
			float wv[3] = { c.vx * weight, c.vy * weight, c.vz * weight };
			for ( int i = 0; i < 3; ++i )
			{
				v[i] += wv[i];
				B[i * 3 + 0] += wv[i] * d[0];
				B[i * 3 + 1] += wv[i] * d[1];
				B[i * 3 + 2] += wv[i] * d[2];
			}
		}
		for ( int i = 0; i < 9; ++i )
			p.C[i] = B[i] * 4.0f;

		// Advect one axis at a time so a particle that would enter a solid cell
		// stops on that axis only (slides along walls and floors).
		int cell[3] = { (int)p.pos[0], (int)p.pos[1], (int)p.pos[2] };
		for ( int a = 0; a < 3; ++a )
		{
			float np = clamp( p.pos[a] + v[a] * dt, 1.0f, size[a] - 2.0f );
			int test[3] = { cell[0], cell[1], cell[2] };
			test[a] = (int)np;
			if ( test[a] != cell[a] && IsSolid( test[0], test[1], test[2] ) )
			{
				v[a] = 0.0f;
				continue;
			}
			p.pos[a] = np;
			cell[a] = test[a];
		}

		// Moving obstacle (the player): push out to the cylinder's surface.
		const MPMParams_t &P = m_Params;
		if ( P.obstacleActive && p.pos[1] >= P.obstaclePos[1] && p.pos[1] <= P.obstaclePos[1] + P.obstacleHeight )
		{
			float dx = p.pos[0] - P.obstaclePos[0], dz = p.pos[2] - P.obstaclePos[2];
			float d2 = dx * dx + dz * dz;
			if ( d2 < P.obstacleRadius * P.obstacleRadius )
			{
				float d = sqrtf( d2 );
				float nx = d > 1e-4f ? dx / d : 1.0f, nz = d > 1e-4f ? dz / d : 0.0f;
				float tx = P.obstaclePos[0] + nx * P.obstacleRadius;
				float tz = P.obstaclePos[2] + nz * P.obstacleRadius;
				if ( !IsSolid( (int)tx, (int)p.pos[1], (int)tz ) )
				{
					p.pos[0] = clamp( tx, 1.0f, size[0] - 2.0f );
					p.pos[2] = clamp( tz, 1.0f, size[2] - 2.0f );
				}
				// carried along, plus a little outward splash
				float vn = v[0] * nx + v[2] * nz;
				float on = P.obstacleVel[0] * nx + P.obstacleVel[2] * nz;
				if ( vn < on )
				{
					v[0] += ( on - vn ) * nx;
					v[2] += ( on - vn ) * nz;
				}
				v[1] = MAX( v[1], 0.25f * sqrtf( P.obstacleVel[0] * P.obstacleVel[0] + P.obstacleVel[2] * P.obstacleVel[2] ) );
			}
		}

		// Splash's soft walls (predict k steps ahead, push back)
		const float k = 2.0f, wallStiffness = 1.0f;
		for ( int a = 0; a < 3; ++a )
		{
			float xn = p.pos[a] + v[a] * dt * k;
			if ( xn < 3.0f ) v[a] += wallStiffness * ( 3.0f - xn );
			if ( xn > size[a] - 4.0f ) v[a] += wallStiffness * ( ( size[a] - 4.0f ) - xn );
			p.vel[a] = v[a];
		}
	}
}

void CMPMSolver::G2P()
{
	RunParallel( m_Particles.Count(), &CMPMSolver::G2PRange );
}
