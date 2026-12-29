//========= Sauce Engine ======================================================//
//
// Purpose: CPU port of the MLS-MPM fluid solver from Splash
//          (https://github.com/matsuoka-601/Splash, MIT, (c) 2025 matsuoka-601).
//
//          Splash runs four WebGPU compute kernels per step: p2g_1 (scatter
//          mass/momentum), p2g_2 (density, Tait pressure, viscous stress),
//          updateGrid (forces, boundaries) and g2p (gather velocity and APIC
//          matrix, advect). This is the same algorithm with the same constants
//          in grid space (y is up, one unit = one cell). The two scatter passes
//          run serially (no atomics); the gathers run on the engine's thread
//          pool. On top of Splash's box walls, cells can be marked solid so the
//          fluid collides with map geometry.
//
//=============================================================================//

#ifndef SAUCE_MPM_SOLVER_H
#define SAUCE_MPM_SOLVER_H
#ifdef _WIN32
#pragma once
#endif

#include "tier1/utlvector.h"

struct MPMParticle_t
{
	float pos[3];
	float vel[3];
	float C[9];		// affine velocity matrix, row major: C[r*3+c]
};

struct MPMParams_t
{
	float dt				= 0.4f;		// Splash: maxDt
	float stiffness			= 50.0f;
	float restDensity		= 3.0f;
	float dynamicViscosity	= 0.1f;
	float gravity			= 0.4f;		// grid units / time^2, along -y
	// External push (Splash: mouse; Sauce: the player). Grid space.
	bool  pushActive		= false;
	float pushPos[3]		= { 0, 0, 0 };
	float pushVel[3]		= { 0, 0, 0 };
	float pushRadius		= 4.0f;
	float pushStrength		= 0.2f;
	// Moving solid cylinder (y axis), e.g. the player's body: particles inside
	// are pushed to its surface and take on its velocity. Grid space.
	bool  obstacleActive	= false;
	float obstaclePos[3]	= { 0, 0, 0 };	// centre of the bottom
	float obstacleVel[3]	= { 0, 0, 0 };
	float obstacleRadius	= 4.0f;
	float obstacleHeight	= 18.0f;
};

class CMPMSolver
{
public:
	CMPMSolver();

	// Grid of nx * ny * nz cells (y up). Clears particles and solids.
	void Init( int nx, int ny, int nz );
	void Clear();

	// Splash's initDambreak: fills the given cell range with particles
	// 0.9 cells apart (+ jitter), skipping solid cells. Returns how many were added.
	int  FillBlock( const float mins[3], const float maxs[3], int nMaxParticles, float spacing = 0.9f );
	void AddParticle( const float pos[3], const float vel[3] );

	// Solid cells (map geometry). Particles never enter them and grid velocity
	// into them is removed.
	void SetSolid( int x, int y, int z, bool bSolid );
	bool IsSolid( int x, int y, int z ) const;

	void Step( const MPMParams_t &params );

	int  ParticleCount() const				{ return m_Particles.Count(); }
	const MPMParticle_t &Particle( int i ) const { return m_Particles[i]; }
	int  SizeX() const { return m_nX; }
	int  SizeY() const { return m_nY; }
	int  SizeZ() const { return m_nZ; }
	float LastStepMs() const				{ return m_flLastStepMs; }

private:
	struct Cell_t { float vx, vy, vz, mass; };
	struct Range_t { int first, last; };

	inline int Index( int x, int y, int z ) const { return ( x * m_nY + y ) * m_nZ + z; }

	void P2GMomentum();
	void P2GStress();
	void UpdateGrid();
	void G2P();

	// thread pool work items
	void StressRange( Range_t &r );
	void MomentumSlab( Range_t &r );	// r.first = slab index
	void StressSlab( Range_t &r );
	void BuildSlabs();
	void RunSlabs( void (CMPMSolver::*pfn)( Range_t & ) );
	void G2PRange( Range_t &r );
	void GridRange( Range_t &r );
	void RunParallel( int nCount, void (CMPMSolver::*pfn)( Range_t & ) );

	int m_nX, m_nY, m_nZ;
	CUtlVector<MPMParticle_t>	m_Particles;
	CUtlVector<Cell_t>			m_Cells;
	CUtlVector<unsigned char>	m_Solid;
	CUtlVector<float>			m_Stress;	// per particle eq.16 term (3x3)
	// Particles sorted into x-slabs of kSlabWidth cells. A particle writes to
	// cells x-1..x+1, so slabs of the same parity never share a cell and the
	// scatter passes run as two parallel phases (even slabs, then odd) with
	// no atomics.
	CUtlVector<int>				m_Order;
	CUtlVector<int>				m_SlabStart;
	MPMParams_t					m_Params;
	float						m_flLastStepMs;
};

#endif // SAUCE_MPM_SOLVER_H
