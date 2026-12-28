//=============================================================================
// vphysics_jolt - collision model traces (IPhysicsCollision::TraceBox,
// TraceCollide, IsBoxIntersectingCone) and the shared helpers
// JoltTraceRayAgainstShape / JoltFillTraceMiss (also used by the
// environment for TraceRay / SweepCollideable).
//
// Reference: ../vphysics/trace.cpp (IVP swept GJK solver). Semantics kept:
//   * trace_t cleared like CM_ClearTrace (fraction 1, surface "**empty**").
//   * startpos = ray start (m_Start + m_StartOffset), endpos = start +
//     fraction * delta, plane.dist = dot( endpos, plane.normal ).
//   * startsolid == allsolid == true and fraction 0 when the swept object
//     overlaps the model at the start.
//   * Hits stop collisionSweepEpsilon (1/32 in) short of the surface:
//       - box sweeps cast the box inflated by epsilon (sharp corners, see
//         ShapeCastSettings::mUseShrunkenShapeAndConvexRadius = false), so
//         near misses inside epsilon count as hits like IVP's
//         separating-plane branch; a sweep that starts inside the epsilon
//         skin is only a (fraction 0) hit when it approaches the surface by
//         more than 0.1 * epsilon (IVP's rule), so sliding along a surface
//         the previous trace stopped at is not reported;
//       - point rays cast a ray and back off by epsilon / dot( dir, normal )
//         (IVP's contains-origin branch); near misses are not reported.
//   * contents = IConvexInfo::GetContents( convex game data ) of the hit
//     convex (CONTENTS_SOLID without IConvexInfo); convexes whose contents do
//     not match contentsMask are skipped.
//   * TraceCollide uses globalCollisionTolerance (0.25 in) as its backoff.
//=============================================================================

#include "jolt_internal.h"
#include "ivp_compact_reader.h"

namespace
{
	const char	*s_pNullSurfaceName = "**empty**";

	inline void ClearTrace( trace_t *pTrace )
	{
		memset( (void *)pTrace, 0, sizeof( *pTrace ) );
		pTrace->fraction = 1.0f;
		pTrace->fractionleftsolid = 0.0f;
		pTrace->surface.name = s_pNullSurfaceName;
		pTrace->surface.surfaceProps = 0;
		pTrace->surface.flags = 0;
	}

	// Skips convexes whose contents do not match the mask (IVP checked
	// pConvexInfo->GetContents( ledge client data ) per ledge).
	class CContentsShapeFilter final : public JPH::ShapeFilter
	{
	public:
		CContentsShapeFilter( unsigned int mask, IConvexInfo *pConvexInfo ) : m_mask( mask ), m_pConvexInfo( pConvexInfo ) {}

		bool Test( const JPH::Shape *pShape ) const
		{
			switch ( pShape->GetType() )
			{
			case JPH::EShapeType::Compound:
			case JPH::EShapeType::Decorated:
				return true;
			case JPH::EShapeType::Convex:
				return ( Contents( (int)pShape->GetUserData() ) & m_mask ) != 0;
			default:
				return ( Contents( 0 ) & m_mask ) != 0;	// mesh: IVP soup ledges had client data 0
			}
		}

		bool ShouldCollide( const JPH::Shape *inShape2, const JPH::SubShapeID &inSubShapeIDOfShape2 ) const override
		{
			return Test( inShape2 );
		}
		bool ShouldCollide( const JPH::Shape *inShape1, const JPH::SubShapeID &inSubShapeIDOfShape1, const JPH::Shape *inShape2, const JPH::SubShapeID &inSubShapeIDOfShape2 ) const override
		{
			return Test( inShape2 );
		}

	private:
		unsigned int Contents( int gameData ) const { return m_pConvexInfo ? m_pConvexInfo->GetContents( gameData ) : CONTENTS_SOLID; }

		unsigned int	m_mask;
		IConvexInfo		*m_pConvexInfo;
	};

	// Collects the first real overlap (penetration above a small tolerance).
	class CPenetrationCollector final : public JPH::CollideShapeCollector
	{
	public:
		explicit CPenetrationCollector( float tolerance ) : m_tolerance( tolerance ) {}

		void AddHit( const ResultType &inResult ) override
		{
			if ( inResult.mPenetrationDepth > m_tolerance )
			{
				m_hit = inResult;
				m_bHadHit = true;
				ForceEarlyOut();
			}
		}

		JPH::CollideShapeResult	m_hit;
		bool					m_bHadHit = false;

	private:
		float					m_tolerance;
	};

	constexpr float kStartSolidTolerance = 1e-5f;	// meters

	// Closest-hit sweep collector with IVP's near-miss rule
	// (CTraceSolver::SweepSingleConvex, separating-plane branch): a hit where
	// the inflated sweep already lies inside the epsilon skin at the start
	// (fraction 0) only counts when the sweep approaches the surface by more
	// than 0.1 * epsilon over its length. Sliding along (or away from) a
	// surface the previous trace stopped at is therefore not a hit, matching
	// IVP, instead of a spurious fraction 0 result.
	class CSweepCollector final : public JPH::CastShapeCollector
	{
	public:
		CSweepCollector( JPH::Vec3Arg delta, float minApproach ) : m_delta( delta ), m_minApproach( minApproach ) {}

		void AddHit( const ResultType &inResult ) override
		{
			if ( inResult.mFraction <= 0.0f )
			{
				const JPH::Vec3 axis = inResult.mPenetrationAxis.NormalizedOr( JPH::Vec3::sZero() );
				if ( m_delta.Dot( axis ) <= m_minApproach )
					return;
			}
			const float earlyOut = inResult.GetEarlyOutFraction();
			if ( !m_bHadHit || earlyOut < GetEarlyOutFraction() )
			{
				m_hit = inResult;
				m_bHadHit = true;
				UpdateEarlyOutFraction( earlyOut );
			}
		}

		JPH::ShapeCastResult	m_hit;
		bool					m_bHadHit = false;

	private:
		JPH::Vec3				m_delta;
		float					m_minApproach;
	};

	inline JPH::TransformedShape MakeTransformedShape( const JPH::Shape *pShape, JPH::Mat44Arg shapeTransform )
	{
		const JPH::Vec3 positionCOM = shapeTransform * pShape->GetCenterOfMass();
		return JPH::TransformedShape( JPH::RVec3( positionCOM ), shapeTransform.GetQuaternion(), pShape, JPH::BodyID() );
	}

	inline const JPH::Shape *TraceShape( const CPhysCollide *pCollide )
	{
		// The mass center wrapper does not change the geometry; trace the base.
		return pCollide ? pCollide->m_pBaseShape.GetPtr() : nullptr;
	}
}

//-----------------------------------------------------------------------------
// Shared helpers
//-----------------------------------------------------------------------------
void JoltFillTraceMiss( const Ray_t &ray, trace_t *pTrace )
{
	ClearTrace( pTrace );
	VectorAdd( ray.m_Start, ray.m_StartOffset, pTrace->startpos );
	VectorAdd( pTrace->startpos, ray.m_Delta, pTrace->endpos );
}

bool JoltTraceRayAgainstShape( const Ray_t &ray, const JPH::Shape *pShape, JPH::Mat44Arg shapeTransform, unsigned int contentsMask, IConvexInfo *pConvexInfo, trace_t *pTrace )
{
	JoltFillTraceMiss( ray, pTrace );
	if ( !pShape )
		return false;
	if ( !pConvexInfo && !( contentsMask & CONTENTS_SOLID ) )
		return false;

	const CContentsShapeFilter contentsFilter( contentsMask, pConvexInfo );
	const JPH::ShapeFilter defaultFilter;
	const JPH::ShapeFilter &filter = pConvexInfo ? static_cast<const JPH::ShapeFilter &>( contentsFilter ) : defaultFilter;

	const JPH::TransformedShape target = MakeTransformedShape( pShape, shapeTransform );
	const JPH::Vec3 start = SourceToJoltPosition( ray.m_Start );	// box center
	const JPH::Vec3 delta = SourceToJoltPosition( ray.m_Delta );
	const float length = delta.Length();
	const float epsilon = SourceToJoltDistance( kCollisionSweepEpsilonInches );

	bool bHit = false, bStartSolid = false;
	float fraction = 1.0f;
	JPH::Vec3 normal = JPH::Vec3::sZero();
	JPH::SubShapeID hitID;

	if ( ray.m_IsRay )
	{
		if ( length < 1e-7f )
		{
			JPH::AnyHitCollisionCollector<JPH::CollidePointCollector> collector;
			target.CollidePoint( JPH::RVec3( start ), collector, filter );
			if ( collector.HadHit() )
			{
				bStartSolid = true;
				hitID = collector.mHit.mSubShapeID2;
			}
		}
		else
		{
			const JPH::RRayCast rayCast( JPH::RVec3( start ), delta );
			JPH::RayCastSettings settings;
			settings.mTreatConvexAsSolid = true;
			// IVP flat / soup ledges were two sided
			settings.SetBackFaceMode( JPH::EBackFaceMode::CollideWithBackFaces );
			JPH::ClosestHitCollisionCollector<JPH::CastRayCollector> collector;
			target.CastRay( rayCast, settings, collector, filter );
			if ( collector.HadHit() )
			{
				hitID = collector.mHit.mSubShapeID2;
				const float hitFraction = collector.mHit.mFraction;
				if ( hitFraction <= 0.0f )
				{
					bStartSolid = true;
				}
				else
				{
					normal = target.GetWorldSpaceSurfaceNormal( hitID, rayCast.GetPointOnRay( hitFraction ) );
					// back face hit on a two sided surface (soup / flat ledge, or
					// the reversed twin of a soup triangle): report the side
					// facing the ray like IVP so the epsilon backoff applies.
					if ( normal.Dot( delta ) > 0.0f )
						normal = -normal;
					float dist = hitFraction * length;
					const float dot = ( delta / length ).Dot( normal );
					if ( dot < 0.0f )
						dist += epsilon / dot;
					fraction = Clamp( dist / length, 0.0f, 1.0f );
					bHit = true;
				}
			}
		}
	}
	else
	{
		const JPH::Vec3 half = JPH::Vec3::sMax( SourceToJoltPosition( ray.m_Extents ), JPH::Vec3::sReplicate( 1e-5f ) );

		// 1) start solid: real overlap of the unrounded box
		{
			JPH::BoxShape box( half, 0.0f );
			box.SetEmbedded();
			JPH::CollideShapeSettings settings;
			settings.mMaxSeparationDistance = 0.0f;
			settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
			CPenetrationCollector collector( kStartSolidTolerance );
			target.CollideShape( &box, JPH::Vec3::sReplicate( 1.0f ), JPH::RMat44::sTranslation( JPH::RVec3( start ) ), settings, JPH::RVec3::sZero(), collector, filter );
			if ( collector.m_bHadHit )
			{
				bStartSolid = true;
				hitID = collector.m_hit.mSubShapeID2;
			}
		}

		// 2) sweep the box inflated by epsilon
		if ( !bStartSolid && length >= 1e-7f )
		{
			JPH::BoxShape rounded( half + JPH::Vec3::sReplicate( epsilon ), epsilon );
			rounded.SetEmbedded();
			const JPH::RShapeCast shapeCast( &rounded, JPH::Vec3::sReplicate( 1.0f ), JPH::RMat44::sTranslation( JPH::RVec3( start ) ), delta );
			JPH::ShapeCastSettings settings;
			// convex: ignore start overlaps when moving away (inside epsilon only,
			// real overlaps were caught above); triangles: two sided like IVP.
			settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
			settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
			CSweepCollector collector( delta, 0.1f * epsilon );
			target.CastShape( shapeCast, settings, JPH::RVec3::sZero(), collector, filter );
			if ( collector.m_bHadHit )
			{
				hitID = collector.m_hit.mSubShapeID2;
				fraction = Clamp( collector.m_hit.mFraction, 0.0f, 1.0f );
				normal = ( -collector.m_hit.mPenetrationAxis ).NormalizedOr( -delta / length );
				bHit = true;
			}
		}
	}

	if ( !bHit && !bStartSolid )
		return false;

	pTrace->contents = JoltContentsForSubShape( pShape, hitID, pConvexInfo );
	if ( bStartSolid )
	{
		pTrace->startsolid = true;
		pTrace->allsolid = true;
		pTrace->fraction = 0.0f;
	}
	else
	{
		pTrace->fraction = fraction;
		pTrace->plane.normal = JoltToSourceDirection( normal );
	}
	VectorMA( pTrace->startpos, pTrace->fraction, ray.m_Delta, pTrace->endpos );
	pTrace->plane.dist = DotProduct( pTrace->endpos, pTrace->plane.normal );
	return true;
}

//-----------------------------------------------------------------------------
// IPhysicsCollision traces
//-----------------------------------------------------------------------------
void CJoltCollision::TraceBox( const Vector &start, const Vector &end, const Vector &mins, const Vector &maxs, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr )
{
	Ray_t ray;
	ray.Init( start, end, mins, maxs );
	TraceBox( ray, MASK_ALL, nullptr, pCollide, collideOrigin, collideAngles, ptr );
}

void CJoltCollision::TraceBox( const Ray_t &ray, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr )
{
	TraceBox( ray, MASK_ALL, nullptr, pCollide, collideOrigin, collideAngles, ptr );
}

void CJoltCollision::TraceBox( const Ray_t &ray, unsigned int contentsMask, IConvexInfo *pConvexInfo, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr )
{
	JoltEnsureInitialized();
	const JPH::Shape *pShape = TraceShape( pCollide );
	if ( !pShape )
	{
		JoltFillTraceMiss( ray, ptr );
		return;
	}
	JoltTraceRayAgainstShape( ray, pShape, JoltCollideTransform( collideOrigin, collideAngles ), contentsMask, pConvexInfo, ptr );
}

void CJoltCollision::TraceCollide( const Vector &start, const Vector &end, const CPhysCollide *pSweepCollide, const QAngle &sweepAngles, const CPhysCollide *pCollide, const Vector &collideOrigin, const QAngle &collideAngles, trace_t *ptr )
{
	JoltEnsureInitialized();
	ClearTrace( ptr );
	ptr->startpos = start;
	ptr->endpos = end;

	const JPH::Shape *pSweep = TraceShape( pSweepCollide );
	const JPH::Shape *pShape = TraceShape( pCollide );
	if ( !pSweep || !pShape )
		return;

	const JPH::TransformedShape target = MakeTransformedShape( pShape, JoltCollideTransform( collideOrigin, collideAngles ) );
	const JPH::Mat44 sweepStart = JoltCollideTransform( start, sweepAngles );
	const JPH::Vec3 delta = SourceToJoltPosition( end - start );
	const float length = delta.Length();
	const float tolerance = SourceToJoltDistance( kGlobalCollisionToleranceInches );

	bool bHit = false, bStartSolid = false;
	float fraction = 1.0f;
	JPH::Vec3 normal = JPH::Vec3::sZero();

	{
		JPH::CollideShapeSettings settings;
		settings.mMaxSeparationDistance = 0.0f;
		settings.mBackFaceMode = JPH::EBackFaceMode::CollideWithBackFaces;
		CPenetrationCollector collector( kStartSolidTolerance );
		const JPH::Mat44 comStart = sweepStart * JPH::Mat44::sTranslation( pSweep->GetCenterOfMass() );
		target.CollideShape( pSweep, JPH::Vec3::sReplicate( 1.0f ), JPH::RMat44( comStart ), settings, JPH::RVec3::sZero(), collector );
		bStartSolid = collector.m_bHadHit;
	}

	if ( !bStartSolid && length >= 1e-7f )
	{
		const JPH::RShapeCast shapeCast = JPH::RShapeCast::sFromWorldTransform( pSweep, JPH::Vec3::sReplicate( 1.0f ), JPH::RMat44( sweepStart ), delta );
		JPH::ShapeCastSettings settings;
		settings.mBackFaceModeConvex = JPH::EBackFaceMode::IgnoreBackFaces;
		settings.mBackFaceModeTriangles = JPH::EBackFaceMode::CollideWithBackFaces;
		// touching at the start while sliding tangentially is not a hit (see CSweepCollector)
		CSweepCollector collector( delta, 0.1f * SourceToJoltDistance( kCollisionSweepEpsilonInches ) );
		target.CastShape( shapeCast, settings, JPH::RVec3::sZero(), collector );
		if ( collector.m_bHadHit )
		{
			const JPH::Vec3 dir = delta / length;
			normal = ( -collector.m_hit.mPenetrationAxis ).NormalizedOr( -dir );
			float dist = collector.m_hit.mFraction * length;
			const float dot = dir.Dot( normal );
			if ( dot < 0.0f )
				dist += tolerance / dot;
			fraction = Clamp( dist / length, 0.0f, 1.0f );
			bHit = true;
		}
	}

	if ( !bHit && !bStartSolid )
		return;

	ptr->contents = CONTENTS_SOLID;
	if ( bStartSolid )
	{
		ptr->startsolid = true;
		ptr->allsolid = true;
		ptr->fraction = 0.0f;
	}
	else
	{
		ptr->fraction = fraction;
		ptr->plane.normal = JoltToSourceDirection( normal );
	}
	ptr->endpos = start * ( 1.0f - ptr->fraction ) + end * ptr->fraction;
	ptr->plane.dist = DotProduct( ptr->endpos, ptr->plane.normal );
}

bool CJoltCollision::IsBoxIntersectingCone( const Vector &boxAbsMins, const Vector &boxAbsMaxs, const truncatedcone_t &cone )
{
	JoltEnsureInitialized();

	// Solid cone: apex at cone.origin, base disc at origin + h * normal with
	// radius h * tan(theta) (IVP CTraceCone). Approximated by a 24-gon that
	// circumscribes the disc. Built relative to the apex for precision.
	Vector normal = cone.normal;
	if ( VectorNormalize( normal ) < 1e-6f || cone.h <= 0.0f )
		return false;
	const float radius = cone.h * tanf( DEG2RAD( Clamp( cone.theta, 0.0f, 89.0f ) ) );

	Vector right, up;
	VectorVectors( normal, right, up );
	constexpr int kSegments = 24;
	const float circumscribe = 1.0f / cosf( M_PI_F / kSegments );
	JPH::Vec3 pts[kSegments + 1];
	pts[0] = JPH::Vec3::sZero();
	const Vector baseCenter = normal * cone.h;
	for ( int i = 0; i < kSegments; ++i )
	{
		float s, c;
		SinCos( ( 2.0f * M_PI_F * i ) / kSegments, &s, &c );
		pts[i + 1] = SourceToJoltPosition( baseCenter + ( right * c + up * s ) * ( radius * circumscribe ) );
	}

	JPH::ConvexHullShapeSettings hullSettings( pts, radius > 1e-3f ? kSegments + 1 : 2, 0.0f );
	JPH::ShapeSettings::ShapeResult result = hullSettings.Create();
	const JPH::Mat44 apexXform = JPH::Mat44::sTranslation( SourceToJoltPosition( cone.origin ) );
	const Vector boxCenter = ( boxAbsMins + boxAbsMaxs ) * 0.5f;

	if ( !result.IsValid() )
	{
		// Degenerate (zero angle) cone: a segment. Ray against the box.
		Ray_t ray;
		ray.Init( cone.origin, cone.origin + normal * cone.h );
		Vector bmin = boxAbsMins, bmax = boxAbsMaxs;
		JPH::AABox box( SourceToJoltPosition( bmin ), SourceToJoltPosition( bmax ) );
		JPH::Vec3 o = SourceToJoltPosition( ray.m_Start ), d = SourceToJoltPosition( ray.m_Delta );
		float tmin = 0.0f, tmax = 1.0f;
		for ( int a = 0; a < 3; ++a )
		{
			float oa = o[a], da = d[a];
			if ( fabsf( da ) < 1e-12f )
			{
				if ( oa < box.mMin[a] || oa > box.mMax[a] )
					return false;
				continue;
			}
			float t0 = ( box.mMin[a] - oa ) / da, t1 = ( box.mMax[a] - oa ) / da;
			if ( t0 > t1 ) std::swap( t0, t1 );
			tmin = Max( tmin, t0 );
			tmax = Min( tmax, t1 );
			if ( tmin > tmax )
				return false;
		}
		return true;
	}

	const JPH::Shape *pCone = result.Get().GetPtr();
	const JPH::TransformedShape coneShape = MakeTransformedShape( pCone, apexXform );

	if ( boxAbsMins == boxAbsMaxs )
	{
		JPH::AnyHitCollisionCollector<JPH::CollidePointCollector> collector;
		coneShape.CollidePoint( JPH::RVec3( SourceToJoltPosition( boxCenter ) ), collector );
		return collector.HadHit();
	}

	const JPH::Vec3 half = JPH::Vec3::sMax( SourceToJoltPosition( ( boxAbsMaxs - boxAbsMins ) * 0.5f ), JPH::Vec3::sReplicate( 1e-5f ) );
	JPH::BoxShape box( half, 0.0f );
	box.SetEmbedded();
	JPH::CollideShapeSettings settings;
	JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> collector;
	coneShape.CollideShape( &box, JPH::Vec3::sReplicate( 1.0f ), JPH::RMat44::sTranslation( JPH::RVec3( SourceToJoltPosition( boxCenter ) ) ), settings, JPH::RVec3::sZero(), collector );
	return collector.HadHit();
}
