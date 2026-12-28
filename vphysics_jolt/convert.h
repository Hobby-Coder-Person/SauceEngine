//=============================================================================
// vphysics_jolt - unit / coordinate conversion helpers.
//
// SPACES
//   Source ("HL") : inches, Z-up, right-handed, x=forward, y=left, z=up.
//                   Angles in degrees. Mass kg.
//   Jolt (here)   : METERS, same axes as Source (Z-up kept, no axis swap).
//                   Angles in radians. Mass kg. Gravity = (0,0,-g) m/s^2.
//   IVP           : meters, Y-DOWN axis convention used by the .phy files:
//                     ivp = ( src.x, -src.z, src.y ) * 0.0254
//                     src = ( ivp.x,  ivp.z, -ivp.y ) / 0.0254
//                   (see vphysics/convert.h ConvertPositionToIVP/ToHL).
//                   Only the .phy/VCollide reader and CollideWrite ever see it.
//
// QUANTITY TABLE (Source API value -> Jolt value)
//   position / length / linear velocity / linear impulse  * kInchesToMeters
//   direction vectors, normals, rotations, quaternions      unchanged
//   angular velocity, AngularImpulse                        DEG2RAD, no length scale
//                     (Source torque/angular impulse is already kg*m^2*deg/s,
//                      IVP never scaled it by distance)
//   inertia (IPhysicsObject::Get/SetInertia)                UNCHANGED: Source
//                     reports IVP's kg*m^2 directly (only an axis permutation,
//                     which we do not have). Do NOT scale by 0.0254^2.
//                     Use the *InertiaInches helpers only if a caller really
//                     hands you kg*in^2 (nothing in the public API does).
//   volume                                                  * kInchesToMeters^3
//   energy (GetEnergy)                                      Jolt J -> * kMetersToInches^2
//   plane distance                                          * kInchesToMeters
//   density (kg/m^3), mass, friction, elasticity            unchanged
//
// ANGULAR FRAME CONVENTIONS (match IVP behavior exactly!)
//   IPhysicsObject::GetVelocity / SetVelocity / AddVelocity /
//   SetVelocityInstantaneous / GetImplicitVelocity angular part:
//       LOCAL (object) space, degrees/s.  Jolt stores world-space rad/s, so
//       convert with  JoltAngVelToSourceLocal() / SourceLocalAngVelToJolt().
//   IPhysicsObject::ApplyTorqueCenter: WORLD space angular impulse (deg).
//   CalculateForceOffset / CalculateVelocityOffset angular outputs: LOCAL space.
//   IMotionEvent::Simulate SIM_LOCAL_* results are local, SIM_GLOBAL_* world.
//
// Everything here is header-only and inline. Include via jolt_pch.h first.
//=============================================================================

#ifndef VPHYSICS_JOLT_CONVERT_H
#define VPHYSICS_JOLT_CONVERT_H
#ifdef _WIN32
#pragma once
#endif

#include "jolt_pch.h"

//-----------------------------------------------------------------------------
// Constants
//-----------------------------------------------------------------------------
constexpr float kInchesToMeters		= 0.0254f;
constexpr float kMetersToInches		= 1.0f / 0.0254f;
constexpr float kInchesToMetersSqr	= kInchesToMeters * kInchesToMeters;
constexpr float kMetersToInchesSqr	= kMetersToInches * kMetersToInches;
constexpr float kInchesToMetersCube	= kInchesToMeters * kInchesToMeters * kInchesToMeters;
constexpr float kMetersToInchesCube	= kMetersToInches * kMetersToInches * kMetersToInches;
constexpr float kDegToRad			= 0.01745329251994329577f;	// pi / 180
constexpr float kRadToDeg			= 57.2957795130823208768f;	// 180 / pi

// Source DIST_EPSILON for sweeps (engine's value, IVP g_PhysicsUnits.collisionSweepEpsilon)
constexpr float kCollisionSweepEpsilonInches	= 0.03125f;
// IVP global collision tolerance (vphysics/physics_environment.cpp: 0.25 in)
constexpr float kGlobalCollisionToleranceInches	= 0.25f;

//-----------------------------------------------------------------------------
// Scalars
//-----------------------------------------------------------------------------
inline float SourceToJoltDistance( float inches )	{ return inches * kInchesToMeters; }
inline float JoltToSourceDistance( float meters )	{ return meters * kMetersToInches; }
inline float SourceToJoltVolume( float in3 )		{ return in3 * kInchesToMetersCube; }
inline float JoltToSourceVolume( float m3 )			{ return m3 * kMetersToInchesCube; }
inline float SourceToJoltArea( float in2 )			{ return in2 * kInchesToMetersSqr; }
inline float JoltToSourceArea( float m2 )			{ return m2 * kMetersToInchesSqr; }
inline float SourceToJoltAngle( float degrees )		{ return degrees * kDegToRad; }
inline float JoltToSourceAngle( float radians )		{ return radians * kRadToDeg; }
// GetEnergy(): IVP returned 0.5*m*v^2 (J) converted with ConvertEnergyToHL (* in^2/m^2)
inline float JoltToSourceEnergy( float joules )		{ return joules * kMetersToInchesSqr; }

//-----------------------------------------------------------------------------
// Vectors: positions, velocities, linear impulses (scaled)
//-----------------------------------------------------------------------------
inline JPH::Vec3 SourceToJoltPosition( const Vector &v )
{
	return JPH::Vec3( v.x * kInchesToMeters, v.y * kInchesToMeters, v.z * kInchesToMeters );
}
inline JPH::RVec3 SourceToJoltRPosition( const Vector &v )
{
	return JPH::RVec3( v.x * kInchesToMeters, v.y * kInchesToMeters, v.z * kInchesToMeters );
}
inline Vector JoltToSourcePosition( JPH::Vec3Arg v )
{
	return Vector( v.GetX() * kMetersToInches, v.GetY() * kMetersToInches, v.GetZ() * kMetersToInches );
}
inline void JoltToSourcePosition( JPH::Vec3Arg v, Vector &out )
{
	out.Init( v.GetX() * kMetersToInches, v.GetY() * kMetersToInches, v.GetZ() * kMetersToInches );
}
// Velocities and linear impulses / forces use the same scale as positions.
inline JPH::Vec3 SourceToJoltVelocity( const Vector &v )	{ return SourceToJoltPosition( v ); }
inline Vector    JoltToSourceVelocity( JPH::Vec3Arg v )		{ return JoltToSourcePosition( v ); }
inline JPH::Vec3 SourceToJoltImpulse( const Vector &v )		{ return SourceToJoltPosition( v ); }
inline Vector    JoltToSourceImpulse( JPH::Vec3Arg v )		{ return JoltToSourcePosition( v ); }

//-----------------------------------------------------------------------------
// Vectors: directions / normals (no scale)
//-----------------------------------------------------------------------------
inline JPH::Vec3 SourceToJoltDirection( const Vector &v )	{ return JPH::Vec3( v.x, v.y, v.z ); }
inline Vector    JoltToSourceDirection( JPH::Vec3Arg v )	{ return Vector( v.GetX(), v.GetY(), v.GetZ() ); }
inline JPH::Float3 SourceToJoltFloat3( const Vector &v )	{ return JPH::Float3( v.x * kInchesToMeters, v.y * kInchesToMeters, v.z * kInchesToMeters ); }

//-----------------------------------------------------------------------------
// Angular quantities (deg <-> rad, no length scale). Frame is NOT changed here.
//-----------------------------------------------------------------------------
inline JPH::Vec3 SourceToJoltAngular( const AngularImpulse &a )
{
	return JPH::Vec3( a.x * kDegToRad, a.y * kDegToRad, a.z * kDegToRad );
}
inline AngularImpulse JoltToSourceAngular( JPH::Vec3Arg a )
{
	return AngularImpulse( a.GetX() * kRadToDeg, a.GetY() * kRadToDeg, a.GetZ() * kRadToDeg );
}
// World-space Jolt angular velocity (rad/s) -> Source local-space deg/s.
inline AngularImpulse JoltAngVelToSourceLocal( JPH::Vec3Arg worldRad, JPH::QuatArg bodyRotation )
{
	return JoltToSourceAngular( bodyRotation.InverseRotate( worldRad ) );
}
// Source local-space deg/s -> Jolt world-space rad/s.
inline JPH::Vec3 SourceLocalAngVelToJolt( const AngularImpulse &localDeg, JPH::QuatArg bodyRotation )
{
	return bodyRotation * SourceToJoltAngular( localDeg );
}

//-----------------------------------------------------------------------------
// Mass / inertia
//-----------------------------------------------------------------------------
// Public API inertia is kg*m^2 already (see header comment) -> identity.
inline JPH::Vec3 SourceToJoltInertia( const Vector &inertia )	{ return JPH::Vec3( fabsf(inertia.x), fabsf(inertia.y), fabsf(inertia.z) ); }
inline Vector    JoltToSourceInertia( JPH::Vec3Arg inertia )	{ return Vector( fabsf(inertia.GetX()), fabsf(inertia.GetY()), fabsf(inertia.GetZ()) ); }
// Only for data that is genuinely in kg*in^2.
inline JPH::Vec3 SourceToJoltInertiaInches( const Vector &kgIn2 )	{ return SourceToJoltInertia( kgIn2 ) * kInchesToMetersSqr; }
inline Vector    JoltToSourceInertiaInches( JPH::Vec3Arg kgM2 )		{ return JoltToSourceInertia( kgM2 ) * kMetersToInchesSqr; }

//-----------------------------------------------------------------------------
// Rotations
//   Source matrix3x4_t: m[row][col], columns 0/1/2 = forward/left/up axes,
//   column 3 = origin (inches). JPH::Mat44 is column-major with the same
//   column meaning. Source Quaternion (x,y,z,w) == JPH::Quat(x,y,z,w).
//-----------------------------------------------------------------------------
inline JPH::Quat SourceToJoltQuat( const Quaternion &q )	{ return JPH::Quat( q.x, q.y, q.z, q.w ); }
inline Quaternion JoltToSourceQuat( JPH::QuatArg q )		{ return Quaternion( q.GetX(), q.GetY(), q.GetZ(), q.GetW() ); }

inline JPH::Quat SourceToJoltRotation( const QAngle &angles )
{
	Quaternion q;
	AngleQuaternion( angles, q );
	return SourceToJoltQuat( q ).Normalized();
}
inline QAngle JoltToSourceRotation( JPH::QuatArg rot )
{
	// Go through a matrix: QuaternionAngles and MatrixAngles agree, but the
	// matrix path matches what IVP did (ConvertRotationToHL) at gimbal lock.
	matrix3x4_t m;
	QuaternionMatrix( JoltToSourceQuat( rot ), m );
	QAngle angles;
	MatrixAngles( m, angles );
	return angles;
}

// 3x3 rotation part only (translation ignored / zero).
inline JPH::Mat44 SourceToJoltRotationMatrix( const matrix3x4_t &m )
{
	return JPH::Mat44(
		JPH::Vec4( m[0][0], m[1][0], m[2][0], 0.0f ),
		JPH::Vec4( m[0][1], m[1][1], m[2][1], 0.0f ),
		JPH::Vec4( m[0][2], m[1][2], m[2][2], 0.0f ),
		JPH::Vec4( 0.0f, 0.0f, 0.0f, 1.0f ) );
}

// Full rigid transform, translation inches -> meters.
inline JPH::Mat44 SourceToJoltMatrix( const matrix3x4_t &m )
{
	return JPH::Mat44(
		JPH::Vec4( m[0][0], m[1][0], m[2][0], 0.0f ),
		JPH::Vec4( m[0][1], m[1][1], m[2][1], 0.0f ),
		JPH::Vec4( m[0][2], m[1][2], m[2][2], 0.0f ),
		JPH::Vec4( m[0][3] * kInchesToMeters, m[1][3] * kInchesToMeters, m[2][3] * kInchesToMeters, 1.0f ) );
}

inline void JoltToSourceMatrix( JPH::Mat44Arg in, matrix3x4_t &out )
{
	for ( int col = 0; col < 3; ++col )
	{
		JPH::Vec3 c = in.GetColumn3( col );
		out[0][col] = c.GetX();
		out[1][col] = c.GetY();
		out[2][col] = c.GetZ();
	}
	JPH::Vec3 t = in.GetTranslation();
	out[0][3] = t.GetX() * kMetersToInches;
	out[1][3] = t.GetY() * kMetersToInches;
	out[2][3] = t.GetZ() * kMetersToInches;
}

inline void JoltToSourceMatrix( JPH::RVec3Arg pos, JPH::QuatArg rot, matrix3x4_t &out )
{
	JoltToSourceMatrix( JPH::Mat44::sRotationTranslation( rot, JPH::Vec3( pos ) ), out );
}

inline JPH::Quat SourceMatrixToJoltQuat( const matrix3x4_t &m )
{
	Quaternion q;
	MatrixQuaternion( m, q );
	return SourceToJoltQuat( q ).Normalized();
}

inline Vector SourceMatrixOrigin( const matrix3x4_t &m ) { return Vector( m[0][3], m[1][3], m[2][3] ); }

//-----------------------------------------------------------------------------
// Planes. Source: dot(n,p) = d (inches). Jolt Plane: dot(n,p) + c = 0 (meters).
//-----------------------------------------------------------------------------
inline JPH::Plane SourceToJoltPlane( const Vector &normal, float dist )
{
	return JPH::Plane( SourceToJoltDirection( normal ), -dist * kInchesToMeters );
}
inline void JoltToSourcePlane( const JPH::Plane &plane, Vector *pNormal, float *pDist )
{
	if ( pNormal ) *pNormal = JoltToSourceDirection( plane.GetNormal() );
	if ( pDist )   *pDist   = -plane.GetConstant() * kMetersToInches;
}

//-----------------------------------------------------------------------------
// AABB
//-----------------------------------------------------------------------------
inline JPH::AABox SourceToJoltAABox( const Vector &mins, const Vector &maxs )
{
	return JPH::AABox( SourceToJoltPosition( mins ), SourceToJoltPosition( maxs ) );
}
inline void JoltToSourceAABox( const JPH::AABox &box, Vector *pMins, Vector *pMaxs )
{
	if ( pMins ) *pMins = JoltToSourcePosition( box.mMin );
	if ( pMaxs ) *pMaxs = JoltToSourcePosition( box.mMax );
}

//-----------------------------------------------------------------------------
// IVP space (.phy / VCollide data) -> Jolt space. IVP stores meters with
//   ivp = ( x, -z, y ) of Source axes, so Jolt(meters, Source axes) = ( ivp.x, ivp.z, -ivp.y ).
// These are what ivp_compact_reader.cpp uses for ledge vertices
// (IVP_Compact_Poly_Point, float k[3] + hesse), mass centers and rotation
// inertia stored in IVP_Compact_Surface.
//-----------------------------------------------------------------------------
inline JPH::Vec3 IVPToJoltPosition( float x, float y, float z )	{ return JPH::Vec3( x, z, -y ); }
inline JPH::Vec3 IVPToJoltPosition( const float *k )				{ return JPH::Vec3( k[0], k[2], -k[1] ); }
inline JPH::Vec3 IVPToJoltDirection( const float *k )			{ return JPH::Vec3( k[0], k[2], -k[1] ); }
// Rotation inertia diagonal: axis permutation only, magnitudes (IVP stores signed-ish values).
inline JPH::Vec3 IVPToJoltInertia( const float *k )				{ return JPH::Vec3( fabsf(k[0]), fabsf(k[2]), fabsf(k[1]) ); }
inline Vector    IVPToSourcePosition( const float *k )			{ return Vector( k[0] * kMetersToInches, k[2] * kMetersToInches, -k[1] * kMetersToInches ); }

// Jolt space -> IVP space (for CollideWrite / IVP-compatible serialization).
inline void JoltToIVPPosition( JPH::Vec3Arg v, float *k )	{ k[0] = v.GetX(); k[1] = -v.GetZ(); k[2] = v.GetY(); }
inline void JoltToIVPDirection( JPH::Vec3Arg v, float *k )	{ JoltToIVPPosition( v, k ); }
inline void SourceToIVPPosition( const Vector &v, float *k )	{ JoltToIVPPosition( SourceToJoltPosition( v ), k ); }
inline void JoltToIVPInertia( JPH::Vec3Arg v, float *k )	{ k[0] = fabsf(v.GetX()); k[1] = fabsf(v.GetZ()); k[2] = fabsf(v.GetY()); }

//-----------------------------------------------------------------------------
// Body user data <-> CJoltObject (defined in jolt_internal.h, declared here so
// convert.h users can cast without the full class).
//-----------------------------------------------------------------------------
class CJoltObject;
inline JPH::uint64 JoltUserDataFromObject( const CJoltObject *pObject )	{ return (JPH::uint64)(uintptr_t)pObject; }
inline CJoltObject *JoltObjectFromUserData( JPH::uint64 userData )		{ return (CJoltObject *)(uintptr_t)userData; }
inline CJoltObject *JoltObjectFromBody( const JPH::Body &body )			{ return JoltObjectFromUserData( body.GetUserData() ); }

#endif // VPHYSICS_JOLT_CONVERT_H
