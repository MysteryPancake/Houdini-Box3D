// SideFX constraint relationships (Glue, Hard, Spring, Bullet Soft, Cone Twist)
// mapped onto Box3D joints: the option table, the mapping per type and
// constraint_type, frame offsets, and that the mapped joints behave like the
// SideFX ones in a world.
#include "TestUtil.h"
#include "WorldTestUtil.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>

using namespace b3dop;

namespace
{

SideFXBody bodyOf( const Box3DWorld& w, BodyHandle h )
{
	SideFXBody b;
	float c[3] = {}, inertia[3] = {};
	if ( h && w.getMassDataByHandle( h, b.mass, c, inertia ) )
	{
		b.dynamic = true;
		b.inertia = ( inertia[0] + inertia[1] + inertia[2] ) / 3.0f;
	}
	return b;
}

// What the Houdini side does: map, offset the frames, create.
JointHandle make( Box3DWorld& w, SideFXType t, const SideFXSettings& s, ConstraintMode mode, BodyHandle a, BodyHandle b,
				  const JointFrame& fa, const JointFrame& fb )
{
	SideFXContext c;
	c.a = bodyOf( w, a );
	c.b = bodyOf( w, b );
	c.anchorDistance = static_cast<float>( std::sqrt( ( fb.pos[0] - fa.pos[0] ) * ( fb.pos[0] - fa.pos[0] ) +
													  ( fb.pos[1] - fa.pos[1] ) * ( fb.pos[1] - fa.pos[1] ) +
													  ( fb.pos[2] - fa.pos[2] ) * ( fb.pos[2] - fa.pos[2] ) ) );
	const SideFXJoint j = mapSideFX( t, s, mode, c );
	JointFrame adjA, adjB;
	sideFXFrameOffsets( j, fa, fb, adjA, adjB );
	return w.createJoint( j.type, a, b, applyFrameOffset( fa, adjA ), applyFrameOffset( fb, adjB ), j.settings );
}

} // namespace

int main()
{
	const int assertsBefore = Box3DWorld::assertCount();
	SideFXContext ctx;

	// ---- data types and the option table ----
	{
		for ( int i = 0; i < kSideFXTypeCount; ++i )
		{
			SideFXType t;
			CHECK( sideFXTypeFromDataType( sideFXDataType( SideFXType( i ) ), t ) && t == SideFXType( i ) );
			std::set<std::string> names;
			for ( const SideFXParam& p : sideFXParams() )
				if ( p.usedBy( SideFXType( i ) ) )
					CHECK( names.insert( p.name ).second );
		}
		SideFXType t;
		CHECK( !sideFXTypeFromDataType( "SIM_ConRelSoftAttach", t ) && !sideFXTypeFromDataType( nullptr, t ) );
		for ( const SideFXParam& p : sideFXParams() )
		{
			const int members = ( p.f ? 1 : 0 ) + ( p.i ? 1 : 0 ) + ( p.v ? 1 : 0 ) + ( p.q ? 1 : 0 );
			CHECK( members == 1 && p.types != 0 );
		}
		CHECK( constraintModeFromString( "position" ) == ConstraintMode::Position );
		CHECK( constraintModeFromString( "rotation" ) == ConstraintMode::Rotation );
		CHECK( constraintModeFromString( "all" ) == ConstraintMode::All );
		// Missing, empty or unknown: position, as SideFX's help says.
		CHECK( constraintModeFromString( "" ) == ConstraintMode::Position &&
			   constraintModeFromString( nullptr ) == ConstraintMode::Position &&
			   constraintModeFromString( "both" ) == ConstraintMode::Position );
		CHECK( defaultSideFXSettings( SideFXType::Glue ).strength == 10000.0f );
		CHECK( defaultSideFXSettings( SideFXType::Spring ).strength == 1.0f );
		// Glue Strength with a `strength` attribute (Bullet's getStrength).
		CHECK( combineGlueStrength( 10000.0f, 0.5f ) == 5000.0f ); // both positive
		CHECK( combineGlueStrength( -1.0f, 5000.0f ) == 5000.0f ); // node < 0: as is
		CHECK( combineGlueStrength( 10000.0f, -1.0f ) < 0.0f );	   // attribute < 0
		CHECK( combineGlueStrength( -1.0f, -1.0f ) < 0.0f );	   // never positive
		SideFXSettings a, b;
		b.maxTwist = 5.0f;
		CHECK( sameSideFXSettings( SideFXType::Glue, a, b ) && !sameSideFXSettings( SideFXType::ConeTwist, a, b ) );
	}

	// ---- mapping ----
	{
		SideFXSettings s;
		// Glue: rigid weld holding the offset that never breaks by force: the
		// wrapper breaks it on the impulse of the hits it takes (Box3DGlue.h).
		SideFXJoint j = mapSideFX( SideFXType::Glue, s, ConstraintMode::Position, ctx );
		CHECK( j.type == JointType::Weld && !j.settings.enableLinearSpring && !j.settings.enableAngularSpring );
		CHECK( j.holdSeparation && !j.settings.collideConnected );
		CHECK( j.settings.forceThreshold < 0.0f && j.settings.torqueThreshold < 0.0f );
		s.strength = 0.0f; // whatever the strength: the weld itself never breaks
		CHECK( mapSideFX( SideFXType::Glue, s, ConstraintMode::All, ctx ).settings.forceThreshold < 0.0f );
		// Glue's options: Houdini's defaults, and the table reads them.
		const SideFXSettings gd = defaultSideFXSettings( SideFXType::Glue );
		CHECK( gd.impulseHalfLife == 0.1f && gd.propagateRate == 1.0f && gd.propagationIterations == 1 );
		int glueOptions = 0;
		for ( const SideFXParam& p : sideFXParams() )
			if ( p.usedBy( SideFXType::Glue ) )
				++glueOptions;
		CHECK( glueOptions == 4 ); // strength, impulse_halflife, propagate_rate, iterations

		// Hard, by constraint_type.
		s = SideFXSettings();
		j = mapSideFX( SideFXType::Hard, s, ConstraintMode::All, ctx );
		CHECK( j.type == JointType::Weld && !j.holdSeparation && j.separation == 1.0f && j.settings.collideConnected );
		{
			SideFXSettings noRest;
			noRest.restLength = 0.0f; // no rest length: the anchors are brought together
			const SideFXJoint h = mapSideFX( SideFXType::Hard, noRest, ConstraintMode::All, ctx );
			CHECK( h.type == JointType::Weld && !h.holdSeparation && h.separation < 0.0f ); // frames on the anchors
		}
		// Position with a rest length: Bullet pins anchor B to a point the rest
		// length from anchor A along a direction fixed in A (a ball joint, anchor
		// A's frame shifted); with the anchors on top of each other it has no
		// direction and keeps the distance along the line.
		j = mapSideFX( SideFXType::Hard, s, ConstraintMode::Position, ctx );
		CHECK( j.type == JointType::Spherical && j.separation == 1.0f && j.offsetOnA );
		{
			SideFXContext together = ctx;
			together.anchorDistance = 0.0f;
			const SideFXJoint d = mapSideFX( SideFXType::Hard, s, ConstraintMode::Position, together );
			CHECK( d.type == JointType::Spherical && d.separation == 1.0f && d.offsetOnA && d.reaim );
			together.anchorDistance = 2.0f;
			CHECK( mapSideFX( SideFXType::Hard, s, ConstraintMode::Position, together ).type == JointType::Spherical );
		}
		s.restLength = 0.0f;
		s.disableCollisions = 1;
		j = mapSideFX( SideFXType::Hard, s, ConstraintMode::Position, ctx );
		CHECK( j.type == JointType::Spherical && !j.settings.enableConeLimit && !j.settings.collideConnected );
		j = mapSideFX( SideFXType::Hard, s, ConstraintMode::Rotation, ctx );
		CHECK( j.type == JointType::Motor && j.settings.linearStiffness == 0.0f && j.settings.maxSpringForce == 0.0f );
		CHECK( j.settings.angularStiffness > 0.0f && j.settings.maxSpringTorque > 1e30f );
		CHECK( j.settings.maxVelocityForce == 0.0f && j.settings.maxVelocityTorque == 0.0f );

		// Soft: Hz straight through; the angular override.
		s = SideFXSettings();
		s.stiffness = 4.0f;
		s.dampingRatio = 0.5f;
		s.angularStiffness = 7.0f;
		s.angularDampingRatio = 0.25f;
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::All, ctx );
		CHECK( j.type == JointType::Motor && j.separation == 1.0f && !j.holdSeparation );
		CHECK( j.settings.linearStiffness == 4.0f && j.settings.angularStiffness == 4.0f &&
			   j.settings.angularDampingRatio == 0.5f );
		s.enableAngular = 1;
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::All, ctx );
		CHECK( j.settings.angularStiffness == 7.0f && j.settings.angularDampingRatio == 0.25f );
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::Position, ctx );
		CHECK( j.type == JointType::Motor && j.settings.linearStiffness == 4.0f &&
			   j.settings.angularStiffness == 0.0f && j.separation == 1.0f && j.offsetOnA );
		{
			SideFXContext together = ctx;
			together.anchorDistance = 0.0f;
			j = mapSideFX( SideFXType::Soft, s, ConstraintMode::Position, together );
			CHECK( j.type == JointType::Motor && j.settings.linearStiffness == 4.0f &&
				   j.settings.angularStiffness == 0.0f && j.offsetOnA && j.reaim );
		}
		s.restLength = 0.0f;
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::Position, ctx );
		CHECK( j.type == JointType::Motor && j.settings.linearStiffness == 4.0f &&
			   j.settings.angularStiffness == 0.0f );
		CHECK( j.settings.maxSpringTorque == 0.0f );
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::Rotation, ctx );
		CHECK( j.type == JointType::Motor && j.settings.linearStiffness == 0.0f &&
			   j.settings.angularStiffness == 7.0f );
		j = mapSideFX( SideFXType::Soft, s, ConstraintMode::All, ctx );
		CHECK( j.separation < 0.0f ); // rest length 0: frames stay on the anchors

		// Spring: k, c -> Hz, damping ratio from the masses (one dynamic body: its
		// own mass; two: reduced).
		s = SideFXSettings();
		s.strength = 100.0f;
		s.damping = 2.0f;
		s.restLength = 0.0f;
		SideFXContext c2 = ctx;
		c2.a.dynamic = false;
		c2.b.dynamic = true;
		c2.b.mass = 1.0f;
		c2.b.inertia = 0.25f;
		j = mapSideFX( SideFXType::Spring, s, ConstraintMode::All, c2 );
		CHECK( near( j.settings.linearStiffness, 10.0 / 6.283185307, 1e-4 ) &&
			   near( j.settings.linearDampingRatio, 0.1, 1e-5 ) );
		CHECK( near( j.settings.angularStiffness, 20.0 / 6.283185307, 1e-4 ) &&
			   near( j.settings.angularDampingRatio, 0.2, 1e-5 ) );
		c2.a = c2.b;
		c2.a.mass = c2.b.mass = 2.0f;
		j = mapSideFX( SideFXType::Spring, s, ConstraintMode::Position, c2 );
		CHECK( near( j.settings.linearStiffness, 10.0 / 6.283185307,
					 1e-4 ) ); // reduced mass 1
		c2.a.dynamic = c2.b.dynamic = false;
		j = mapSideFX( SideFXType::Spring, s, ConstraintMode::Position, c2 );
		CHECK( j.settings.linearStiffness == 0.0f ); // nothing can move: no spring

		// Cone twist: an elliptical cone, Max Out Rotation toward x (the up axis)
		// and Max Up Rotation toward y, 180 = none; twist symmetric.
		s = SideFXSettings();
		j = mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx );
		CHECK( j.type == JointType::Spherical && !j.settings.enableConeLimit );
		CHECK( j.settings.enableTwistLimit && j.settings.lowerTwistAngle == 0.0f &&
			   j.settings.upperTwistAngle == 0.0f );
		// Rest Length (Bullet's, as a Hard position joint's): anchor A's frame shifted when the anchors start
		// apart; anchors at one point stay together.
		CHECK( j.separation == 1.0f && j.offsetOnA && !j.reaim );
		SideFXContext together = ctx;
		together.anchorDistance = 0.0f;
		CHECK( mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, together ).separation < 0.0f );
		s.restLength = 0.0f;
		CHECK( mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx ).separation < 0.0f );
		s.restLength = 1.0f;
		s.maxUpRotation = 40.0f;
		s.maxOutRotation = 25.0f;
		s.maxTwist = 180.0f;
		j = mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx );
		CHECK( j.settings.enableConeLimit && j.settings.ellipticalCone &&
			   near( j.settings.coneAngle, 25.0 * kDegToRad, 1e-6 ) &&
			   near( j.settings.coneAngleY, 40.0 * kDegToRad, 1e-6 ) && !j.settings.enableTwistLimit );
		s.maxTwist = 30.0f;
		j = mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx );
		CHECK( near( j.settings.lowerTwistAngle, -30.0 * kDegToRad, 1e-6 ) &&
			   near( j.settings.upperTwistAngle, 30.0 * kDegToRad, 1e-6 ) );
		// Bullet's twist axis (x by default) becomes Box3D's z; the up axis becomes
		// x.
		const float zAxis[3] = { 0, 0, 1 }, xAxis[3] = { 1, 0, 0 };
		float tz[3] = {}, tx[3] = {};
		quatRotate( j.rotA, zAxis, tz );
		quatRotate( j.rotA, xAxis, tx );
		CHECK( near( tz[0], 1, 1e-5 ) && near( tz[1], 0, 1e-5 ) && near( tz[2], 0, 1e-5 ) );
		CHECK( near( tx[0], 0, 1e-5 ) && near( tx[1], 1, 1e-5 ) && near( tx[2], 0, 1e-5 ) );
		s.goalTwistAxis[0] = 0;
		s.goalTwistAxis[1] = -2;
		s.goalTwistAxis[2] = 0; // not unit, up not perpendicular
		s.goalUpAxis[0] = 1;
		s.goalUpAxis[1] = 1;
		s.goalUpAxis[2] = 0;
		j = mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx );
		quatRotate( j.rotB, zAxis, tz );
		quatRotate( j.rotB, xAxis, tx );
		CHECK( near( tz[1], -1, 1e-5 ) && near( tx[0], 1, 1e-5 ) && near( tx[1], 0, 1e-5 ) );
		s.goalUpAxis[0] = 0;
		s.goalUpAxis[1] = 1; // up parallel to twist
		j = mapSideFX( SideFXType::ConeTwist, s, ConstraintMode::All, ctx );
		quatRotate( j.rotB, zAxis, tz );
		CHECK( near( tz[1], -1, 1e-5 ) && std::isfinite( j.rotB[3] ) );

		// The world as point 0 and a body as point 1 (swapEnds): Bullet's first body is the body,
		// so frame A (the world) has the goal axes, frame B the constrained ones, and the Rest
		// Length shift is on B.
		SideFXSettings sw = SideFXSettings();
		sw.goalTwistAxis[0] = 0;
		sw.goalTwistAxis[1] = 1;
		sw.goalTwistAxis[2] = 0;
		sw.goalUpAxis[0] = 0;
		sw.goalUpAxis[1] = 0;
		sw.goalUpAxis[2] = 1;
		SideFXContext swapped = ctx;
		swapped.swapEnds = true;
		SideFXJoint plain = mapSideFX( SideFXType::ConeTwist, sw, ConstraintMode::All, ctx );
		j = mapSideFX( SideFXType::ConeTwist, sw, ConstraintMode::All, swapped );
		CHECK( near( j.rotB[0], plain.rotA[0], 1e-6 ) && near( j.rotB[3], plain.rotA[3], 1e-6 ) );
		CHECK( near( j.rotA[0], plain.rotB[0], 1e-6 ) && near( j.rotA[3], plain.rotB[3], 1e-6 ) );
		CHECK( plain.offsetOnA && !plain.offsetOnB && !j.offsetOnA && j.offsetOnB && j.separation == plain.separation );
		// ... and anchor B moves toward A by all of the Rest Length.
		JointFrame fa, fb, adjA, adjB;
		fb.pos[0] = 2.0;
		sideFXFrameOffsets( j, fa, fb, adjA, adjB );
		CHECK( near( adjA.pos[0], 0.0, 1e-6 ) && near( adjB.pos[0], -1.0, 1e-6 ) );
		// The motor's target is the other way round: Bullet's turn inverted, in every component, for both targets.
		SideFXSettings mv = SideFXSettings();
		mv.motorEnabled = 1;
		mv.motorHasTargetPrev = 1;
		const float turn[4] = { 0.1f, 0.2f, 0.3f, std::sqrt( 1.0f - 0.14f ) };
		const float prevTurn[4] = { -0.3f, 0.1f, 0.2f, std::sqrt( 1.0f - 0.14f ) };
		for ( int k = 0; k < 4; ++k )
		{
			mv.motorTarget[k] = turn[k];
			mv.motorTargetPrev[k] = prevTurn[k];
		}
		const ConeTwistMotor direct = coneTwistMotor( mv ), flipped = coneTwistMotor( mv, false, false, true );
		for ( int k = 0; k < 3; ++k )
			CHECK( near( flipped.target[k], -direct.target[k], 1e-6 ) &&
				   near( flipped.targetPrev[k], -direct.targetPrev[k], 1e-6 ) );
		CHECK( near( flipped.target[3], direct.target[3], 1e-6 ) &&
			   near( flipped.targetPrev[3], direct.targetPrev[3], 1e-6 ) );
		CHECK( std::fabs( direct.target[0] ) > 0.05 && std::fabs( direct.target[1] ) > 0.05 &&
			   std::fabs( direct.target[2] ) > 0.05 );
	}

	// ---- frame offsets ----
	{
		const float q[4] = { 0.2f, 0.5f, -0.1f, 0.8366600f }; // ~unit
		SideFXJoint j;
		j.holdSeparation = true;
		j.rotA[0] = 0.0f;
		j.rotA[1] = 0.7071068f;
		j.rotA[2] = 0.0f;
		j.rotA[3] = 0.7071068f;
		const JointFrame fa = frame( 1, 2, 3, q ), fb = frame( 4, 2, -1, kQid );
		JointFrame adjA, adjB;
		sideFXFrameOffsets( j, fa, fb, adjA, adjB );
		const JointFrame ja = applyFrameOffset( fa, adjA ), jb = applyFrameOffset( fb, adjB );
		// Holding the separation: both frames at the midpoint.
		CHECK( near( ja.pos[0], 2.5, 1e-5 ) && near( ja.pos[2], 1.0, 1e-5 ) && near( jb.pos[0], 2.5, 1e-5 ) &&
			   near( jb.pos[2], 1.0, 1e-5 ) );
		// Undo gives the anchors back.
		const JointFrame ba = removeFrameOffset( ja, adjA ), bb = removeFrameOffset( jb, adjB );
		CHECK( near( ba.pos[0], 1, 1e-5 ) && near( ba.pos[1], 2, 1e-5 ) && near( ba.pos[2], 3, 1e-5 ) &&
			   !quatsDiffer( ba.rot, fa.rot, 1e-5 ) );
		CHECK( near( bb.pos[0], 4, 1e-5 ) && near( bb.pos[2], -1, 1e-5 ) && !quatsDiffer( bb.rot, fb.rot, 1e-5 ) );
		// A separation: frames meet when the anchors are that far apart (here 5
		// apart, rest 2).
		j = SideFXJoint();
		j.separation = 2.0f;
		sideFXFrameOffsets( j, fa, fb, adjA, adjB );
		const JointFrame ka = applyFrameOffset( fa, adjA ), kb = applyFrameOffset( fb, adjB );
		CHECK( near( dist( ka.pos, fa.pos ), 1.0, 1e-5 ) && near( dist( kb.pos, fb.pos ), 1.0, 1e-5 ) );
		CHECK( near( dist( ka.pos, kb.pos ), 3.0, 1e-5 ) );
		// offsetOnA: anchor A's frame is shifted by all of the separation toward
		// anchor B, anchor B's stays (a pin at a point fixed in A).
		j = SideFXJoint();
		j.separation = 2.0f;
		j.offsetOnA = true;
		sideFXFrameOffsets( j, fa, fb, adjA, adjB );
		const JointFrame oa = applyFrameOffset( fa, adjA ), ob = applyFrameOffset( fb, adjB );
		CHECK( near( dist( oa.pos, fa.pos ), 2.0, 1e-5 ) && near( dist( ob.pos, fb.pos ), 0.0, 1e-6 ) );
		CHECK( near( dist( oa.pos, fb.pos ), 3.0, 1e-4 ) ); // 5 apart, 2 closer
		j.offsetOnA = false;
		// A re-aimed joint (the rest anchors together) has no shift while the
		// anchors are together, and one along their line once they are apart.
		j = SideFXJoint();
		j.separation = 2.0f;
		j.offsetOnA = true;
		j.reaim = true;
		sideFXFrameOffsets( j, frame( 1, 1, 1 ), frame( 1, 1, 1 ), adjA, adjB );
		CHECK( isIdentityOffset( adjA ) && isIdentityOffset( adjB ) );
		sideFXFrameOffsets( j, frame( 0, 0, 0 ), frame( 0, -3, 0 ), adjA, adjB );
		CHECK( near( adjA.pos[1], -2.0, 1e-6 ) && isIdentityOffset( adjB ) );
		j.reaim = false;
		j.offsetOnA = false;
		// Nothing to do: identity offsets.
		sideFXFrameOffsets( SideFXJoint(), fa, fb, adjA, adjB );
		CHECK( isIdentityOffset( adjA ) && isIdentityOffset( adjB ) );
		// Anchors on top of each other with a separation: along anchor A's x axis.
		j.separation = 2.0f;
		sideFXFrameOffsets( j, frame( 0, 0, 0 ), frame( 0, 0, 0 ), adjA, adjB );
		CHECK( near( adjA.pos[0], 1, 1e-6 ) && near( adjB.pos[0], -1, 1e-6 ) );
	}

	// ---- in a world ----
	WorldSettings ws;
	{
		// Glue between two pieces anchored at their centres: they fall together,
		// still 1 apart (a plain weld at those anchors would pull the centres
		// together).
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle a = box( w, 0, 5, 0 ), b = box( w, 1, 5, 0 );
		CHECK( make( w, SideFXType::Glue, SideFXSettings(), ConstraintMode::All, a, b, frame( 0, 5, 0 ),
					 frame( 1, 5, 0 ) ) != 0 );
		steps( w, 60 );
		double pa[3], pb[3];
		pos( w, a, pa );
		pos( w, b, pb );
		CHECK( pa[1] < 4.0 && near( dist( pa, pb ), 1.0, 2e-3 ) );
		std::printf( "glue: centres %.4f apart after falling\n", dist( pa, pb ) );
	}
	{
		// Glue does not break under steady load: a piece hanging from the world by
		// a glue with a tiny strength (its weight is no hit) is still held.
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle b = box( w, 0, 5, 0 );
		SideFXSettings s;
		s.strength = 0.001f; // far below the weight times a step
		int marker = 0;
		SideFXContext c;
		c.b = bodyOf( w, b );
		const SideFXJoint j = mapSideFX( SideFXType::Glue, s, ConstraintMode::All, c );
		JointFrame adjA, adjB;
		sideFXFrameOffsets( j, frame( 0, 5, 0 ), frame( 0, 5, 0 ), adjA, adjB );
		CHECK( w.createJoint( j.type, 0, b, frame( 0, 5, 0 ), frame( 0, 5, 0 ), j.settings, &marker ) != 0 );
		steps( w, 60 );
		std::vector<void*> broken;
		w.brokenJoints( broken );
		double p[3];
		pos( w, b, p );
		CHECK( broken.empty() && near( p[1], 5.0, 1e-2 ) );
	}
	{
		// Soft "all" with a rest length, no gravity: two pieces 1 apart settle 2
		// apart.
		WorldSettings zg = ws;
		zg.gravity[1] = 0.0f;
		Box3DWorld w;
		CHECK( w.create( zg ) );
		const BodyHandle a = box( w, 0, 5, 0 ), b = box( w, 1, 5, 0 );
		SideFXSettings s;
		s.restLength = 2.0f;
		s.stiffness = 3.0f;
		s.dampingRatio = 1.0f;
		CHECK( make( w, SideFXType::Soft, s, ConstraintMode::All, a, b, frame( 0, 5, 0 ), frame( 1, 5, 0 ) ) != 0 );
		steps( w, 300 );
		double pa[3], pb[3];
		pos( w, a, pa );
		pos( w, b, pb );
		CHECK( near( dist( pa, pb ), 2.0, 1e-2 ) );
		std::printf( "soft all, rest length 2: %.4f apart\n", dist( pa, pb ) );
	}
	{
		// Soft "position", no rest length, hanging from the world: sags g / (2 pi
		// f)^2.
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle b = box( w, 0, 5, 0 );
		SideFXSettings s;
		s.restLength = 0.0f;
		s.stiffness = 2.0f;
		s.dampingRatio = 1.0f;
		CHECK( make( w, SideFXType::Soft, s, ConstraintMode::Position, 0, b, frame( 0, 5, 0 ), frame( 0, 5, 0 ) ) !=
			   0 );
		steps( w, 400 );
		double p[3];
		pos( w, b, p );
		const double omega = 6.283185307 * 2.0, sag = 9.80665 / ( omega * omega );
		CHECK( near( 5.0 - p[1], sag, 0.1 * sag ) );
		std::printf( "soft position: sag %.4f (spring theory %.4f)\n", 5.0 - p[1], sag );
	}
	{
		// Spring (Hooke's k on the body's mass), hanging: sags m g / k.
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle b = box( w, 0, 5, 0 );
		const SideFXBody body = bodyOf( w, b );
		SideFXSettings s;
		s.restLength = 0.0f;
		s.strength = 50.0f * body.mass;
		s.damping = 2.0f * std::sqrt( s.strength * body.mass ); // critical
		CHECK( make( w, SideFXType::Spring, s, ConstraintMode::Position, 0, b, frame( 0, 5, 0 ), frame( 0, 5, 0 ) ) !=
			   0 );
		steps( w, 400 );
		double p[3];
		pos( w, b, p );
		const double sag = body.mass * 9.80665 / s.strength;
		CHECK( near( 5.0 - p[1], sag, 0.1 * sag ) );
		std::printf( "spring: sag %.4f (m g / k %.4f)\n", 5.0 - p[1], sag );
	}
	{
		// Hard "position" with a rest length, anchors apart: Bullet pins the box's
		// anchor to a point 1.5 from the world anchor along +x, so a box hanging
		// by its top face stays where it is (a distance joint would swing it round
		// the world anchor).
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle b = box( w, 1.5, 5, 0 );
		SideFXSettings s;
		s.restLength = 1.5f;
		CHECK( make( w, SideFXType::Hard, s, ConstraintMode::Position, 0, b, frame( 0, 5.5, 0 ),
					 frame( 1.5, 5.5, 0 ) ) != 0 );
		steps( w, 45 );
		double p[3];
		pos( w, b, p );
		const double pin[3] = { 1.5, 5, 0 };
		CHECK( near( dist( p, pin ), 0.0, 1e-2 ) );
		std::printf( "hard position pin: %.4f from where it hangs\n", dist( p, pin ) );
	}
	{
		// Hard "position" with a rest length and both anchors at one point: no
		// direction at rest, so the pin is on the anchors until the box's weight
		// opens a gap, and then (aimed again each frame) the Rest Length along
		// that line: the anchor ends 1 below the world anchor and stays there.
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle b = box( w, 1, 5, 0 );
		SideFXSettings s;
		s.restLength = 1.0f;
		const JointHandle h =
			make( w, SideFXType::Hard, s, ConstraintMode::Position, 0, b, frame( 0, 5, 0 ), frame( 0, 5, 0 ) );
		CHECK( h != 0 );
		double shift[3] = { 0, 0, 0 };
		for ( int i = 0; i < 90; ++i )
		{
			w.reaimJointFrameA( h, 1.0f, kSideFXAimMinDistance, shift );
			steps( w, 1 );
		}
		JointFrame a, bf;
		CHECK( w.jointWorldFrames( h, a, bf ) );
		const double anchor[3] = { a.pos[0] - shift[0], a.pos[1] - shift[1], a.pos[2] - shift[2] };
		// The box's anchor 1 below the world anchor, pinned to the shifted frame.
		CHECK( near( dist( bf.pos, anchor ), 1.0, 0.05 ) && bf.pos[1] < 4.1 );
		CHECK( dist( a.pos, bf.pos ) < 0.05 );
		std::printf( "hard position, anchors together: the anchor is %.3f from "
					 "where it began, shift (%.2f, %.2f, %.2f)\n",
					 dist( bf.pos, anchor ), shift[0], shift[1], shift[2] );
	}
	{
		// The same with turned frames: a static body turned 90 degrees about z for
		// body A and both anchor frames turned 90 degrees about y, so the shift is
		// in the frame's axes (not the body's or the world's) and has to be turned
		// into the body's to move the pin. The anchor still ends 1 below.
		Box3DWorld w;
		CHECK( w.create( ws ) );
		BodySettings fixed;
		fixed.type = BodySettings::Type::Static;
		const double pa[3] = { 0, 5, 0 };
		const float qz[4] = { 0, 0, 0.70710678f, 0.70710678f };
		const BodyHandle a = w.createBody( fixed, pa, qz );
		ShapeSpec spec;
		spec.type = ShapeType::Box;
		spec.halfExtents[0] = spec.halfExtents[1] = spec.halfExtents[2] = 0.25f;
		w.createShape( a, fixed, spec );
		const BodyHandle b = box( w, 1, 5, 0 );
		const float qy[4] = { 0, 0.70710678f, 0, 0.70710678f };
		SideFXSettings s;
		s.restLength = 1.0f;
		const JointHandle h =
			make( w, SideFXType::Hard, s, ConstraintMode::Position, a, b, frame( 0, 5, 0, qy ), frame( 0, 5, 0, qy ) );
		CHECK( h != 0 );
		double shift[3] = { 0, 0, 0 };
		for ( int i = 0; i < 90; ++i )
		{
			w.reaimJointFrameA( h, 1.0f, kSideFXAimMinDistance, shift );
			steps( w, 1 );
		}
		JointFrame fa, fb;
		CHECK( w.jointWorldFrames( h, fa, fb ) );
		double turned[3];
		quatRotate( fa.rot, shift, turned );
		const double anchor[3] = { fa.pos[0] - turned[0], fa.pos[1] - turned[1], fa.pos[2] - turned[2] };
		CHECK( near( dist( fb.pos, anchor ), 1.0, 0.05 ) && fb.pos[1] < anchor[1] - 0.9 );
		CHECK( dist( fa.pos, fb.pos ) < 0.05 );
	}
	{
		// Cone twist hanging straight down (twist axis -y, up axis x), kicked
		// sideways: an elliptical cone. Toward the up axis (x) it swings about the
		// out axis, held by Max Out Rotation (45); toward the out axis (z) by Max
		// Up Rotation (20). Box3D's limits are soft, so a hard kick overshoots by a
		// few degrees.
		for ( int toward = 0; toward < 2; ++toward )
		{
			Box3DWorld w;
			CHECK( w.create( ws ) );
			const BodyHandle b = box( w, 0, 4, 0 );
			SideFXSettings s;
			for ( float* ax : { s.goalTwistAxis, s.constrainedTwistAxis } )
			{
				ax[0] = 0;
				ax[1] = -1;
				ax[2] = 0;
			}
			for ( float* ax : { s.goalUpAxis, s.constrainedUpAxis } )
			{
				ax[0] = 1;
				ax[1] = 0;
				ax[2] = 0;
			}
			s.maxUpRotation = 20.0f;
			s.maxOutRotation = 45.0f;
			s.maxTwist = 180.0f;
			CHECK( make( w, SideFXType::ConeTwist, s, ConstraintMode::All, 0, b, frame( 0, 5, 0 ), frame( 0, 5, 0 ) ) !=
				   0 );
			const float kick[3] = { toward == 0 ? 4.0f : 0.0f, 0, toward == 1 ? 3.0f : 0.0f }, none[3] = { 0, 0, 0 };
			w.setVelocityByHandle( b, kick, none );
			double worst = 0.0;
			for ( int i = 0; i < 120; ++i )
			{
				w.step( kDt );
				double p[3];
				pos( w, b, p );
				const double dx = p[0], dy = p[1] - 5.0, dz = p[2];
				const double ang = std::acos( -dy / std::sqrt( dx * dx + dy * dy + dz * dz ) ) * kRadToDeg;
				worst = std::max( worst, ang );
			}
			const double limit = toward == 0 ? 45.0 : 20.0;
			CHECK( worst > limit - 1.0 && worst < limit + 3.0 );
			std::printf( "cone twist (%.0f deg toward %s): swung at most %.2f "
						 "degrees\n",
						 limit, toward == 0 ? "up" : "out", worst );
		}
	}

	// Cone Twist motor: off by default; a turn about Bullet's twist / out / up
	// axes is one about the spherical joint's -z / y / -x (its axes z / -y / x,
	// the turn inverted); each Bullet substep corrects substep / Correction Time
	// of what is left; Target Current Pose holds; the torque is Max Impulse per
	// Bullet substep, times the inertia with Ignore Mass.
	{
		const float dt = 1.0f / 24.0f, identity[4] = { 0, 0, 0, 1 };
		const float half = 15.0f * 3.14159265f / 180.0f, angle = 2.0f * half;
		SideFXSettings s;
		float v[3];
		coneTwistMotorVelocity( coneTwistMotor( s ), identity, dt, v );
		CHECK( !coneTwistMotor( s ).on && v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f );
		s.motorEnabled = 1;
		s.motorCorrectionTime = 1e-4f; // reached in one substep
		const float axes[3][3] = { { 0, 0, -1 }, { 0, 1, 0 }, { -1, 0, 0 } };
		for ( int axis = 0; axis < 3; ++axis )
		{
			for ( int k = 0; k < 3; ++k )
				s.motorTarget[k] = k == axis ? std::sin( half ) : 0.0f;
			s.motorTarget[3] = std::cos( half );
			coneTwistMotorVelocity( coneTwistMotor( s ), identity, dt, v );
			for ( int k = 0; k < 3; ++k )
				CHECK( std::fabs( v[k] - axes[axis][k] * angle / dt ) < 1e-3f * angle / dt );
		}
		// The target is clamped to the limits: twist to Max Twist, the swing along
		// its axis to the Out / Up ellipse; spans under 0.05 rad are not clamped.
		{
			SideFXSettings c = s;
			c.maxTwist = 10.0f;
			c.maxOutRotation = 15.0f;
			c.maxUpRotation = 20.0f;
			const float turns[3][4] = { { std::sin( half ), 0, 0, std::cos( half ) },
										{ 0, std::sin( half ), 0, std::cos( half ) },
										{ 0, 0, std::sin( half ), std::cos( half ) } };
			const float limits[3] = { 10.0f, 15.0f, 20.0f };
			for ( int axis = 0; axis < 3; ++axis )
			{
				std::copy( turns[axis], turns[axis] + 4, c.motorTarget );
				coneTwistMotorVelocity( coneTwistMotor( c ), identity, dt, v );
				const float got = std::sqrt( v[0] * v[0] + v[1] * v[1] + v[2] * v[2] ) * dt;
				CHECK( std::fabs( got - limits[axis] * kDegToRad ) < 1e-3f );
			}
			c.maxTwist = 2.0f; // under 0.05 rad: not clamped
			std::copy( turns[0], turns[0] + 4, c.motorTarget );
			coneTwistMotorVelocity( coneTwistMotor( c ), identity, dt, v );
			CHECK( std::fabs( std::fabs( v[2] ) * dt - angle ) < 1e-3f );
		}
		// Both ends on mirrored rig transforms: the turn is the same one seen through
		// a half turn about the frame's y axis (x and z reversed).
		{
			SideFXSettings mir = s;
			const float mixed[4] = { 0.2f, -0.15f, 0.1f, std::sqrt( 1.0f - 0.0725f ) };
			std::copy( mixed, mixed + 4, mir.motorTarget );
			float plain[3], mirrored[3];
			coneTwistMotorVelocity( coneTwistMotor( mir ), identity, dt, plain );
			coneTwistMotorVelocity( coneTwistMotor( mir, true, true ), identity, dt, mirrored );
			CHECK( std::fabs( mirrored[0] + plain[0] ) < 1e-3f && std::fabs( mirrored[1] - plain[1] ) < 1e-3f &&
				   std::fabs( mirrored[2] + plain[2] ) < 1e-3f );
		}
		s.motorCorrectionTime = 0.8f; // a fraction of the way in one step
		coneTwistMotorVelocity( coneTwistMotor( s ), identity, dt, v );
		const float alpha = dt / kSideFXMotorSubsteps / 0.8f;
		const float reached = 1.0f - std::pow( 1.0f - alpha, static_cast<float>( kSideFXMotorSubsteps ) );
		CHECK( std::fabs( v[0] + angle * reached / dt ) < 1e-4f && v[1] == 0.0f && v[2] == 0.0f );
		// Already at the target: nothing to do.
		ConeTwistMotor m = coneTwistMotor( s );
		coneTwistMotorVelocity( m, m.target, dt, v );
		CHECK( std::fabs( v[0] ) < 1e-5f && std::fabs( v[1] ) < 1e-5f && std::fabs( v[2] ) < 1e-5f );
		// A moving target (Use Previous Target): the joint moves with it, whatever
		// the Correction Time, plus its share of the gap; never past the target,
		// and one already there stays.
		{
			SideFXSettings mv = s;
			mv.motorHasTargetPrev = 1;
			mv.motorCorrectionTime = 1e6f; // no correction: the target's move alone
			for ( float& c : mv.motorTargetPrev )
				c = 0.0f;
			mv.motorTargetPrev[3] = 1.0f; // from no turn to the target: there in one step
			coneTwistMotorVelocity( coneTwistMotor( mv ), identity, dt, v );
			CHECK( std::fabs( std::fabs( v[0] ) * dt - angle ) < 1e-4f );
			const ConeTwistMotor at = coneTwistMotor( mv );
			coneTwistMotorVelocity( at, at.target, dt, v ); // there already
			CHECK( std::fabs( v[0] ) < 1e-5f && std::fabs( v[1] ) < 1e-5f && std::fabs( v[2] ) < 1e-5f );
			coneTwistMotorVelocity( at, at.targetPrev, dt, v ); // behind it: on to it, not past
			CHECK( std::fabs( std::fabs( v[0] ) * dt - angle ) < 1e-4f );
			// A target moving away (from twice the turn back to it) still pulls the
			// joint toward it, at its speed: there in one step.
			const float twice[4] = { std::sin( 2.0f * half ), 0, 0, std::cos( 2.0f * half ) };
			std::copy( twice, twice + 4, mv.motorTargetPrev );
			for ( int k = 0; k < 4; ++k )
				mv.motorTarget[k] = k == 0 ? std::sin( half ) : k == 3 ? std::cos( half ) : 0.0f;
			const ConeTwistMotor away = coneTwistMotor( mv );
			coneTwistMotorVelocity( away, identity, dt, v );
			float landed[4];
			const float turn[4] = { v[0] * dt, v[1] * dt, v[2] * dt };
			const float turnLen = std::sqrt( turn[0] * turn[0] + turn[1] * turn[1] + turn[2] * turn[2] );
			for ( int k = 0; k < 3; ++k )
				landed[k] = turn[k] / turnLen * std::sin( 0.5f * turnLen );
			landed[3] = std::cos( 0.5f * turnLen );
			CHECK( !quatsDiffer( landed, away.target, 1e-4 ) );
		}
		// Target Current Pose, or no Correction Time: velocity 0.
		s.motorTargetCurrentPose = 1;
		coneTwistMotorVelocity( coneTwistMotor( s ), identity, dt, v );
		CHECK( coneTwistMotor( s ).hold && v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f );
		s.motorTargetCurrentPose = 0;
		s.motorCorrectionTime = 0.0f;
		CHECK( coneTwistMotor( s ).hold );
		// Torque: Max Impulse per Bullet substep, times the effective inertia with
		// Ignore Mass; a static end adds nothing to it.
		SideFXBody dyn, fixed;
		dyn.dynamic = true;
		dyn.mass = 2.0f;
		dyn.inertia = 3.0f;
		s.motorMaxImpulse = 0.2f;
		const float perSecond = static_cast<float>( kSideFXMotorSubsteps ) / dt;
		CHECK( std::fabs( coneTwistMotorTorque( coneTwistMotor( s ), dyn, fixed, dt ) - 0.2f * 3.0f * perSecond ) <
			   1e-3f );
		CHECK( std::fabs( coneTwistMotorTorque( coneTwistMotor( s ), dyn, dyn, dt ) - 0.2f * 1.5f * perSecond ) <
			   1e-3f );
		s.motorNormalizeMaxImpulse = 0;
		CHECK( std::fabs( coneTwistMotorTorque( coneTwistMotor( s ), dyn, fixed, dt ) - 0.2f * perSecond ) < 1e-3f );
		s.motorEnabled = 0;
		CHECK( coneTwistMotorTorque( coneTwistMotor( s ), dyn, fixed, dt ) == 0.0f );
	}

	// Options that hold NaN compare equal to themselves (a Glue's strength read
	// from a NaN attribute must not look changed every step); a different value
	// still differs.
	{
		const float nan = std::nanf( "" );
		for ( int t = 0; t < kSideFXTypeCount; ++t )
		{
			const SideFXType type = static_cast<SideFXType>( t );
			for ( const SideFXParam& p : sideFXParams() )
			{
				if ( !p.usedBy( type ) || p.kind == SideFXParam::Int )
					continue;
				SideFXSettings a = defaultSideFXSettings( type );
				float* value = p.f ? &( a.*p.f ) : p.v ? &( a.*p.v )[0] : &( a.*p.q )[0];
				*value = nan;
				SideFXSettings b = a;
				CHECK( sameSideFXSettings( type, a, b ) );
				b = defaultSideFXSettings( type );
				CHECK( !sameSideFXSettings( type, a, b ) );
			}
		}
	}

	CHECK( Box3DWorld::assertCount() == assertsBefore );
	if ( fails )
	{
		std::printf( "%d check(s) failed\n", fails );
		return 1;
	}
	std::printf( "OK\n" );
	return 0;
}
