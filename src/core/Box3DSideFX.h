// Box3DSideFX.h
//
// SideFX's own constraint relationships (Glue, Hard, Spring, Bullet Soft, Cone
// Twist), mapped onto Box3D joints. Approximate: Glue's impulses are the
// wrapper's (Box3DGlue.h); Box3D has no CFM / ERP, no elliptical cones. The
// Houdini side reads each data's options and the primitive overrides into
// SideFXSettings (through sideFXParams(), so the names live in one place);
// mapSideFX() picks the Box3D joint and its settings, and sideFXFrameOffsets()
// says where its frames sit relative to the two anchors. Houdini-free, covered
// by tests/core_sidefx.cpp.
#pragma once

#include "Box3DJoints.h"
#include "Box3DMath.h" // sameFloat

#include <string_view>
#include <vector>

namespace b3dop
{

enum class SideFXType : int
{
	// SIM_ConRelGlue -> rigid weld that holds the pieces' offset, breaks on
	// strength
	Glue = 0,
	// SIM_ConRelHard -> weld / spherical / rigid distance / motor (by
	// constraint_type)
	Hard,
	// SIM_ConRelSpring -> like Soft, stiffness and damping converted from the
	// masses
	Spring,
	// SIM_ConRelBulletSoft -> motor joint springs, or a sprung distance joint
	Soft,
	ConeTwist, // SIM_ConRelConeTwist   -> spherical with cone and twist limits
};
inline constexpr int kSideFXTypeCount = 5;

constexpr unsigned sideFXBit( SideFXType t )
{
	return 1u << static_cast<unsigned>( t );
}

// The SIM data type of each (what SIM_Data::getDataType() returns).
inline const char* sideFXDataType( SideFXType t )
{
	static const char* const kNames[kSideFXTypeCount] = { "SIM_ConRelGlue", "SIM_ConRelHard", "SIM_ConRelSpring",
														  "SIM_ConRelBulletSoft", "SIM_ConRelConeTwist" };
	const int i = static_cast<int>( t );
	return ( i >= 0 && i < kSideFXTypeCount ) ? kNames[i] : "";
}

inline bool sideFXTypeFromDataType( const char* dataType, SideFXType& out )
{
	if ( !dataType )
		return false;
	for ( int i = 0; i < kSideFXTypeCount; ++i )
		if ( std::string_view( dataType ) == sideFXDataType( static_cast<SideFXType>( i ) ) )
		{
			out = static_cast<SideFXType>( i );
			return true;
		}
	return false;
}

// The Constraint Network's `constraint_type` primitive attribute.
enum class ConstraintMode : int
{
	// position and rotation
	All = 0,
	// position only (also when the attribute is missing, empty or unknown, as
	// SideFX's help says and RBD Bullet Solver does)
	Position,
	Rotation,
};

inline ConstraintMode constraintModeFromString( const char* s )
{
	const std::string_view mode = s ? std::string_view( s ) : std::string_view();
	if ( mode == "position" )
		return ConstraintMode::Position;
	if ( mode == "rotation" )
		return ConstraintMode::Rotation;
	if ( mode == "all" )
		return ConstraintMode::All;
	return ConstraintMode::Position;
}

// Every option read from the SideFX data, under its own units (degrees for
// angles). Defaults are Houdini's, used only when the data lacks the option.
struct SideFXSettings
{
	float strength = 10000.0f;	   // glue: impulse to break, < 0 never; spring: Hooke's constant
	float impulseHalfLife = 0.1f;  // glue: seconds for the impulse to halve
	float propagateRate = 1.0f;	   // glue: 0..1, how impulses spread over bonds
	int propagationIterations = 1; // glue: rounds of spreading; < 0 the global
	float restLength = 1.0f;	   // hard, spring, soft, cone twist
	int disableCollisions = 0;	   // hard, spring, soft, cone twist
	float damping = 0.1f;		   // spring: absolute (force per speed)

	float stiffness = 10.0f; // soft: Hz
	float dampingRatio = 1.0f;
	int enableAngular = 0; // soft: angular part uses its own stiffness / damping
	float angularStiffness = 10.0f;
	float angularDampingRatio = 1.0f;

	float maxTwist = 0.0f; // cone twist, degrees
	float maxOutRotation = 180.0f;
	float maxUpRotation = 180.0f;
	float goalTwistAxis[3] = { 1, 0, 0 };
	float goalUpAxis[3] = { 0, 1, 0 };
	float constrainedTwistAxis[3] = { 1, 0, 0 };
	float constrainedUpAxis[3] = { 0, 1, 0 };

	// Cone twist motor (coneTwistMotor). Rotations are Bullet's, in its
	// constraint space (x twist, y out, z up), quaternion x, y, z, w.
	int motorEnabled = 0;
	int motorTargetCurrentPose = 0;
	float motorTarget[4] = { 0, 0, 0, 1 };
	float motorTargetPrev[4] = { 0, 0, 0, 1 };
	int motorHasTargetPrev = 0;
	float motorMaxImpulse = 1.0f;
	float motorCorrectionTime = 0.2f; // motor_erp, seconds
	int motorNormalizeMaxImpulse = 1; // Ignore Mass
};

// Houdini's defaults for type `t` (only strength differs between types).
inline SideFXSettings defaultSideFXSettings( SideFXType t )
{
	SideFXSettings s;
	if ( t == SideFXType::Spring )
		s.strength = 1.0f;
	return s;
}

// A Glue's Strength with the primitive's `strength` attribute on top, as
// Bullet's SIM_BulletGlueConstraintParms::getStrength: a negative node value
// takes the attribute as it is (so the attribute can set absolute strengths), a
// negative attribute wins over any node value (never breaks), otherwise the two
// multiply. Spring's Strength is a plain multiply.
inline float combineGlueStrength( float node, float attribute )
{
	if ( node < 0.0f || attribute < 0.0f )
		return attribute;
	return node * attribute;
}

// One option: its name on the data (also the primitive attribute that modifies
// it), kind and the types that have it.
struct SideFXParam
{
	enum Kind
	{
		Float, // primitive attribute multiplies
		Int,   // toggle / int: primitive attribute replaces
		Vec3,  // primitive attribute replaces
		Quat,  // primitive attribute replaces
	};
	const char* name = "";
	Kind kind = Float;
	unsigned types = 0; // sideFXBit mask
	// Changes every step (a motor's target): left out of the network's
	// fingerprint, and read each step for the joints with a motor
	// (motor_enabled is not one, so turning a motor on reads the network).
	bool perStep = false;
	float SideFXSettings::* f = nullptr;
	int SideFXSettings::* i = nullptr;
	float ( SideFXSettings::*v )[3] = nullptr;
	float ( SideFXSettings::*q )[4] = nullptr;

	bool usedBy( SideFXType t ) const
	{
		return ( types & sideFXBit( t ) ) != 0;
	}
};

inline const std::vector<SideFXParam>& sideFXParams()
{
	using S = SideFXSettings;
	constexpr unsigned G = sideFXBit( SideFXType::Glue ), H = sideFXBit( SideFXType::Hard ),
					   Sp = sideFXBit( SideFXType::Spring ), So = sideFXBit( SideFXType::Soft ),
					   C = sideFXBit( SideFXType::ConeTwist );
	auto f = []( const char* n, unsigned t, float S::* m ) {
		SideFXParam p;
		p.name = n;
		p.kind = SideFXParam::Float;
		p.types = t;
		p.f = m;
		return p;
	};
	auto i = []( const char* n, unsigned t, int S::* m ) {
		SideFXParam p;
		p.name = n;
		p.kind = SideFXParam::Int;
		p.types = t;
		p.i = m;
		return p;
	};
	auto v = []( const char* n, unsigned t, float( S::* m )[3] ) {
		SideFXParam p;
		p.name = n;
		p.kind = SideFXParam::Vec3;
		p.types = t;
		p.v = m;
		return p;
	};
	auto q = []( const char* n, unsigned t, float( S::* m )[4] ) {
		SideFXParam p;
		p.name = n;
		p.kind = SideFXParam::Quat;
		p.types = t;
		p.q = m;
		return p;
	};
	auto perStep = []( SideFXParam p ) {
		p.perStep = true;
		return p;
	};
	static const std::vector<SideFXParam> kParams = {
		f( "strength", G | Sp, &S::strength ),
		f( "impulse_halflife", G, &S::impulseHalfLife ),
		f( "propagate_rate", G, &S::propagateRate ),
		i( "propagationiterations", G, &S::propagationIterations ),
		f( "restlength", H | Sp | So | C, &S::restLength ),
		i( "disablecollisions", H | Sp | So | C, &S::disableCollisions ),
		f( "damping", Sp, &S::damping ),
		f( "stiffness", So, &S::stiffness ),
		f( "dampingratio", So, &S::dampingRatio ),
		i( "enableangular", So, &S::enableAngular ),
		f( "angularstiffness", So, &S::angularStiffness ),
		f( "angulardampingratio", So, &S::angularDampingRatio ),
		f( "max_twist", C, &S::maxTwist ),
		f( "max_out_rotation", C, &S::maxOutRotation ),
		f( "max_up_rotation", C, &S::maxUpRotation ),
		v( "goal_twist_axis", C, &S::goalTwistAxis ),
		v( "goal_up_axis", C, &S::goalUpAxis ),
		v( "constrained_twist_axis", C, &S::constrainedTwistAxis ),
		v( "constrained_up_axis", C, &S::constrainedUpAxis ),
		i( "motor_enabled", C, &S::motorEnabled ),
		perStep( i( "motor_targetcurrentpose", C, &S::motorTargetCurrentPose ) ),
		perStep( q( "motor_target", C, &S::motorTarget ) ),
		perStep( q( "motor_targetprev", C, &S::motorTargetPrev ) ),
		perStep( i( "motor_hastargetprev", C, &S::motorHasTargetPrev ) ),
		perStep( f( "motor_maximpulse", C, &S::motorMaxImpulse ) ),
		perStep( f( "motor_erp", C, &S::motorCorrectionTime ) ),
		perStep( i( "motor_normalizemaximpulse", C, &S::motorNormalizeMaxImpulse ) ),
	};
	return kParams;
}

// The options type `t` uses are equal (exact compare, two NaNs equal).
inline bool sameSideFXSettings( SideFXType t, const SideFXSettings& a, const SideFXSettings& b )
{
	for ( const SideFXParam& p : sideFXParams() )
	{
		if ( !p.usedBy( t ) )
			continue;
		switch ( p.kind )
		{
			case SideFXParam::Float:
				if ( !sameFloat( a.*p.f, b.*p.f ) )
					return false;
				break;
			case SideFXParam::Int:
				if ( a.*p.i != b.*p.i )
					return false;
				break;
			case SideFXParam::Vec3:
				for ( int k = 0; k < 3; ++k )
					if ( !sameFloat( ( a.*p.v )[k], ( b.*p.v )[k] ) )
						return false;
				break;
			case SideFXParam::Quat:
				for ( int k = 0; k < 4; ++k )
					if ( !sameFloat( ( a.*p.q )[k], ( b.*p.q )[k] ) )
						return false;
				break;
		}
	}
	return true;
}

// A body as the mapping needs it (Spring's conversion to Hz). Static, kinematic
// and the world: dynamic = false.
struct SideFXBody
{
	bool dynamic = false;
	float mass = 0.0f;
	float inertia = 0.0f; // mean of the principal moments
};

struct SideFXContext
{
	SideFXBody a, b;
	// The distance between the anchors as authored (at rest); < 0 when unknown.
	// Bullet shifts an anchor by the Rest Length along the direction between the
	// anchors at rest, so with the anchors on top of each other it has no
	// direction to shift along and takes the current one (a radial constraint).
	float anchorDistance = -1.0f;
	// Cone Twist with the world as point 0 and a body as point 1: Bullet keeps the body as its
	// first one, so the body has the constrained axes and the world the goal axes. The joint
	// keeps the world as body A and gives it the goal axes.
	bool swapEnds = false;
};

// Rest anchors closer than this have no direction (SideFXContext).
inline constexpr float kSideFXCoincidentAnchors = 1e-4f;
// Anchors closer than this have no direction for a re-aimed joint
// (SideFXJoint::reaim), Bullet's SYSequalZero.
inline constexpr float kSideFXAimMinDistance = 1e-5f;

// The Box3D joint for one primitive, and how its frames sit relative to the
// anchors.
struct SideFXJoint
{
	JointType type = JointType::Weld;
	JointSettings settings;

	// Each frame is its anchor's frame turned by this rotation (in the anchor's
	// own axes) ...
	float rotA[4] = { 0, 0, 0, 1 };
	float rotB[4] = { 0, 0, 0, 1 };
	// ... and, with a separation >= 0, moved toward the other along the line
	// between the anchors so the two frames meet when the anchors are that far
	// apart. holdSeparation: the anchors' distance when the joint is made (the
	// joint holds the pieces where they are).
	float separation = -1.0f;
	bool holdSeparation = false;
	// The separation shifts anchor A's frame alone, by all of it (Bullet shifts
	// one anchor, along a direction fixed in its piece), not half on each. A
	// position-only joint needs this: the other piece may turn about its anchor,
	// and the pin has to stay where it is in A.
	bool offsetOnA = false;
	// The same on frame B (a Cone Twist's body when its ends are swapped, SideFXContext::swapEnds).
	bool offsetOnB = false;
	// Position-only, with the rest anchors on top of each other: Bullet has no
	// direction to shift anchor A along, so it takes the current one, every
	// frame. The shift (offsetOnA) is then made from the anchors as they are
	// now, and the sync aims it again each frame (Box3DWorld::reaimJointFrameA).
	bool reaim = false;
};

// Below this a rest length counts as zero.
inline constexpr float kSideFXMinRestLength = 1e-6f;

// Implemented in Box3DSideFX.cpp (needs Box3D's joint defaults).
SideFXJoint mapSideFX( SideFXType t, const SideFXSettings& s, ConstraintMode mode, const SideFXContext& c );

// A Cone Twist's motor (measured on RBD Bullet Solver, Houdini 22.0), driven
// through the spherical joint's own motor, set every step. Each Bullet substep
// its target moves on from the previous target (Use Previous Target) toward
// this step's, both clamped to the joint's limits, and the joint turns toward
// the step's target as fast as the target moves, plus substep / Correction
// Time of the gap to where the target is then, never past the step's target;
// the change of relative angular velocity per substep is capped by Max Impulse
// (rad/s with Ignore Mass: times the bodies' inertia about the joint; an
// angular impulse without). Bullet's motor works per substep, so it is taken
// at Bullet's default substeps.
inline constexpr int kSideFXMotorSubsteps = 10;
// Closer than this (radians) to its target, a motor has arrived and stops.
inline constexpr double kConeTwistMotorArrived = 1e-6;
// A motor's target is clamped to the joint's limits, but not to a span below
// this (radians; Bullet's btConeTwistConstraint).
inline constexpr double kConeTwistClampMinSpan = 0.05;

struct ConeTwistMotor
{
	bool on = false;
	// Target Current Pose (or no Correction Time): resists any change of the
	// relative rotation, a motor at velocity 0.
	bool hold = false;
	float correctionTime = 0.2f;
	// Joint frame B relative to joint frame A, as the spherical joint's own
	// rotations (its targetRotation), at the end of the step and its start.
	float target[4] = { 0, 0, 0, 1 };
	float targetPrev[4] = { 0, 0, 0, 1 };
	float maxImpulse = 0.0f;
	bool normalize = true;
};

// mirroredA / mirroredB: that end (Bullet's first and second body) is on a mirrored
// rig transform (its axes' z negated, as specFor does). swapEnds: the joint's frame
// A is Bullet's second body's (SideFXContext::swapEnds).
ConeTwistMotor coneTwistMotor( const SideFXSettings& s, bool mirroredA = false, bool mirroredB = false,
							   bool swapEnds = false );
// The motor's velocity over a step of `dt` (joint frame A, rad/s) with the
// joint's frame B relative to frame A at `relQ` now.
void coneTwistMotorVelocity( const ConeTwistMotor& m, const float relQ[4], float dt, float out[3] );
// Its maximum torque over a step of `dt` between bodies a and b, their inertia
// taken about the joint.
float coneTwistMotorTorque( const ConeTwistMotor& m, const SideFXBody& a, const SideFXBody& b, float dt );

// The joint's frames relative to the anchors' frames (world: the anchors' P /
// orient): adjA / adjB are offsets in each anchor's own axes, so joint frame =
// applyFrameOffset(anchor, adj).
void sideFXFrameOffsets( const SideFXJoint& j, const JointFrame& anchorA, const JointFrame& anchorB, JointFrame& adjA,
						 JointFrame& adjB );

// joint = anchor * adj (position offset in the anchor's axes, then its
// rotation).
JointFrame applyFrameOffset( const JointFrame& anchor, const JointFrame& adj );
// The inverse: the anchor a joint frame came from.
JointFrame removeFrameOffset( const JointFrame& joint, const JointFrame& adj );

// True for an identity offset (no rotation, no translation).
inline bool isIdentityOffset( const JointFrame& adj )
{
	return adj.pos[0] == 0.0 && adj.pos[1] == 0.0 && adj.pos[2] == 0.0 && adj.rot[0] == 0.0f && adj.rot[1] == 0.0f &&
		   adj.rot[2] == 0.0f && adj.rot[3] == 1.0f;
}

} // namespace b3dop
