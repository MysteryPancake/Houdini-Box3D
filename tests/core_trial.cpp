// Box3DWorld::trialContacts, the trial step Glue's break estimate collides: a
// box falling onto a ground box, a mesh floor, a height field and a baked
// compound sinks in with its corners at its speed plus a frame of gravity (its
// own speed without it), a capsule lands on a mesh, an edge landing has its
// edge's points, a box far up or at rest only gets what gravity brings (and
// nothing above a minimum approach), a falling ball reaches a resting box only
// within the margin, and the structure's own bodies, a no-collide group and a
// joint without collision are left out. Also the speeds the world notes for
// the margin (speedSetSinceStep, pointSpeedByHandle).
#include "KeyedWorld.h"
#include "TestUtil.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{

using namespace b3dop;

const float qid[4] = { 0, 0, 0, 1 };
const double origin[3] = { 0, 0, 0 };
constexpr float kDt = 1.0f / 24.0f;
const float kFall = 9.80665f * kDt; // a frame of gravity

BodySettings staticBody()
{
	BodySettings b;
	b.type = BodySettings::Type::Static;
	return b;
}

ShapeSpec cube( float half = 0.5f )
{
	ShapeSpec box;
	box.type = ShapeType::Box;
	box.halfExtents[0] = box.halfExtents[1] = box.halfExtents[2] = half;
	return box;
}

BodyHandle addGround( KeyedWorld& w )
{
	const BodySettings st = staticBody();
	const BodyHandle h = w.createBody( st, origin, qid );
	CHECK( w.createShape( h, st, groundSpec() ) );
	return h;
}

BodyHandle addDynamic( KeyedWorld& w, const ShapeSpec& shape, const double pos[3], float vy, const float rot[4] = qid )
{
	const BodySettings dyn;
	const BodyHandle h = w.createBody( dyn, pos, rot );
	CHECK( w.createShape( h, dyn, shape ) );
	const float lin[3] = { 0, vy, 0 }, ang[3] = { 0, 0, 0 };
	CHECK( w.setVelocityByHandle( h, lin, ang ) );
	return h;
}

std::vector<TrialContact> trial( const KeyedWorld& w, const std::vector<BodyHandle>& bodies, float margin = 0.0f )
{
	std::vector<TrialContact> out;
	const int n = w.trialContacts( bodies, kDt, margin, out );
	CHECK( n == static_cast<int>( out.size() ) );
	return out;
}

// Every point against `other`, pointing down into it at `approach`.
bool landing( const std::vector<TrialContact>& points, BodyHandle other, float approach )
{
	return !points.empty() && std::all_of( points.begin(), points.end(), [&]( const TrialContact& c ) {
		return c.other == other && c.separation < 0.0f && near( c.normal[1], -1.0, 1e-3 ) &&
			   near( c.approach, approach, 0.02 );
	} );
}

} // namespace

int main()
{
	// ---- a cube 0.1 over the ground at 7 m/s: a frame on it is 0.2 into it,
	// its four bottom corners at 7 m/s and a frame of gravity
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const BodyHandle ground = addGround( w );
		const double p[3] = { 0, 0.6, 0 };
		const BodyHandle box = addDynamic( w, cube(), p, -7.0f );
		const std::vector<TrialContact> points = trial( w, { box } );
		CHECK( points.size() == 4 && landing( points, ground, 7.0f + kFall ) );
		for ( const TrialContact& c : points )
			CHECK( c.body == box && near( c.pos[1], 0.0, 0.25 ) && c.separation < -0.1f &&
				   near( c.ownApproach, 7.0, 0.02 ) );
		// Faster than 1 m/s without gravity: all of them.
		std::vector<TrialContact> fast;
		CHECK( w.trialContacts( { box }, kDt, 0.0f, fast, 1.0f ) == 4 );
		// The speed given is noted until the next step.
		CHECK( near( w.speedSetSinceStep(), 7.0, 1e-4 ) );
		const float still[3] = { 0, 0, 0 }, spin[3] = { 0, 0, 2 };
		const float turning = w.pointSpeedByHandle( box, still, spin );
		CHECK( turning > 1.7f && turning < 2.2f ); // 2 rad/s at the cube's corner, 0.87 out
		CHECK( w.pointSpeedByHandle( 0, still, spin ) == 0.0f );
		// The appended points keep what was there.
		std::vector<TrialContact> more( 2 );
		CHECK( w.trialContacts( { box }, kDt, 0.0f, more ) == 4 && more.size() == 6 );
		// No time, no trial.
		CHECK( w.trialContacts( { box }, 0.0f, 0.0f, more ) == 0 );
	}

	// ---- the same onto a mesh floor
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const float verts[] = { -10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10 };
		const int32_t tris[] = { 0, 2, 1, 0, 3, 2 };
		const BodySettings st = staticBody();
		const BodyHandle floor = w.createBody( st, origin, qid );
		CHECK( w.createMeshShape( floor, st, verts, 4, tris, 2 ) );
		const double p[3] = { 0, 0.6, 0 };
		const BodyHandle box = addDynamic( w, cube(), p, -7.0f );
		const std::vector<TrialContact> points = trial( w, { box } );
		CHECK( points.size() >= 3 && landing( points, floor, 7.0f + kFall ) );
		// An upright capsule, its end 0.1 over the floor: Box3D has no mesh
		// function for it, so the triangles are collided one by one.
		ShapeSpec capsule;
		capsule.type = ShapeType::Capsule;
		capsule.radius = 0.25f;
		capsule.halfLength = 0.5f;
		const double cp[3] = { 5, 0.85, 0 };
		const BodyHandle pill = addDynamic( w, capsule, cp, -7.0f );
		CHECK( landing( trial( w, { pill } ), floor, 7.0f + kFall ) );
	}

	// ---- the same onto a height field and onto a baked compound
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const BodySettings st = staticBody();
		const double corner[3] = { -10, 0, -10 };
		const BodyHandle field = w.createBody( st, corner, qid );
		const std::vector<float> flat( 21 * 21, 0.0f );
		const float unit[3] = { 1, 1, 1 };
		CHECK( w.createHeightFieldShape( field, st, flat.data(), 21, 21, unit ) );
		const double p[3] = { 0.5, 0.6, 0.5 };
		const BodyHandle box = addDynamic( w, cube(), p, -7.0f );
		CHECK( landing( trial( w, { box } ), field, 7.0f + kFall ) );

		const double away[3] = { 100, 0, 0 };
		const BodyHandle baked = w.createBody( st, away, qid );
		CompoundChild slab;
		slab.spec = cube( 5.0f );
		slab.spec.center[1] = -5.0f;
		CHECK( w.createCompoundShape( baked, st, &slab, 1 ) );
		const double q[3] = { 100, 0.6, 0 };
		const BodyHandle other = addDynamic( w, cube(), q, -7.0f );
		const std::vector<TrialContact> points = trial( w, { other } );
		CHECK( points.size() == 4 && landing( points, baked, 7.0f + kFall ) );
	}

	// ---- on an edge (turned 45 degrees about x): the points of that edge only
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const BodyHandle ground = addGround( w );
		const float s = std::sin( 0.125f * 3.14159265f ), c = std::cos( 0.125f * 3.14159265f );
		const float turned[4] = { s, 0, 0, c };
		const double p[3] = { 0, 0.8, 0 };
		const BodyHandle box = addDynamic( w, cube(), p, -7.0f, turned );
		const std::vector<TrialContact> points = trial( w, { box } );
		CHECK( points.size() == 2 && landing( points, ground, 7.0f + kFall ) );
	}

	// ---- far up, nothing; at rest on the ground, only a frame of gravity
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const BodyHandle ground = addGround( w );
		const double high[3] = { 0, 20, 0 }, resting[3] = { 3, 0.5, 0 };
		const BodyHandle up = addDynamic( w, cube(), high, -7.0f );
		CHECK( trial( w, { up } ).empty() );
		const BodyHandle rest = addDynamic( w, cube(), resting, 0.0f );
		const std::vector<TrialContact> points = trial( w, { rest } );
		CHECK( landing( points, ground, kFall ) );
		for ( const TrialContact& c : points )
			CHECK( near( c.ownApproach, 0.0, 0.02 ) );
		// Gravity alone is no approach: none above a minimum.
		std::vector<TrialContact> fast;
		CHECK( w.trialContacts( { rest }, kDt, 0.0f, fast, 0.1f ) == 0 && fast.empty() );
		// A step forgets the speeds given before it.
		w.step( kDt );
		CHECK( w.speedSetSinceStep() == 0.0f );
	}

	// ---- a ball 0.2 over a resting box at 10 m/s: within the margin it is
	// found, moved with it and closes at the two speeds' difference
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		addGround( w );
		const double low[3] = { 0, 0.5, 0 }, high[3] = { 0, 1.7, 0 };
		const BodyHandle box = addDynamic( w, cube(), low, 0.0f );
		ShapeSpec ball;
		ball.type = ShapeType::Sphere;
		ball.radius = 0.5f;
		const BodyHandle falling = addDynamic( w, ball, high, -10.0f );
		const auto ballPoints = []( const std::vector<TrialContact>& points, BodyHandle b ) {
			return std::count_if( points.begin(), points.end(), [b]( const TrialContact& c ) { return c.other == b; } );
		};
		CHECK( ballPoints( trial( w, { box } ), falling ) == 0 );
		const std::vector<TrialContact> points = trial( w, { box }, 0.5f );
		CHECK( ballPoints( points, falling ) == 1 );
		for ( const TrialContact& c : points )
			if ( c.other == falling )
				CHECK( near( c.normal[1], 1.0, 1e-3 ) && near( c.approach, 10.0, 0.02 ) );
		// In one structure, the two are not each other's contacts.
		const std::vector<TrialContact> both = trial( w, { box, falling }, 0.5f );
		CHECK( ballPoints( both, falling ) == 0 && ballPoints( both, box ) == 0 );
	}

	// ---- bodies of one no-collide group are left out
	{
		KeyedWorld w;
		CHECK( w.create( WorldSettings() ) );
		const BodyHandle ground = addGround( w );
		const double p[3] = { 0, 0.6, 0 };
		const BodyHandle box = addDynamic( w, cube(), p, -7.0f );
		w.setNoCollideGroups( { { box, 1 }, { ground, 1 } } );
		CHECK( trial( w, { box } ).empty() );
		w.setNoCollideGroups( { { box, 1 }, { ground, 2 } } );
		CHECK( trial( w, { box } ).size() == 4 );
		// A joint that turns their collision off leaves them out too.
		const JointFrame at;
		const JointHandle j = w.createJoint( JointType::Filter, box, ground, at, at,
											 Box3DWorld::defaultJointSettings( JointType::Filter ) );
		CHECK( j != 0 && trial( w, { box } ).empty() );
		w.destroyJoint( j );
		CHECK( trial( w, { box } ).size() == 4 );
	}

	return fails ? 1 : 0;
}
