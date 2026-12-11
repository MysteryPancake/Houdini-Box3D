// Box3DCompoundJoints.cpp
//
// Joints that are not bonds on glued pieces run as one body: a parked piece's own body is disabled, and Box3D parks
// its joints with it, so each such joint gets a copy on the compound's body (Box3DJointEntry::carried), with the
// piece's frame moved to where the piece sits in the compound. The joint itself stays as it was, asleep: its frames
// are still read for the write-back, and it takes over again when its piece leaves the compound.
#include "core/Box3DJoints.h"
#include "core/Box3DMath.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DState.h"
#include "solver/compound/Box3DCompoundInternal.h"
#include "solver/compound/Box3DCompoundSync.h"
#include "solver/joints/Box3DJointState.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace compoundsync;

namespace
{

// One end of a joint as Box3D should see it: the body that holds it (a compound's for a parked piece), and the
// piece's compound and member then.
struct CarriedEnd
{
	BodyHandle body = 0;
	const Box3DCompound* compound = nullptr;
	int member = -1;
};

CarriedEnd carriedEnd( const Box3DSharedState& st, BodyHandle h )
{
	CarriedEnd end;
	end.body = h;
	if ( !h )
		return end;
	const auto it = st.compound.placeOf.find( h );
	if ( it == st.compound.placeOf.end() )
		return end;
	end.compound = it->second.compound;
	end.member = it->second.member;
	end.body = end.compound->body;
	return end;
}

// Whether Box3D moves a body of this end: the world, static and kinematic bodies and held compounds do not take a
// joint's push.
bool endMoves( const b3dop::Box3DWorld& w, const CarriedEnd& end )
{
	if ( end.compound )
		return !end.compound->holder;
	return end.body && w.type( end.body ) == b3dop::BodySettings::Type::Dynamic;
}

// Whether `h` holds the compound (a static or animated piece of its group).
bool holdsCompound( const Box3DCompound* c, BodyHandle h )
{
	return c &&
		   std::any_of( c->holding.begin(), c->holding.end(), [h]( const auto& held ) { return held.second == h; } );
}

// The joint's settings as its own joint was made with: a distance joint that measured its rest length keeps the
// length it took (makeJoint, followWorldAnchor).
b3dop::JointSettings carriedSettings( const Box3DJointEntry& e )
{
	b3dop::JointSettings s = e.settings;
	if ( e.type == b3dop::JointType::Distance && !( s.restLength >= 0.0f ) && e.autoRestLength >= 0.0f )
		s.restLength = e.autoRestLength;
	return s;
}

// A frame in a piece's space, in the space of its compound's body.
b3dop::JointFrame inCompound( const CarriedEnd& end, const b3dop::JointFrame& f )
{
	if ( !end.compound )
		return f;
	const Box3DCompoundMember& m = end.compound->members[static_cast<size_t>( end.member )];
	b3dop::BodyPose at;
	for ( int k = 0; k < 3; ++k )
		at.p[k] = m.lp[k];
	for ( int k = 0; k < 4; ++k )
		at.q[k] = m.lq[k];
	return b3dop::placedFrame( at, f );
}

// Makes the entry's copy what its ends need now. True if the joint cannot be carried and has an end on a parked
// piece: its pieces must leave their compounds.
bool carryOne( Box3DSharedState& st, Box3DJointEntry& e )
{
	b3dop::Box3DWorld& w = st.world;
	const bool live = e.handle && !e.broken && !twoBodyBond( e ) && w.isJointValid( e.handle );
	// The bodies Box3D has the joint on: a moving world anchor's end is its kinematic body.
	const BodyHandle bodyA = e.anchorBody && e.anchorOnA ? e.anchorBody : e.bodyA;
	const BodyHandle bodyB = e.anchorBody && !e.anchorOnA ? e.anchorBody : e.bodyB;
	const CarriedEnd a = live ? carriedEnd( st, bodyA ) : CarriedEnd();
	const CarriedEnd b = live ? carriedEnd( st, bodyB ) : CarriedEnd();
	const bool parked = a.compound || b.compound;
	const bool inside = parked && a.compound == b.compound;
	// A copy that stops two bodies colliding does so for the whole compound: only to a holder of it, in the same group,
	// does that change nothing.
	const bool widens =
		filtersBodies( e ) && !holdsCompound( a.compound, bodyB ) && !holdsCompound( b.compound, bodyA );
	const bool tied = parked && !inside && ( !carriable( e ) || widens );
	const bool want = parked && !inside && !tied && ( endMoves( w, a ) || endMoves( w, b ) );

	// Inside one compound, or between ends that do not move: nothing solves it.
	const bool nothing = parked && !tied && !want;
	if ( nothing != e.carriesNothing )
		e.asleepWritten = false; // its readings are written once more, even at rest
	e.carriesNothing = nothing;
	if ( e.carried )
	{
		const Box3DJointExtra* x = e.extra.get();
		const bool same = want && x && x->carriedFrom == e.handle && x->carriedA == a.body && x->carriedB == b.body &&
						  w.isJointValid( e.carried );
		if ( same )
			return false;
		w.destroyJoint( e.carried ); // harmless when gone with the compound's body
		e.carried = 0;
	}
	if ( !want )
		return tied;

	b3dop::JointFrame la, lb;
	if ( !w.jointLocalFrames( e.handle, la, lb ) )
		return false;
	const b3dop::JointHandle j = w.createJoint( e.type, a.body, b.body, inCompound( a, la ), inCompound( b, lb ),
												carriedSettings( e ), &e, true );
	if ( !j )
		return false;
	Box3DJointExtra& x = e.ensureExtra();
	x.carriedFrom = e.handle;
	x.carriedA = a.body;
	x.carriedB = b.body;
	e.carried = j;
	// The copy is driven from here (driveJointMotors): the joint itself must not keep its last Cone Twist targets for
	// when it takes over again.
	if ( x.motorDriven )
	{
		const float zero[3] = { 0.0f, 0.0f, 0.0f };
		w.setSphericalMotor( e.handle, false, zero, 0.0f );
	}
	return false;
}

} // namespace

namespace compoundsync
{

bool carryCompoundJoints( Box3DSharedState& st )
{
	const bool listStale = st.compound.carryListMade != st.compound.otherJointsMade;
	if ( !listStale && st.compound.carryCompounds == st.compound.version )
		return false;
	// Nothing parked, and no entry left to bring back from a compound: the list waits until a compound is made.
	if ( st.compound.list.empty() && st.compound.carriedCount == 0 )
	{
		st.compound.carryCompounds = st.compound.version;
		return false;
	}
	if ( listStale )
	{
		st.compound.carryList.clear();
		st.joints.table.forEach( [&st]( const Box3DJointEntry& e ) {
			if ( ( e.handle && !twoBodyBond( e ) ) || e.carried || e.carriesNothing )
				st.compound.carryList.push_back( e.key );
		} );
		st.compound.carryListMade = st.compound.otherJointsMade;
	}
	st.compound.carryCompounds = st.compound.version;
	bool tied = false;
	st.compound.carriedCount = 0;
	for ( const uint64_t key : st.compound.carryList )
		if ( Box3DJointEntry* e = st.joints.table.find( key ) )
		{
			tied = carryOne( st, *e ) || tied;
			st.compound.carriedCount += e->carried || e->carriesNothing ? 1 : 0;
		}
	return tied;
}

} // namespace compoundsync
