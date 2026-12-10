// Box3DGlueEstimate.cpp
//
// Glue's hits, as RBD Bullet Solver gets them: before the frame's steps, the
// contacts of every glued body are brought up to where the bodies are
// (Box3DWorld::collideMarked, on the bodies marked here), and each point the
// two bodies close at within the frame, each with its velocity and a frame of
// its gravity, gives the piece whose shape it is on the impulse that would stop
// that approach (core/Box3DGlueEstimate.h). The gravity is what makes a resting
// body's weight a hit. A glued piece is the rigid body of its whole group (the
// pieces merged by mergePieces), whether the group runs as a compound or as
// welds; a group with a static or kinematic piece takes no impulse, as Bullet's
// glued-to-ground cluster.
#include "core/Box3DGlueEstimate.h"

#include "Box3DCompoundInternal.h"
#include "Box3DHoudiniUtil.h"
#include "Box3DJointSync.h"
#include "core/Box3DMath.h"

#include <UT/UT_PerfMonAutoEvent.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{

using b3dop::BodyHandle;

// A glue group is read on the pool from this many pieces.
constexpr size_t kMinParallelPieces = 256;

// What one side of a contact point is.
struct Side
{
	BodyHandle body = 0;
	Box3DBodyMirror* entry = nullptr; // the body's (a glued piece's) entry
	int node = -1;					  // the glue node of the piece, or -1
};

class Estimator
{
public:
	explicit Estimator( Box3DSharedState& st )
		: myState( st )
	{
		st.compoundGroup.clear();
		for ( const auto& c : st.compounds )
		{
			st.compoundGroup[c->body] = compoundGlueGroup( st, *c );
			myCompounds[c->body] = c.get();
			// A group carried by two compounds has no one body to take.
			const int group = st.compoundGroup[c->body];
			const auto one = myGroupCompound.emplace( group, c.get() );
			if ( !one.second )
				one.first->second = nullptr;
		}
	}

	// The stages open under the solver's "Estimating Glue Breaks".
	void run( const SIM_Solver* solver );

private:
	Side resolve( BodyHandle body, void* userData, uint64_t shape );
	void makeGroupNodes();
	const b3dop::GlueBody* groupBody( int group );
	const b3dop::GlueBody* plainBody( const Side& s );
	float restitutionOf( const Side& s ) const;
	// The body of a piece or a plain body as the estimate takes it, from a
	// dynamic body's pose and mass.
	bool rigidPiece( BodyHandle h, b3dop::RigidPiece& out ) const;
	// The bodies whose contacts are read: each glued piece's, or the compound
	// body that carries it, for the groups with a bond left (sorted). Marked for
	// Box3DWorld::collideMarked, the marks of the last call taken off.
	void markCarriers();

	Box3DSharedState& myState;
	std::unordered_map<BodyHandle, Box3DCompound*> myCompounds;
	// A glue group -> the one compound that carries it (nullptr: more than one).
	std::unordered_map<int, Box3DCompound*> myGroupCompound;
	// A compound body -> whether its shape table was made again this call.
	std::unordered_map<BodyHandle, bool> myShapesRemade;
	// The merged bodies worked out this call; a group with no usable body (a
	// piece that can't be read or is not finite) has none.
	std::unordered_map<int, b3dop::GlueBody> myGroups;
	std::unordered_map<int, bool> myGroupBad;
	// The glue nodes of each group (the nodes of group g are myGroupFlat from
	// myGroupStart[g] to myGroupStart[g + 1]).
	std::vector<size_t> myGroupStart;
	std::vector<size_t> myGroupFlat;
	std::unordered_map<BodyHandle, b3dop::GlueBody> myBodies;
	// Dynamic bodies that have no usable rigid body (not a glued piece).
	std::unordered_set<BodyHandle> myBodyBad;
	// The groups with a bond left (by group number).
	std::vector<char> myGroupLive;
	std::vector<BodyHandle> myCarriers;
};

bool Estimator::rigidPiece( BodyHandle h, b3dop::RigidPiece& out ) const
{
	const b3dop::Box3DWorld& w = myState.world;
	compoundsync::Pose pose;
	float mass = 0, centre[3] = {}, inertia[3] = {}, off[3] = {};
	if ( !compoundsync::bodyPose( w, h, pose ) || !w.getMassDataByHandle( h, mass, centre, inertia, off ) )
		return false;
	const double c3[3] = { centre[0], centre[1], centre[2] };
	double rc[3];
	b3dop::quatRotate( pose.q, c3, rc );
	for ( int k = 0; k < 3; ++k )
	{
		out.pos[k] = pose.p[k] + rc[k];
		out.rot[k] = pose.q[k];
		out.inertia[k] = inertia[k];
		out.inertiaOff[k] = off[k];
	}
	out.rot[3] = pose.q[3];
	out.mass = mass;
	return true;
}

Side Estimator::resolve( BodyHandle body, void* userData, uint64_t shape )
{
	Side s;
	s.body = body;
	s.entry = static_cast<Box3DBodyMirror*>( userData );
	const auto n = myState.glueNodeOf.find( body );
	if ( n != myState.glueNodeOf.end() )
	{
		s.node = n->second;
		return s;
	}
	const auto c = myCompounds.find( body );
	if ( c == myCompounds.end() )
		return s;
	const int k = compoundsync::memberOfHit( myState, *c->second, shape, myShapesRemade[body] );
	if ( k < 0 )
		return s;
	const auto node = myState.glueNodeOf.find( c->second->members[static_cast<size_t>( k )].body );
	if ( node != myState.glueNodeOf.end() )
	{
		s.node = node->second;
		s.entry = static_cast<Box3DBodyMirror*>(
			myState.world.bodyUserDataByHandle( myState.glueNodes[static_cast<size_t>( s.node )].body ) );
	}
	return s;
}

// A counting sort of the nodes by group (the numbers run from 0).
void Estimator::makeGroupNodes()
{
	int groups = 0;
	for ( const int g : myState.glueGroup )
		groups = std::max( groups, g + 1 );
	myGroupStart.assign( static_cast<size_t>( groups ) + 1, 0 );
	for ( const int g : myState.glueGroup )
		if ( g >= 0 )
			++myGroupStart[static_cast<size_t>( g ) + 1];
	for ( size_t g = 0; g < static_cast<size_t>( groups ); ++g )
		myGroupStart[g + 1] += myGroupStart[g];
	myGroupFlat.resize( myGroupStart.back() );
	std::vector<size_t> next( myGroupStart.begin(), myGroupStart.end() - 1 );
	for ( size_t i = 0; i < myState.glueGroup.size(); ++i )
		if ( myState.glueGroup[i] >= 0 )
			myGroupFlat[next[static_cast<size_t>( myState.glueGroup[i] )]++] = i;
}

// The rigid body a glue group makes: every piece merged. A group with a static
// or kinematic piece is held by it and takes no impulse.
const b3dop::GlueBody* Estimator::groupBody( int group )
{
	const auto known = myGroups.find( group );
	if ( known != myGroups.end() )
		return &known->second;
	if ( myGroupBad.count( group ) )
		return nullptr;
	myGroupBad[group] = true;
	if ( group < 0 || static_cast<size_t>( group ) + 1 >= myGroupStart.size() )
		return nullptr;
	const size_t first = myGroupStart[static_cast<size_t>( group )];
	const size_t count = myGroupStart[static_cast<size_t>( group ) + 1] - first;
	// A group carried whole by one compound: its body is the pieces merged (its
	// mass is from copies of their shapes), so it is read as it is, not merged
	// again from every piece.
	const auto carried = myGroupCompound.find( group );
	if ( carried != myGroupCompound.end() && carried->second && carried->second->members.size() == count )
	{
		b3dop::RigidPiece p;
		if ( !rigidPiece( carried->second->body, p ) )
			return nullptr;
		const b3dop::MergedBody mb = b3dop::mergePieces( { p } );
		if ( !mb.ok )
			return nullptr;
		myGroupBad.erase( group );
		return &( myGroups[group] = b3dop::glueBodyOf( mb ) );
	}
	// A big group's pieces are read on the pool: each reads its body's pose and
	// mass into its own slot. The scratch vectors are bound here, not named in the
	// lambda (a thread_local there would be a worker's own).
	thread_local std::vector<b3dop::RigidPiece> piecesStore;
	thread_local std::vector<char> goodStore;
	std::vector<b3dop::RigidPiece>& pieces = piecesStore;
	std::vector<char>& good = goodStore;
	pieces.resize( count );
	good.assign( count, 0 );
	std::atomic<bool> held{ false };
	const size_t* const nodes = myGroupFlat.data() + first;
	box3dParallelFor(
		count,
		[&]( size_t k ) {
			const BodyHandle h = myState.glueNodes[nodes[k]].body;
			const Box3DBodyMirror* e = static_cast<const Box3DBodyMirror*>( myState.world.bodyUserDataByHandle( h ) );
			if ( e && e->type != b3dop::BodySettings::Type::Dynamic )
			{
				held.store( true, std::memory_order_relaxed );
				return;
			}
			good[k] = e && rigidPiece( h, pieces[k] );
		},
		kMinParallelPieces, 64 );
	myGroupBad.erase( group );
	if ( held.load() )
		return &( myGroups[group] = b3dop::GlueBody() );
	myGroupBad[group] = true;
	if ( !std::all_of( good.begin(), good.end(), []( char ok ) { return ok != 0; } ) )
		return nullptr;
	const b3dop::MergedBody mb = b3dop::mergePieces( pieces );
	if ( pieces.empty() || !mb.ok )
		return nullptr;
	myGroupBad.erase( group );
	return &( myGroups[group] = b3dop::glueBodyOf( mb ) );
}

// A body that is not glued: its own rigid body if it is dynamic, else one that
// takes no impulse. A dynamic body that is not known as a body (a compound's
// body whose shape belongs to no piece) has none: nullptr, so the contact is
// left to its real impulse.
const b3dop::GlueBody* Estimator::plainBody( const Side& s )
{
	const auto known = myBodies.find( s.body );
	if ( known != myBodies.end() )
		return &known->second;
	if ( myBodyBad.count( s.body ) )
		return nullptr;
	b3dop::GlueBody body;
	if ( myState.world.typeByHandle( s.body ) == b3dop::BodySettings::Type::Dynamic )
	{
		b3dop::RigidPiece p;
		if ( !s.entry || !rigidPiece( s.body, p ) )
		{
			myBodyBad.insert( s.body );
			return nullptr;
		}
		body = b3dop::glueBodyOf( b3dop::mergePieces( { p } ) );
	}
	return &( myBodies[s.body] = body );
}

float Estimator::restitutionOf( const Side& s ) const
{
	if ( s.entry )
		return s.entry->props.restitution;
	float friction = 0.0f, restitution = 0.0f;
	myState.world.getMaterialByHandle( s.body, friction, restitution );
	return restitution;
}

void Estimator::markCarriers()
{
	Box3DSharedState& st = myState;
	myCarriers.clear();
	const size_t groups = myGroupStart.empty() ? 0 : myGroupStart.size() - 1;
	myGroupLive.assign( groups, 0 );
	for ( size_t g = 0; g < groups; ++g )
	{
		const size_t* const nodes = myGroupFlat.data() + myGroupStart[g];
		const size_t count = myGroupStart[g + 1] - myGroupStart[g];
		// A group with no bond left has nothing to break.
		if ( std::none_of( nodes, nodes + count, [&st]( size_t i ) { return !st.glueNodes[i].bonds.empty(); } ) )
			continue;
		myGroupLive[g] = 1;
		const auto carried = myGroupCompound.find( static_cast<int>( g ) );
		if ( carried != myGroupCompound.end() && carried->second && carried->second->members.size() == count )
		{
			myCarriers.push_back( carried->second->body );
			continue;
		}
		for ( size_t k = 0; k < count; ++k )
		{
			const BodyHandle h = st.glueNodes[nodes[k]].body;
			// A compound's piece is carried by the compound's body.
			const auto c = st.compoundOf.find( h );
			myCarriers.push_back( c != st.compoundOf.end() ? c->second.first->body : h );
		}
	}
	std::sort( myCarriers.begin(), myCarriers.end() );
	myCarriers.erase( std::unique( myCarriers.begin(), myCarriers.end() ), myCarriers.end() );
	setGlueMarks( st, myCarriers );
}

void Estimator::run( const SIM_Solver* solver )
{
	Box3DSharedState& st = myState;
	const float dt = st.stepDt;
	if ( !( dt > 0.0f ) )
		return;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Group Bodies" );
		makeGroupNodes();
	}
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Marking Bodies" );
		markCarriers();
	}
	if ( myCarriers.empty() )
		return;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Updating Contacts" );
		st.world.collideMarked( dt );
	}
	// Each carrier's points, read on the pool (Box3D is only read); a sleeping
	// one has nothing closing on it (a body that reached it woke it).
	thread_local std::vector<std::vector<b3dop::ClosingPoint>> pointsStore;
	std::vector<std::vector<b3dop::ClosingPoint>>& points = pointsStore;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Reading Points" );
		points.resize( myCarriers.size() );
		const BodyHandle* const carriers = myCarriers.data();
		const b3dop::Box3DWorld& world = st.world;
		box3dParallelFor(
			myCarriers.size(),
			[&]( size_t k ) {
				points[k].clear();
				const BodyHandle h = carriers[k];
				if ( world.typeByHandle( h ) != b3dop::BodySettings::Type::Static && !world.isAwakeByHandle( h ) )
					return;
				world.closingPointsByHandle( h, dt, points[k] );
			},
			kMinParallelPieces, 64 );
	}
	UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Estimating" );
	for ( const std::vector<b3dop::ClosingPoint>& list : points )
		for ( const b3dop::ClosingPoint& p : list )
		{
			// Only what closes within the frame is a hit. A held side takes no
			// step of gravity: which is held is known below, so first the most it
			// can close.
			const float most = p.approach - std::min( p.fall, 0.0f ) - std::min( p.otherFall, 0.0f );
			if ( !( most > 0.0f ) || p.separation > most * dt )
				continue;
			const Side a = resolve( p.body, st.world.bodyUserDataByHandle( p.body ), p.shape );
			if ( a.node < 0 )
				continue;
			const int group = st.glueGroup[static_cast<size_t>( a.node )];
			if ( group < 0 || static_cast<size_t>( group ) >= myGroupLive.size() ||
				 !myGroupLive[static_cast<size_t>( group )] )
				continue;
			const Side b = resolve( p.other, p.otherUserData, p.otherShape );
			const int groupB = b.node >= 0 ? st.glueGroup[static_cast<size_t>( b.node )] : -1;
			// A body of the group's own (a compound's body against a held piece of
			// it), or a moving kinematic one, is no contact for the glue.
			if ( groupB == group || glueIgnoresContact( st, p.other, group ) )
				continue;
			const b3dop::GlueBody* bodyA = groupBody( group );
			if ( !bodyA )
				continue;
			const b3dop::GlueBody* bodyB = b.node >= 0 ? groupBody( groupB ) : plainBody( b );
			if ( !bodyB )
				continue;
			const float approach =
				p.approach - ( bodyA->moves ? 0.0f : p.fall ) - ( bodyB->moves ? 0.0f : p.otherFall );
			if ( !( approach > 0.0f ) || p.separation > approach * dt )
				continue;
			const float impulse = b3dop::glueContactEstimate( *bodyA, *bodyB, p.pos, p.otherPos, p.normal, approach,
															  restitutionOf( a ) * restitutionOf( b ) );
			if ( impulse > 0.0f )
				st.glueNodes[static_cast<size_t>( a.node )].estimate += impulse;
		}
}

} // namespace

void setGlueMarks( Box3DSharedState& st, const std::vector<b3dop::BodyHandle>& bodies )
{
	std::vector<b3dop::BodyHandle>& marked = st.glueMarked;
	if ( marked == bodies )
		return;
	// Both sorted: off for those that left, on for those that came.
	size_t i = 0, j = 0;
	while ( i < marked.size() || j < bodies.size() )
	{
		if ( j == bodies.size() || ( i < marked.size() && marked[i] < bodies[j] ) )
			st.world.setPreCollideByHandle( marked[i++], false );
		else if ( i == marked.size() || bodies[j] < marked[i] )
			st.world.setPreCollideByHandle( bodies[j++], true );
		else
		{
			++i;
			++j;
		}
	}
	marked = bodies;
}

void estimateGlueBreaks( Box3DSharedState& st, const SIM_Solver* solver )
{
	static const std::vector<b3dop::BodyHandle> kNone;
	if ( st.glueNodes.empty() )
	{
		setGlueMarks( st, kNone );
		return;
	}
	// Nothing awake, nothing closes: the marks are left for when a body wakes.
	if ( !st.world.anyAwake() )
		return;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Preparing" );
		refreshGlueGroups( st );
	}
	if ( st.glueGroup.size() != st.glueNodes.size() )
		return;
	// No bond that can still break (all broken, or none with a finite Strength):
	// the hits would be read by nothing. Worked out again when the bonds
	// changed (glueEpoch), not every frame.
	if ( st.glueCanBreakEpoch != st.glueEpoch )
	{
		st.glueCanBreakEpoch = st.glueEpoch;
		st.glueCanBreak = std::any_of( st.glueBonds.begin(), st.glueBonds.end(), []( const Box3DJointEntry* e ) {
			const float s = e->extra->glueParams.strength;
			return !e->broken && s >= 0.0f && std::isfinite( s );
		} );
	}
	if ( !st.glueCanBreak )
	{
		setGlueMarks( st, kNone );
		return;
	}
	std::optional<Estimator> estimator;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Preparing" );
		estimator.emplace( st );
	}
	estimator->run( solver );
}
