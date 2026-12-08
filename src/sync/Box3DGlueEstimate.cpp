// Box3DGlueEstimate.cpp
//
// Glue's break estimate (core/Box3DGlueEstimate.h): what RBD Bullet Solver
// breaks glue on before its step. Once a frame, before the steps, each glue
// group that has a bond left is moved a whole frame on with its velocity and
// gravity, with every other awake body (Box3DWorld::trialContacts), and every
// point where it would sink into something it already approaches faster than
// Box3D's hit threshold (the frame's gravity left out) gets the estimate, with
// the speed the gravity adds. The slower ones are left to their real impulse,
// which is what a resting body's weight is. A glued piece is the rigid body of
// its whole group (the pieces merged by mergePieces), whether the group runs as
// a compound or as welds.
#include "core/Box3DGlueEstimate.h"

#include "Box3DCompoundInternal.h"
#include "Box3DHoudiniUtil.h"
#include "Box3DJointSync.h"
#include "core/Box3DMath.h"

#include <algorithm>
#include <cmath>
#include <map>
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
		for ( const auto& c : st.compounds )
		{
			myCompounds[c->body] = c.get();
			for ( const Box3DCompoundMember& m : c->members )
				myCarrier[m.body] = c->body;
		}
	}

	void run();

private:
	Side resolve( BodyHandle body, void* userData, uint64_t shape );
	void makeGroupNodes();
	const b3dop::GlueBody* groupBody( int group );
	const b3dop::GlueBody* plainBody( const Side& s );
	float restitutionOf( const Side& s ) const;
	// The body of a piece or a plain body as the estimate takes it, from a
	// dynamic body's pose and mass.
	bool rigidPiece( BodyHandle h, b3dop::RigidPiece& out ) const;
	// The fastest any point of a body moves at (m/s) as the frame begins: as the
	// last step left it (its move events) or as given since.
	float fastestPointSpeed() const;

	Box3DSharedState& myState;
	std::unordered_map<BodyHandle, const Box3DCompound*> myCompounds;
	// A compound piece's body -> the compound body that carries it.
	std::unordered_map<BodyHandle, BodyHandle> myCarrier;
	// A compound body's shapes (as the trial names them) -> the glue node of
	// the piece that owns each.
	std::unordered_map<BodyHandle, std::unordered_map<uint64_t, int>> myShapes;
	// The merged bodies worked out this call; a group with no usable body (a
	// kinematic piece, a piece that is not finite) has none.
	std::unordered_map<int, b3dop::GlueBody> myGroups;
	std::unordered_map<int, bool> myGroupBad;
	// The glue nodes of each group (the nodes of group g are myGroupFlat from
	// myGroupStart[g] to myGroupStart[g + 1]).
	std::vector<size_t> myGroupStart;
	std::vector<size_t> myGroupFlat;
	std::unordered_map<BodyHandle, b3dop::GlueBody> myBodies;
	// Dynamic bodies that have no usable rigid body (not a glued piece).
	std::unordered_set<BodyHandle> myBodyBad;
	std::vector<uint64_t> myKeys;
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
	auto shapes = myShapes.find( body );
	if ( shapes == myShapes.end() )
	{
		shapes = myShapes.emplace( body, std::unordered_map<uint64_t, int>() ).first;
		myState.world.shapeKeysByHandle( body, myKeys );
		for ( const Box3DCompoundMember& m : c->second->members )
		{
			const auto node = myState.glueNodeOf.find( m.body );
			if ( node == myState.glueNodeOf.end() )
				continue;
			for ( int i = m.shapeFirst; i < m.shapeFirst + m.shapeCount; ++i )
				if ( static_cast<size_t>( i ) < myKeys.size() )
					shapes->second[myKeys[static_cast<size_t>( i )]] = node->second;
		}
	}
	const auto piece = shapes->second.find( shape );
	if ( piece != shapes->second.end() )
	{
		s.node = piece->second;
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

// The rigid body a glue group makes: every piece merged.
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
	// A big group's pieces are read on the pool: each reads its body's pose and
	// mass into its own slot. The scratch vectors are bound here, not named in the
	// lambda (a thread_local there would be a worker's own).
	thread_local std::vector<b3dop::RigidPiece> piecesStore;
	thread_local std::vector<char> goodStore;
	std::vector<b3dop::RigidPiece>& pieces = piecesStore;
	std::vector<char>& good = goodStore;
	pieces.resize( count );
	good.assign( count, 0 );
	const size_t* const nodes = myGroupFlat.data() + first;
	box3dParallelFor(
		count,
		[&]( size_t k ) {
			const BodyHandle h = myState.glueNodes[nodes[k]].body;
			const Box3DBodyMirror* e = static_cast<const Box3DBodyMirror*>( myState.world.bodyUserDataByHandle( h ) );
			good[k] = e && e->type == b3dop::BodySettings::Type::Dynamic && rigidPiece( h, pieces[k] );
		},
		kMinParallelPieces, 64 );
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

float Estimator::fastestPointSpeed() const
{
	const b3dop::Box3DWorld& w = myState.world;
	float fastest = w.speedSetSinceStep();
	for ( const b3dop::BodyMove& m : myState.moves )
	{
		const float lin = std::sqrt( b3dop::dot3( m.lin, m.lin ) );
		// The reach is read only for a body that turns.
		const float speed = b3dop::dot3( m.ang, m.ang ) > 0.0f ? w.pointSpeedByHandle( m.handle, m.lin, m.ang ) : lin;
		if ( std::isfinite( speed ) )
			fastest = std::max( fastest, std::max( speed, lin ) );
	}
	return fastest;
}

void Estimator::run()
{
	Box3DSharedState& st = myState;
	const float dt = st.stepDt;
	if ( !( dt > 0.0f ) )
		return;
	const float threshold = st.world.hitSpeedThreshold();
	const float fastest = fastestPointSpeed();
	// No two bodies can close as fast as a hit: nothing to estimate.
	if ( !( 2.0f * fastest > threshold ) )
		return;
	makeGroupNodes();
	// How far (m) a body may move into a group's bounds in the trial: the
	// fastest, with a frame of gravity.
	const float* gravity = st.world.settings().gravity;
	const float fall = std::sqrt( b3dop::dot3( gravity, gravity ) ) * dt;
	const float margin = ( std::isfinite( fall ) ? fastest + fall : fastest ) * dt;
	std::vector<BodyHandle> carriers;
	// Each set of carriers' trial points: a compound that carries several
	// groups is tried once.
	std::map<std::vector<BodyHandle>, std::vector<b3dop::TrialContact>> tried;
	const size_t groups = myGroupStart.empty() ? 0 : myGroupStart.size() - 1;
	for ( size_t g = 0; g < groups; ++g )
	{
		const int group = static_cast<int>( g );
		const size_t* const nodes = myGroupFlat.data() + myGroupStart[g];
		const size_t count = myGroupStart[g + 1] - myGroupStart[g];
		// A group with no bond left has nothing to break.
		if ( std::none_of( nodes, nodes + count, [&st]( size_t i ) { return !st.glueNodes[i].bonds.empty(); } ) )
			continue;
		// The bodies that carry the group's shapes: its pieces, or the compound
		// body a piece is in.
		carriers.clear();
		for ( size_t k = 0; k < count; ++k )
		{
			const BodyHandle h = st.glueNodes[nodes[k]].body;
			const auto c = myCarrier.find( h );
			carriers.push_back( c != myCarrier.end() ? c->second : h );
		}
		std::sort( carriers.begin(), carriers.end() );
		carriers.erase( std::unique( carriers.begin(), carriers.end() ), carriers.end() );
		auto found = tried.find( carriers );
		if ( found == tried.end() )
		{
			found = tried.emplace( carriers, std::vector<b3dop::TrialContact>() ).first;
			st.world.trialContacts( carriers, dt, margin, found->second, threshold );
		}
		const std::vector<b3dop::TrialContact>& points = found->second;
		if ( points.empty() )
			continue;
		const b3dop::GlueBody* bodyA = groupBody( group );
		if ( !bodyA )
			continue;
		for ( const b3dop::TrialContact& p : points )
		{
			// Gravity alone brings a resting body in at g * dt: not a hit.
			if ( !( p.ownApproach > threshold ) )
				continue;
			const Side a = resolve( p.body, st.world.bodyUserDataByHandle( p.body ), p.shape );
			// A compound may carry pieces of another group.
			if ( a.node < 0 || st.glueGroup[static_cast<size_t>( a.node )] != group )
				continue;
			const Side b = resolve( p.other, p.otherUserData, p.otherShape );
			const int groupB = b.node >= 0 ? st.glueGroup[static_cast<size_t>( b.node )] : -1;
			// A body of the group's own (a compound's body against a held piece of
			// it), or a moving kinematic one, is no contact for the glue.
			if ( groupB == group || glueIgnoresContact( st, p.other, group ) )
				continue;
			const b3dop::GlueBody* bodyB = b.node >= 0 ? groupBody( groupB ) : plainBody( b );
			if ( !bodyB )
				continue;
			const float impulse = b3dop::glueContactEstimate( *bodyA, *bodyB, p.pos, p.normal, p.approach,
															  restitutionOf( a ) * restitutionOf( b ) );
			if ( impulse > 0.0f )
				st.glueNodes[static_cast<size_t>( a.node )].estimate += impulse;
		}
	}
}

} // namespace

void estimateGlueBreaks( Box3DSharedState& st )
{
	if ( st.glueNodes.empty() )
		return;
	refreshGlueGroups( st );
	if ( st.glueGroup.size() != st.glueNodes.size() )
		return;
	// No bond that can still break (all broken, or none with a finite Strength):
	// the estimate would be read by nothing. Worked out again when the bonds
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
		return;
	Estimator( st ).run();
}
