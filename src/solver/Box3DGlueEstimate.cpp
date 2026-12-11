// Box3DGlueEstimate.cpp
//
// Glue's hits, as RBD Bullet Solver gets them: before the frame's steps, the
// contacts of every glued body are brought up to where the bodies are
// (Box3DWorld::collideMarked, on the bodies marked here), and each point the
// two bodies close at within the frame, each with its velocity and a frame of
// its gravity, gives the piece whose shape it is on the impulse that would stop
// that approach (core/Box3DGlueEstimateMath.h). The gravity is what makes a resting
// body's weight a hit. Each side is the body that is there: a piece's own, or
// the compound that carries it; pieces glued by welds count as one body too
// (weldedBodyOf), as every glued group is one in Bullet. A held compound is
// estimated as the body its own pieces would make, free and falling, as
// Bullet's glue cluster is. A static or animated piece itself gets none, as a
// Bullet affector.
#include "core/Box3DGlueEstimateMath.h"
#include "core/Box3DMath.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/compound/Box3DCompoundInternal.h"
#include "solver/compound/Box3DCompoundSync.h"
#include "solver/joints/Box3DJointSync.h"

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

// The carriers' points are read on the pool from this many.
constexpr size_t kMinParallelCarriers = 256;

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
		const float* const g = st.world.settings().gravity;
		const float fall = std::sqrt( g[0] * g[0] + g[1] * g[1] + g[2] * g[2] ) * st.stepDt;
		for ( const auto& c : st.compounds )
		{
			st.compoundGroup[c->body] = compoundGlueGroup( st, *c );
			myCompounds[c->body] = c.get();
			if ( c->holder )
				myHeldFall = std::max( myHeldFall, fall * std::fabs( c->bodyProps.gravityScale ) );
		}
	}

	// The stages open under the solver's "Estimating Glue Breaks".
	void run( const SIM_Solver* solver );

private:
	Side resolve( BodyHandle body, void* userData, uint64_t shape );
	const b3dop::GlueBody* bodyOf( const Side& s );
	// The one body the dynamic pieces of glue group `group` make, for a piece on its own body: nullptr if it is the
	// only one, or one's pose or mass cannot be read.
	const b3dop::GlueBody* weldedBodyOf( int group );
	float restitutionOf( const Side& s ) const;
	// The body of a piece or a plain body as the estimate takes it, from a
	// dynamic body's pose and mass.
	bool rigidPiece( BodyHandle h, b3dop::RigidPiece& out ) const;
	// The bodies whose contacts are read: each glued piece's, or the compound
	// body that carries it, for the pieces with a bond left (sorted). Marked for
	// Box3DWorld::collideMarked, the marks of the last call taken off.
	void markCarriers();

	Box3DSharedState& myState;
	std::unordered_map<BodyHandle, Box3DCompound*> myCompounds;
	// A compound body -> whether its shape table was made again this call.
	std::unordered_map<BodyHandle, bool> myShapesRemade;
	// The bodies worked out this call.
	std::unordered_map<BodyHandle, b3dop::GlueBody> myBodies;
	// Dynamic ones whose pose or mass cannot be read.
	std::unordered_set<BodyHandle> myBodyBad;
	std::vector<BodyHandle> myCarriers;
	// weldedBodyOf: the nodes of each glue group, group g's in myGroupNodes [myGroupFirst[g], myGroupFirst[g + 1]),
	// listed when first needed, and the bodies worked out this call (not moving: none).
	std::vector<int> myGroupFirst;
	std::vector<int> myGroupNodes;
	std::unordered_map<int, b3dop::GlueBody> myGroupBodies;
	// The most a held group's gravity can add to an approach (m/s, glueApproach).
	float myHeldFall = 0.0f;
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
	s.node = glueNodeIndex( myState, body );
	if ( s.node >= 0 )
		return s;
	const auto c = myCompounds.find( body );
	if ( c == myCompounds.end() )
		return s;
	const int k = compoundsync::memberOfHit( myState, *c->second, shape, myShapesRemade[body] );
	if ( k < 0 )
		return s;
	const int node = glueNodeIndex( myState, c->second->members[static_cast<size_t>( k )].body );
	if ( node >= 0 )
	{
		s.node = node;
		s.entry = static_cast<Box3DBodyMirror*>(
			myState.world.bodyUserDataByHandle( myState.glueNodes[static_cast<size_t>( s.node )].body ) );
	}
	return s;
}

const b3dop::GlueBody* Estimator::weldedBodyOf( int group )
{
	auto known = myGroupBodies.find( group );
	if ( known == myGroupBodies.end() )
	{
		const std::vector<int>& of = myState.glueGroup;
		if ( myGroupFirst.empty() )
		{
			int count = 0;
			for ( const int g : of )
				count = std::max( count, g + 1 );
			myGroupFirst.assign( static_cast<size_t>( count ) + 1, 0 );
			for ( const int g : of )
				++myGroupFirst[static_cast<size_t>( g ) + 1];
			for ( size_t g = 1; g < myGroupFirst.size(); ++g )
				myGroupFirst[g] += myGroupFirst[g - 1];
			std::vector<int> next( myGroupFirst.begin(), myGroupFirst.end() - 1 );
			myGroupNodes.resize( of.size() );
			for ( size_t i = 0; i < of.size(); ++i )
				myGroupNodes[static_cast<size_t>( next[static_cast<size_t>( of[i] )]++ )] = static_cast<int>( i );
		}
		// The static and animated pieces hold the others and add no mass, nor do the disabled ones, which take no part.
		std::vector<BodyHandle> pieces;
		for ( int i = myGroupFirst[static_cast<size_t>( group )]; i < myGroupFirst[static_cast<size_t>( group ) + 1];
			  ++i )
		{
			const int node = myGroupNodes[static_cast<size_t>( i )];
			const BodyHandle h = myState.glueNodes[static_cast<size_t>( node )].body;
			if ( myState.world.typeByHandle( h ) == b3dop::BodySettings::Type::Dynamic &&
				 myState.world.isEnabledByHandle( h ) )
				pieces.push_back( h );
		}
		b3dop::GlueBody body;
		if ( pieces.size() > 1 )
			body = b3dop::glueBodyOf( compoundsync::mergeInBlocks( pieces.size(), [&]( size_t i ) {
				b3dop::RigidPiece p;
				if ( !rigidPiece( pieces[i], p ) )
					p.mass = 0.0f;
				return p;
			} ) );
		known = myGroupBodies.emplace( group, body ).first;
	}
	return known->second.moves ? &known->second : nullptr;
}

// The side's body: a held compound's is its members' (though static or
// kinematic), a welded piece's its group's, else its own rigid body if it is
// dynamic, else one that takes no impulse. A dynamic body that is not known as a body (a compound's body whose
// shape belongs to no piece) has none: nullptr, so the contact is left to its
// real impulse.
const b3dop::GlueBody* Estimator::bodyOf( const Side& s )
{
	if ( s.node >= 0 && !myCompounds.count( s.body ) &&
		 myState.world.typeByHandle( s.body ) == b3dop::BodySettings::Type::Dynamic )
	{
		if ( const b3dop::GlueBody* group = weldedBodyOf( myState.glueGroup[static_cast<size_t>( s.node )] ) )
			return group;
	}
	const auto known = myBodies.find( s.body );
	if ( known != myBodies.end() )
		return &known->second;
	if ( myBodyBad.count( s.body ) )
		return nullptr;
	b3dop::GlueBody body;
	const auto c = myCompounds.find( s.body );
	if ( c != myCompounds.end() && c->second->holder )
	{
		// Left immovable if its pose cannot be read or a piece has no mass.
		compoundsync::Pose pose;
		if ( compoundsync::bodyPose( myState.world, s.body, pose ) )
			body = b3dop::glueBodyAt( c->second->memberMass, pose.p, pose.q );
		const float scale = c->second->bodyProps.gravityScale * myState.stepDt;
		for ( int i = 0; i < 3 && body.moves; ++i )
			body.fall[i] = myState.world.settings().gravity[i] * scale;
	}
	else if ( myState.world.typeByHandle( s.body ) == b3dop::BodySettings::Type::Dynamic )
	{
		if ( !s.entry )
			return nullptr;
		b3dop::RigidPiece p;
		const bool read = rigidPiece( s.body, p );
		const b3dop::MergedBody mb = read ? b3dop::mergePieces( { p } ) : b3dop::MergedBody();
		if ( !mb.ok )
		{
			myBodyBad.insert( s.body );
			return nullptr;
		}
		body = b3dop::glueBodyOf( mb );
	}
	return &( myBodies[s.body] = body );
}

float Estimator::restitutionOf( const Side& s ) const
{
	// A compound bounces with its pieces' mean, whichever piece is hit.
	const auto c = myCompounds.find( s.body );
	if ( c != myCompounds.end() )
		return c->second->bodyProps.restitution;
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
	for ( const Box3DGlueNode& node : st.glueNodes )
	{
		// A compound's piece is carried by the compound's body.
		const auto c = st.compoundOf.find( node.body );
		myCarriers.push_back( c != st.compoundOf.end() ? c->second.compound->body : node.body );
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
				// A held compound is no part of a sleeping body's island: what rests asleep on it gives nothing.
				const auto c = myCompounds.find( h );
				if ( c == myCompounds.end() || !c->second->holder )
					return;
				points[k].erase( std::remove_if( points[k].begin(), points[k].end(),
												 [&world]( const b3dop::ClosingPoint& p ) {
													 return world.typeByHandle( p.other ) ==
																b3dop::BodySettings::Type::Dynamic &&
															!world.isAwakeByHandle( p.other );
												 } ),
								 points[k].end() );
			},
			kMinParallelCarriers, 64 );
	}
	UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Estimating Glue Breaks}/{Estimating" );
	for ( const std::vector<b3dop::ClosingPoint>& list : points )
		for ( const b3dop::ClosingPoint& p : list )
		{
			// Only what closes within the frame is a hit. Which side is held is
			// known below, so first the most it can close: a side that does not
			// move takes no step of gravity, and a held group's pieces add theirs.
			const float most = p.approach - std::min( p.fall, 0.0f ) - std::min( p.otherFall, 0.0f ) + myHeldFall;
			if ( !( most > 0.0f ) || p.separation > most * dt )
				continue;
			const Side a = resolve( p.body, st.world.bodyUserDataByHandle( p.body ), p.shape );
			if ( a.node < 0 )
				continue;
			// A static or animated piece takes no estimate, as Bullet's affectors: only the step's real impulses.
			if ( st.world.typeByHandle( st.glueNodes[static_cast<size_t>( a.node )].body ) !=
				 b3dop::BodySettings::Type::Dynamic )
				continue;
			const int group = st.glueGroup[static_cast<size_t>( a.node )];
			const Side b = resolve( p.other, p.otherUserData, p.otherShape );
			const int groupB = b.node >= 0 ? st.glueGroup[static_cast<size_t>( b.node )] : -1;
			// A body of the group's own (a compound's body against a held piece of
			// it), or a moving kinematic one, is no contact for the glue.
			if ( groupB == group || glueIgnoresContact( st, p.other, group ) )
				continue;
			const b3dop::GlueBody* bodyA = bodyOf( a );
			if ( !bodyA )
				continue;
			const b3dop::GlueBody* bodyB = bodyOf( b );
			if ( !bodyB )
				continue;
			const float approach = b3dop::glueApproach( *bodyA, *bodyB, p.approach, p.fall, p.otherFall, p.normal );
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
