// Box3DCompoundPieces.cpp
//
// What the solver asks of a compound's pieces each step: their moves, live
// poses, glue hits and the state and force a Force DOP sees.
#include "core/Box3DCompound.h"
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "core/Box3DShapes.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/Box3DState.h"
#include "solver/compound/Box3DCompoundInternal.h"
#include "solver/compound/Box3DCompoundSync.h"
#include "solver/joints/Box3DJointSync.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace compoundsync;

void expandCompoundMoves( Box3DSharedState& st )
{
	if ( st.compound.list.empty() )
		return;
	b3dop::Box3DWorld& w = st.world;
	std::unordered_map<BodyHandle, Box3DCompound*> byBody;
	byBody.reserve( st.compound.list.size() );
	for ( auto& c : st.compound.list )
		byBody[c->body] = c.get();
	const size_t original = st.moves.size();
	bool moved = false;
	for ( size_t i = 0; i < original; ++i )
	{
		const auto it = byBody.find( st.moves[i].handle );
		if ( it == byBody.end() )
			continue;
		moved = true;
		const b3dop::BodyMove ev = st.moves[i]; // push_back may move the vector
		Box3DCompound& c = *it->second;
		Pose cp;
		b3dop::copy3( cp.p, ev.pos );
		b3dop::copy4( cp.q, ev.rot );
		b3dop::MergedBody mb;
		bool awake = false;
		if ( !bodyMotion( w, c.body, mb, awake ) )
			continue;
		for ( Box3DCompoundMember& m : c.members )
		{
			if ( !m.entry )
				continue;
			const Pose pp = placed( cp, m );
			double com[3];
			centreOf( pp, m, com );
			b3dop::pieceVelocity( mb, com, m.entry->glued.lin, m.entry->glued.ang );
			st.moves.push_back( moveAt( *m.entry, m.body, pp, ev.fellAsleep, m.entry->glued.lin, m.entry->glued.ang ) );
		}
	}
	// A static compound does not move: its pieces are written once, when it is made or moved, as asleep (no later
	// event would say so). The compound's own event has the anchors of its bonds written again (markMovedBodies).
	for ( auto& c : st.compound.list )
	{
		Pose cp;
		if ( !c->writePieces || !bodyPose( w, c->body, cp ) )
			continue;
		c->writePieces = false;
		b3dop::BodyMove own;
		own.handle = c->body;
		b3dop::copy3( own.pos, cp.p );
		b3dop::copy4( own.rot, cp.q );
		st.moves.push_back( own );
		moved = true;
		for ( Box3DCompoundMember& m : c->members )
		{
			if ( !m.entry )
				continue;
			std::fill( m.entry->glued.lin, m.entry->glued.lin + 3, 0.0f );
			std::fill( m.entry->glued.ang, m.entry->glued.ang + 3, 0.0f );
			st.moves.push_back(
				moveAt( *m.entry, m.body, placed( cp, m ), true, m.entry->glued.lin, m.entry->glued.ang ) );
		}
	}
	// The parked bodies are where the pieces were: whatever reads one first
	// puts it where the piece is now (Box3DWorld::setLazyPose).
	if ( moved )
		w.invalidateLazyPoses();
}

void refreshLivePoses( Box3DSharedState& st )
{
	for ( auto& c : st.compound.list )
		c->livePoseOk = bodyPose( st.world, c->body, c->livePose );
}

void indexGlueNodes( Box3DSharedState& st )
{
	std::vector<char> parked( st.glue.nodes.size(), 0 );
	for ( const auto& c : st.compound.list )
		for ( Box3DCompoundMember& m : c->members )
		{
			m.glueNode = glueNodeIndex( st, m.body );
			if ( m.glueNode >= 0 )
				parked[static_cast<size_t>( m.glueNode )] = 1;
		}
	st.glue.looseNodes.clear();
	for ( size_t i = 0; i < st.glue.nodes.size(); ++i )
		if ( !parked[i] )
			st.glue.looseNodes.push_back( static_cast<int>( i ) );
}

int glueNodeIndex( const Box3DSharedState& st, BodyHandle h )
{
	// An entry left from an earlier graph does not name the body's node in this one.
	const size_t slot = static_cast<size_t>( b3dop::bodySlot( h ) ); // 0: past the end
	const int node = slot < st.glue.nodeBySlot.size() ? st.glue.nodeBySlot[slot] : -1;
	return node >= 0 && static_cast<size_t>( node ) < st.glue.nodes.size() &&
				   st.glue.nodes[static_cast<size_t>( node )].body == h
			   ? node
			   : -1;
}

Box3DCompound* compoundOfPiece( const Box3DSharedState& st, BodyHandle h, int& member )
{
	const auto it = st.compound.placeOf.find( h );
	member = it == st.compound.placeOf.end() ? -1 : it->second.member;
	return it == st.compound.placeOf.end() ? nullptr : it->second.compound;
}

namespace
{

// c.shapeMembers, made again when the body's shape count is not the one it was
// made for (shrink destroys shapes; it also clears the table).
void refreshShapeMembers( const Box3DSharedState& st, Box3DCompound& c )
{
	const int count = st.world.shapeCount( c.body );
	if ( c.shapeMembersCount == count )
		return;
	thread_local std::vector<uint64_t> keys;
	st.world.shapeKeys( c.body, keys );
	c.shapeMembers.clear();
	for ( size_t k = 0; k < c.members.size(); ++k )
	{
		const Box3DCompoundMember& m = c.members[k];
		for ( int i = m.shapeFirst; i < m.shapeFirst + m.shapeCount && static_cast<size_t>( i ) < keys.size(); ++i )
			c.shapeMembers.emplace_back( keys[static_cast<size_t>( i )], static_cast<int>( k ) );
	}
	std::sort( c.shapeMembers.begin(), c.shapeMembers.end() );
	c.shapeMembersCount = count;
}

// The member a shape of the compound's body is a copy of, -1 if none.
int memberOfShape( const Box3DCompound& c, uint64_t key )
{
	const auto it = std::lower_bound( c.shapeMembers.begin(), c.shapeMembers.end(), key,
									  []( const std::pair<uint64_t, int>& e, uint64_t k ) { return e.first < k; } );
	return it == c.shapeMembers.end() || it->first != key ? -1 : it->second;
}

} // namespace

int compoundsync::memberOfHit( const Box3DSharedState& st, Box3DCompound& c, uint64_t key, bool& remade )
{
	const int k = memberOfShape( c, key );
	if ( k >= 0 || remade )
		return k;
	remade = true;
	c.shapeMembersCount = -1;
	refreshShapeMembers( st, c );
	return memberOfShape( c, key );
}

void addCompoundGlueHits( Box3DSharedState& st, Box3DCompound& c, int group )
{
	// A held compound is read whenever anything moves: a static body is never awake itself.
	const bool held = c.holder != 0;
	if ( held ? !st.world.anyAwake() : !st.world.isAwake( c.body ) )
		return;
	// Contacts with pieces of its own group (one on welds resting on it, say)
	// carry weight, not hits.
	// A held compound also touches sleeping bodies, whose impulses are of the step they fell asleep in.
	const std::function<bool( BodyHandle )> ignored = [&st, group, held]( BodyHandle other ) {
		return ( held && !st.world.isAwake( other ) ) || ( group >= 0 && glueIgnoresContact( st, other, group ) );
	};
	st.world.contactImpulsesByShapeKey( c.body, c.shapeHits, &ignored );
	if ( c.shapeHits.empty() )
		return;
	refreshShapeMembers( st, c );
	bool remade = false;
	for ( const b3dop::ShapeImpulse& s : c.shapeHits )
	{
		const int k = memberOfHit( st, c, s.shape, remade );
		if ( k < 0 )
			continue;
		const int node = c.members[static_cast<size_t>( k )].glueNode;
		if ( node >= 0 )
			st.glue.nodes[static_cast<size_t>( node )].hits += s.impulse;
	}
}

bool compoundPieceState( Box3DSharedState& st, const Box3DBodyMirror& piece, b3dop::BodyState& out )
{
	const auto it = st.compound.placeOf.find( piece.handle );
	if ( it == st.compound.placeOf.end() )
		return false;
	const Box3DCompound& c = *it->second.compound;
	const Box3DCompoundMember& m = c.members[static_cast<size_t>( it->second.member )];
	Pose cp;
	b3dop::MergedBody mb;
	bool awake = false;
	b3dop::BodyState own;
	if ( !bodyPose( st.world, c.body, cp ) || !bodyMotion( st.world, c.body, mb, awake ) ||
		 !st.world.bodyState( piece.handle, own ) )
		return false;
	const Pose pp = placed( cp, m );
	out.awake = awake;
	out.mass = own.mass;
	centreOf( pp, m, out.com );
	b3dop::pieceVelocity( mb, out.com, out.lin, out.ang );
	return true;
}

bool compoundPieceAwake( Box3DSharedState& st, const Box3DBodyMirror& piece )
{
	const auto it = st.compound.placeOf.find( piece.handle );
	return it != st.compound.placeOf.end() && st.world.isAwake( it->second.compound->body );
}

bool compoundPieceForce( Box3DSharedState& st, const Box3DBodyMirror& piece, float force[3], float torque[3],
						 BodyHandle& target )
{
	const auto it = st.compound.placeOf.find( piece.handle );
	if ( it == st.compound.placeOf.end() )
		return false;
	const Box3DCompound& c = *it->second.compound;
	const Box3DCompoundMember& m = c.members[static_cast<size_t>( it->second.member )];
	Pose cp;
	b3dop::BodyState cs;
	if ( !bodyPose( st.world, c.body, cp ) || !st.world.bodyState( c.body, cs ) )
		return false;
	const Pose pp = placed( cp, m );
	// The torque about the compound's centre of mass: the piece's own plus
	// (where it acts - centre) x force. A force acts at the piece's centre.
	double at[3];
	centreOf( pp, m, at );
	const double r[3] = { at[0] - cs.com[0], at[1] - cs.com[1], at[2] - cs.com[2] };
	const double f[3] = { force[0], force[1], force[2] };
	double rxf[3];
	b3dop::cross3( r, f, rxf );
	for ( int i = 0; i < 3; ++i )
		torque[i] += static_cast<float>( rxf[i] );
	target = c.body;
	return true;
}
