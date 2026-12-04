// Box3DCompoundPieces.cpp
//
// What the solver asks of a compound's pieces each step: their moves, live
// poses, glue hits and the state and force a Force DOP sees.
#include "Box3DCompoundInternal.h"
#include "Box3DCompoundSync.h"
#include "Box3DHoudiniUtil.h"
#include "Box3DJointSync.h"
#include "Box3DState.h"
#include "core/Box3DCompound.h"
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "core/Box3DShapes.h"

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

void recordCompoundMotion( Box3DSharedState& st )
{
	if ( st.glueCompoundLoad <= 0.0f )
		return;
	for ( auto& c : st.compounds )
	{
		b3dop::MergedBody mb;
		bool awake = false;
		c->stepPreOk = st.world.isAwakeByHandle( c->body ) && bodyMotion( st.world, c->body, mb, awake ) && awake;
		c->stepPre = mb;
	}
}

void expandCompoundMoves( Box3DSharedState& st )
{
	if ( st.compounds.empty() )
		return;
	b3dop::Box3DWorld& w = st.world;
	std::unordered_map<BodyHandle, Box3DCompound*> byBody;
	byBody.reserve( st.compounds.size() );
	for ( auto& c : st.compounds )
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
			b3dop::pieceVelocity( mb, com, m.entry->glueLin, m.entry->glueAng );
			st.moves.push_back( moveAt( *m.entry, m.body, pp, ev.fellAsleep, m.entry->glueLin, m.entry->glueAng ) );
		}
	}
	// The parked bodies are where the pieces were: whatever reads one first
	// puts it where the piece is now (Box3DWorld::setLazyPose).
	if ( moved )
		w.invalidateLazyPoses();
}

void refreshLivePoses( Box3DSharedState& st )
{
	for ( auto& c : st.compounds )
		c->livePoseOk = bodyPose( st.world, c->body, c->livePose );
}

void refreshGlueSlots( Box3DSharedState& st )
{
	if ( st.glueSlotsCompounds == st.compoundsVersion && st.glueSlotsNodes == st.glueNodesVersion )
		return;
	st.glueSlotsCompounds = st.compoundsVersion;
	st.glueSlotsNodes = st.glueNodesVersion;
	int64_t top = -1;
	for ( const auto& c : st.compounds )
		for ( const Box3DCompoundMember& m : c->members )
			top = std::max( top, b3dop::bodySlot( m.body ) );
	for ( const Box3DGlueNode& n : st.glueNodes )
		top = std::max( top, b3dop::bodySlot( n.body ) );
	std::vector<Box3DGlueSlot>& slots = st.glueSlots;
	slots.assign( static_cast<size_t>( top + 1 ), Box3DGlueSlot() );
	// The slot `h` fills, null if none or if another body holds it already.
	auto slotFor = [&slots]( BodyHandle h ) -> Box3DGlueSlot* {
		const int64_t s = b3dop::bodySlot( h );
		if ( s < 0 )
			return nullptr;
		Box3DGlueSlot& g = slots[static_cast<size_t>( s )];
		if ( g.body && g.body != h )
		{
			g.shared = true;
			return nullptr;
		}
		g.body = h;
		return &g;
	};
	for ( const auto& c : st.compounds )
		for ( size_t k = 0; k < c->members.size(); ++k )
		{
			Box3DCompoundMember& m = c->members[k];
			m.glueNode = -1;
			if ( Box3DGlueSlot* g = slotFor( m.body ) )
			{
				g->compound = c.get();
				g->member = static_cast<int>( k );
			}
		}
	st.looseGlueNodes.clear();
	for ( size_t i = 0; i < st.glueNodes.size(); ++i )
	{
		const BodyHandle h = st.glueNodes[i].body;
		if ( Box3DGlueSlot* g = slotFor( h ) )
			g->node = static_cast<int>( i );
		int member = -1;
		if ( Box3DCompound* c = compoundOfPiece( st, h, member ) )
			c->members[static_cast<size_t>( member )].glueNode = static_cast<int>( i );
		else
			st.looseGlueNodes.push_back( static_cast<int>( i ) );
	}
}

int glueNodeIndex( const Box3DSharedState& st, BodyHandle h )
{
	const int64_t s = b3dop::bodySlot( h );
	if ( s < 0 || s >= static_cast<int64_t>( st.glueSlots.size() ) )
		return -1;
	const Box3DGlueSlot& g = st.glueSlots[static_cast<size_t>( s )];
	if ( g.shared )
	{
		const auto it = st.glueNodeOf.find( h );
		return it == st.glueNodeOf.end() ? -1 : it->second;
	}
	return g.body == h ? g.node : -1;
}

Box3DCompound* compoundOfPiece( const Box3DSharedState& st, BodyHandle h, int& member )
{
	member = -1;
	const int64_t s = b3dop::bodySlot( h );
	if ( s < 0 || s >= static_cast<int64_t>( st.glueSlots.size() ) )
		return nullptr;
	const Box3DGlueSlot& g = st.glueSlots[static_cast<size_t>( s )];
	if ( g.shared )
	{
		const auto it = st.compoundOf.find( h );
		if ( it == st.compoundOf.end() )
			return nullptr;
		member = it->second.second;
		return it->second.first;
	}
	if ( g.body != h || !g.compound )
		return nullptr;
	member = g.member;
	return g.compound;
}

namespace
{

// c.shapeMembers, made again when the body's shape count is not the one it was
// made for (shrink destroys shapes; it also clears the table).
void refreshShapeMembers( const Box3DSharedState& st, Box3DCompound& c )
{
	const int count = st.world.shapeCountByHandle( c.body );
	if ( c.shapeMembersCount == count )
		return;
	thread_local std::vector<uint64_t> keys;
	st.world.shapeKeysByHandle( c.body, keys );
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

// memberOfShape, making shapeMembers again once per call of
// addCompoundGlueHits (`remade`) when a key is missing: shapes recreated with
// the same count leave the table stale.
int memberOfHit( const Box3DSharedState& st, Box3DCompound& c, uint64_t key, bool& remade )
{
	const int k = memberOfShape( c, key );
	if ( k >= 0 || remade )
		return k;
	remade = true;
	c.shapeMembersCount = -1;
	refreshShapeMembers( st, c );
	return memberOfShape( c, key );
}

} // namespace

void addCompoundGlueHits( Box3DSharedState& st, Box3DCompound& c, int group )
{
	if ( st.world.typeByHandle( c.body ) != b3dop::BodySettings::Type::Dynamic || !st.world.isAwakeByHandle( c.body ) )
		return;
	// Contacts with pieces of its own group (one on welds resting on it, say)
	// carry weight, not hits.
	const std::function<bool( BodyHandle )> sameGroup = [&st, group]( BodyHandle other ) {
		return glueIgnoresContact( st, other, group );
	};
	st.world.contactImpulsesByShapeKey( c.body, c.shapeHits, group >= 0 ? &sameGroup : nullptr );
	const bool load = st.glueCompoundLoad > 0.0f && c.stepPreOk;
	if ( !load && c.shapeHits.empty() )
		return;
	refreshShapeMembers( st, c );
	bool remade = false;
	if ( !load )
	{
		for ( const b3dop::ShapeImpulse& s : c.shapeHits )
		{
			const int k = memberOfHit( st, c, s.shape, remade );
			if ( k < 0 )
				continue;
			const int node = c.members[static_cast<size_t>( k )].glueNode;
			if ( node >= 0 )
				st.glueNodes[static_cast<size_t>( node )].hits += s.impulse;
		}
		return;
	}
	// Inertial load: slowing the whole body at one point also loads the pieces
	// away from it. A piece takes at least the impulse it needs to follow the
	// body's change of motion (a piece touching the ground keeps its contact
	// hit when that is larger).
	bool awake = false;
	if ( !bodyPose( st.world, c.body, c.postPose ) || !bodyMotion( st.world, c.body, c.stepPost, awake ) )
		c.stepPost.ok = false;
	thread_local std::vector<float> memberHits;
	memberHits.assign( c.members.size(), 0.0f );
	for ( const b3dop::ShapeImpulse& s : c.shapeHits )
	{
		const int k = memberOfHit( st, c, s.shape, remade );
		if ( k >= 0 )
			memberHits[static_cast<size_t>( k )] += s.impulse;
	}
	for ( size_t k = 0; k < c.members.size(); ++k )
	{
		const Box3DCompoundMember& m = c.members[k];
		if ( m.glueNode < 0 )
			continue;
		float hits = memberHits[k];
		if ( c.stepPre.ok && c.stepPost.ok )
		{
			double com[3];
			centreOf( placed( c.postPose, m ), m, com );
			hits = std::max( hits, st.glueCompoundLoad * b3dop::pieceLoad( c.stepPre, c.stepPost, com, m.mass ) );
		}
		st.glueNodes[static_cast<size_t>( m.glueNode )].hits += hits;
	}
}

bool compoundPieceState( Box3DSharedState& st, const Box3DBodyMirror& piece, b3dop::BodyState& out )
{
	const auto it = st.compoundOf.find( piece.handle );
	if ( it == st.compoundOf.end() )
		return false;
	const Box3DCompound& c = *it->second.first;
	const Box3DCompoundMember& m = c.members[static_cast<size_t>( it->second.second )];
	Pose cp;
	b3dop::MergedBody mb;
	bool awake = false;
	b3dop::BodyState own;
	if ( !bodyPose( st.world, c.body, cp ) || !bodyMotion( st.world, c.body, mb, awake ) ||
		 !st.world.bodyStateByHandle( piece.handle, own ) )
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
	const auto it = st.compoundOf.find( piece.handle );
	return it != st.compoundOf.end() && st.world.isAwakeByHandle( it->second.first->body );
}

bool compoundPieceForce( Box3DSharedState& st, const Box3DBodyMirror& piece, float force[3], float torque[3],
						 BodyHandle& target )
{
	const auto it = st.compoundOf.find( piece.handle );
	if ( it == st.compoundOf.end() )
		return false;
	const Box3DCompound& c = *it->second.first;
	const Box3DCompoundMember& m = c.members[static_cast<size_t>( it->second.second )];
	Pose cp;
	b3dop::BodyState cs;
	if ( !bodyPose( st.world, c.body, cp ) || !st.world.bodyStateByHandle( c.body, cs ) )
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
