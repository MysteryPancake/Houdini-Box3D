// Box3DCompoundSync.cpp
//
// Glued groups as compound bodies: see Box3DCompoundSync.h. The maths is in
// core/Box3DCompound.h; this file keeps the groups in step with the bodies:
// merging, dissolving and shrinking compounds, and `syncCompounds`.
#include "Box3DCompoundSync.h"

#include "Box3DCompoundInternal.h"
#include "Box3DHoudiniUtil.h"
#include "Box3DJointSync.h"
#include "Box3DState.h"
#include "core/Box3DCompound.h"
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "core/Box3DShapes.h"

#include <UT/UT_PerfMonAutoEvent.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace compoundsync;

bool glueSameGroup( const Box3DSharedState& st, b3dop::BodyHandle body, int group )
{
	const auto n = st.glueNodeOf.find( body );
	if ( n != st.glueNodeOf.end() )
		return static_cast<size_t>( n->second ) < st.glueGroup.size() &&
			   st.glueGroup[static_cast<size_t>( n->second )] == group;
	const auto g = st.compoundGroup.find( body );
	return g != st.compoundGroup.end() && g->second == group;
}

bool glueIgnoresContact( const Box3DSharedState& st, b3dop::BodyHandle other, int group )
{
	if ( glueSameGroup( st, other, group ) )
		return true;
	if ( st.world.typeByHandle( other ) != b3dop::BodySettings::Type::Kinematic )
		return false;
	// A kinematic body at rest (the Solver SOP's collision pieces) is a ground
	// like any other: a landing on it is a hit. Only one that is moving is not.
	b3dop::BodyState state;
	if ( !st.world.bodyStateByHandle( other, state ) )
		return false;
	const float speed2 = state.lin[0] * state.lin[0] + state.lin[1] * state.lin[1] + state.lin[2] * state.lin[2] +
						 state.ang[0] * state.ang[0] + state.ang[1] * state.ang[1] + state.ang[2] * state.ang[2];
	return speed2 > kMovingKinematicSpeed2;
}

int compoundGlueGroup( const Box3DSharedState& st, const Box3DCompound& c )
{
	for ( const Box3DCompoundMember& m : c.members )
	{
		const auto n = st.glueNodeOf.find( m.body );
		if ( n != st.glueNodeOf.end() && static_cast<size_t>( n->second ) < st.glueGroup.size() )
			return st.glueGroup[static_cast<size_t>( n->second )];
	}
	return -1;
}

namespace compoundsync
{

bool bodyPose( const b3dop::Box3DWorld& w, BodyHandle h, Pose& out )
{
	return w.getTransformByHandle( h, out.p, out.q );
}

// Where a piece is when its compound body is at `body`.
Pose placed( const Pose& body, const Box3DCompoundMember& m )
{
	Pose out;
	const double lp[3] = { m.lp[0], m.lp[1], m.lp[2] };
	double r[3];
	b3dop::quatRotate( body.q, lp, r );
	for ( int i = 0; i < 3; ++i )
		out.p[i] = body.p[i] + r[i];
	b3dop::quatMul( body.q, m.lq, out.q );
	b3dop::sanitizeQuat( out.q );
	return out;
}

// The centre of mass of a piece placed at `pp`.
void centreOf( const Pose& pp, const Box3DCompoundMember& m, double out[3] )
{
	const double c[3] = { m.centre[0], m.centre[1], m.centre[2] };
	double r[3];
	b3dop::quatRotate( pp.q, c, r );
	for ( int i = 0; i < 3; ++i )
		out[i] = pp.p[i] + r[i];
}

// A body's centre of mass and velocity, as the rigid body pieceVelocity needs.
bool bodyMotion( const b3dop::Box3DWorld& w, BodyHandle h, b3dop::MergedBody& mb, bool& awake )
{
	b3dop::BodyState s;
	if ( !w.bodyStateByHandle( h, s ) )
		return false;
	for ( int i = 0; i < 3; ++i )
	{
		mb.com[i] = s.com[i];
		mb.lin[i] = s.lin[i];
		mb.ang[i] = s.ang[i];
	}
	mb.ok = true;
	awake = s.awake;
	return true;
}

} // namespace compoundsync

namespace
{

// The glue nodes that can be reached from `seeds` through the live bonds
// (their nodes' bonds), grouped by component: `of` is a node's component
// number (-1: not reached), `nodes` the nodes of each component. Work in
// proportion to the components, not to the scene (but for clearing `of`).
struct Reach
{
	std::vector<int> of;
	std::vector<std::vector<int>> nodes;
	int componentOf( int node ) const
	{
		return static_cast<size_t>( node ) < of.size() ? of[static_cast<size_t>( node )] : -1;
	}
};

// Whether glue nodes `a` and `b` are still joined through live bonds, found by
// searching from both at once, a node at a time, until the searches meet. In a
// mesh of bonds (a wall) the neighbours of a broken bond are joined by a short
// way round and the searches meet within a few nodes; when one side is used up
// without meeting, or the search grows past `kMaxNodes`, the answer is false
// (the caller works the components out the full way).
bool stillJoined( const Box3DSharedState& st, int a, int b )
{
	constexpr size_t kMaxNodes = 512;
	if ( a == b )
		return true;
	std::unordered_map<int, char> mark; // 1: reached from a, 2: from b
	std::vector<int> queue[2] = { { a }, { b } };
	size_t head[2] = { 0, 0 };
	mark[a] = 1;
	mark[b] = 2;
	for ( int side = 0;; side ^= 1 )
	{
		if ( head[side] >= queue[side].size() )
		{
			// This side is used up. Without meeting the other, they are apart.
			return false;
		}
		const int n = queue[side][head[side]++];
		for ( const BodyHandle h : st.glueNodes[static_cast<size_t>( n )].partners )
		{
			const auto it = st.glueNodeOf.find( h );
			if ( it == st.glueNodeOf.end() )
				continue;
			const auto ins = mark.emplace( it->second, static_cast<char>( side + 1 ) );
			if ( !ins.second )
			{
				if ( ins.first->second != side + 1 )
					return true; // reached by the other search
				continue;
			}
			queue[side].push_back( it->second );
		}
		if ( mark.size() > kMaxNodes )
			return false;
	}
}

Reach reachFrom( const Box3DSharedState& st, const std::vector<int>& seeds )
{
	Reach r;
	r.of.assign( st.glueNodes.size(), -1 );
	std::vector<int> stack;
	for ( const int seed : seeds )
	{
		if ( r.of[static_cast<size_t>( seed )] >= 0 )
			continue;
		const int id = static_cast<int>( r.nodes.size() );
		r.nodes.emplace_back();
		r.of[static_cast<size_t>( seed )] = id;
		stack.push_back( seed );
		while ( !stack.empty() )
		{
			const int n = stack.back();
			stack.pop_back();
			r.nodes[static_cast<size_t>( id )].push_back( n );
			// The bond's other node, by its index in the bond list: no lookup by body.
			for ( const Box3DJointEntry* e : st.glueNodes[static_cast<size_t>( n )].bonds )
			{
				if ( e->glueIndex < 0 || static_cast<size_t>( e->glueIndex ) >= st.glueBondNodes.size() )
					continue;
				const std::pair<int, int>& ab = st.glueBondNodes[static_cast<size_t>( e->glueIndex )];
				const int other = ab.first == n ? ab.second : ab.first;
				if ( r.of[static_cast<size_t>( other )] < 0 )
				{
					r.of[static_cast<size_t>( other )] = id;
					stack.push_back( other );
				}
			}
		}
	}
	return r;
}

} // namespace

namespace compoundsync
{

// A piece the compound can carry: a plain dynamic body.
bool eligible( const Box3DBodyMirror& e )
{
	const b3dop::BodyProps& p = e.props;
	return e.handle && !e.wholeObject && e.dynamic() && !e.animated && !e.shapeless && !e.meshShapes && p.enabled;
}

bool holds( const Box3DBodyMirror& e )
{
	using Type = b3dop::BodySettings::Type;
	return e.handle && !e.wholeObject && !e.agentBody && e.props.enabled &&
		   ( e.type == Type::Static || ( e.type == Type::Kinematic && e.animated ) );
}

uint64_t keyOf( const Box3DBodyMirror& e )
{
	return b3dop::makeBodyKey( e.objectId, e.pointId );
}

} // namespace compoundsync

namespace
{

// A parked piece's transform is not set every step (expandCompoundMoves):
// the world brings it up to date from here when something reads it.
void installPoseRefresher( Box3DSharedState& st )
{
	if ( st.world.hasPoseRefresher() )
		return;
	Box3DSharedState* const sp = &st;
	st.world.setPoseRefresher( [sp]( BodyHandle h ) {
		const auto it = sp->compoundOf.find( h );
		if ( it == sp->compoundOf.end() )
			return;
		const Box3DCompound& c = *it->second.first;
		Pose cp;
		if ( !bodyPose( sp->world, c.body, cp ) )
			return;
		const Pose pp = placed( cp, c.members[static_cast<size_t>( it->second.second )] );
		sp->world.setTransformByHandle( h, pp.p, pp.q );
	} );
}

} // namespace

namespace compoundsync
{

// A move event for a piece of `entry` put at `pp`.
b3dop::BodyMove moveAt( Box3DBodyMirror& entry, BodyHandle body, const Pose& pp, bool asleep, const float lin[3],
						const float ang[3] )
{
	b3dop::BodyMove mv;
	mv.userData = &entry;
	mv.handle = body;
	b3dop::copy3( mv.pos, pp.p );
	b3dop::copy4( mv.rot, pp.q );
	if ( lin )
		b3dop::copy3( mv.lin, lin );
	if ( ang )
		b3dop::copy3( mv.ang, ang );
	mv.fellAsleep = asleep;
	return mv;
}

} // namespace compoundsync

namespace
{

// Takes a piece out of its compound: enabled (a piece the user disabled stays
// disabled) and, if the compound's pose `cp` is known, put where the compound
// has it, moving as `motion` says (asleep if the compound is not
// `awake`). A piece another node edited keeps the pose the edit gave it, and the
// velocity of its point.
void releasePiece( b3dop::Box3DWorld& w, const Box3DCompoundMember& m, const Pose* cp, bool awake,
				   const b3dop::MergedBody& motion )
{
	Box3DBodyMirror& e = *m.entry;
	if ( e.props.enabled )
		w.setEnabledByHandle( m.body, true );
	if ( e.glueEdited )
	{
		w.setVelocityByHandle( m.body, e.lin, e.ang );
	}
	else if ( cp )
	{
		const Pose pp = placed( *cp, m );
		w.setTransformByHandle( m.body, pp.p, pp.q );
		if ( awake )
		{
			float lin[3], ang[3];
			double com[3];
			centreOf( pp, m, com );
			b3dop::pieceVelocity( motion, com, lin, ang );
			w.setVelocityByHandle( m.body, lin, ang );
		}
		else
		{
			w.sleepByHandle( m.body );
		}
	}
	e.inCompound = false;
	e.glueEdited = false;
}

// The component with the most pieces (the lowest number on a tie), -1 if there
// are none; `best` is its piece count.
int largestComponent( const std::unordered_map<int, size_t>& count, size_t& best )
{
	int stay = -1;
	best = 0;
	for ( const auto& kv : count )
		if ( kv.second > best || ( kv.second == best && kv.first < stay ) )
		{
			stay = kv.first;
			best = kv.second;
		}
	return stay;
}

// The compound's mass and inertia from its members' own, which hold their inertia scale or custom or bounding box
// inertia: kept on it (memberMass) and set on its body, but a held one, which has no mass of its own. Left as the
// shapes give it if a member has no mass.
void applyMemberMass( b3dop::Box3DWorld& w, Box3DCompound& c )
{
	// In the compound body's space, at rest: only the mass properties are read.
	std::vector<b3dop::RigidPiece> pieces( c.members.size() );
	for ( size_t i = 0; i < c.members.size(); ++i )
	{
		const Box3DCompoundMember& m = c.members[i];
		b3dop::RigidPiece& pc = pieces[i];
		const double centre[3] = { m.centre[0], m.centre[1], m.centre[2] };
		double offset[3];
		b3dop::quatRotate( m.lq, centre, offset );
		for ( int k = 0; k < 3; ++k )
		{
			pc.pos[k] = m.lp[k] + offset[k];
			pc.inertia[k] = m.inertia[k];
			pc.inertiaOff[k] = m.inertiaOff[k];
		}
		std::copy( m.lq, m.lq + 4, pc.rot );
		pc.mass = m.mass;
	}
	c.memberMass = b3dop::mergePieces( pieces );
	const b3dop::MergedBody& mb = c.memberMass;
	if ( c.holder || !mb.ok )
		return;
	float com[3], diag[3], off[3];
	for ( int k = 0; k < 3; ++k )
	{
		com[k] = static_cast<float>( mb.com[k] );
		diag[k] = static_cast<float>( mb.inertia[4 * k] );
	}
	off[0] = static_cast<float>( mb.inertia[1] ); // xy
	off[1] = static_cast<float>( mb.inertia[2] ); // xz
	off[2] = static_cast<float>( mb.inertia[5] ); // yz
	w.setMassDataByHandle( c.body, mb.mass, com, diag, off );
}

// The compound's body-level settings again, from the members it has now.
void updateBodyProps( b3dop::Box3DWorld& w, Box3DCompound& c )
{
	std::vector<std::pair<const b3dop::BodyProps*, float>> weighted;
	weighted.reserve( c.members.size() );
	for ( const Box3DCompoundMember& m : c.members )
		weighted.emplace_back( &m.props, m.mass );
	b3dop::BodyProps p = b3dop::mergedBodyProps( weighted );
	p.fixedRotation = p.fixedRotation && !c.holder; // a held compound turns as its holder does
	const b3dop::BodyProps& o = c.bodyProps;
	if ( p.friction != o.friction || p.restitution != o.restitution )
		w.setMaterialByHandle( c.body, p.friction, p.restitution );
	if ( p.linearDamping != o.linearDamping || p.angularDamping != o.angularDamping )
		w.setDampingByHandle( c.body, p.linearDamping, p.angularDamping );
	if ( p.gravityScale != o.gravityScale )
		w.setGravityScaleByHandle( c.body, p.gravityScale );
	if ( p.ccdThreshold != o.ccdThreshold )
		w.setCcdThresholdByHandle( c.body, p.ccdThreshold );
	if ( p.sleepThreshold != o.sleepThreshold )
		w.setSleepThresholdByHandle( c.body, p.sleepThreshold );
	if ( p.fastRotation != o.fastRotation )
		w.setFastRotationByHandle( c.body, p.fastRotation );
	if ( p.fixedRotation != o.fixedRotation )
		w.setFixedRotationByHandle( c.body, p.fixedRotation );
	if ( p.fastObject != o.fastObject )
		w.setBulletByHandle( c.body, p.fastObject );
	if ( p.contactRecycling != o.contactRecycling )
		w.setContactRecyclingByHandle( c.body, p.contactRecycling );
	if ( p.enableSleep != o.enableSleep )
		w.setSleepEnabledByHandle( c.body, p.enableSleep );
	c.bodyProps = p;
}

} // namespace

namespace compoundsync
{

// Enables the pieces where the compound left them and destroys the compound
// body. Pieces whose entry is gone (`entry` null) were destroyed with their
// points.
void dissolve( Box3DSharedState& st, Box3DCompound& c )
{
	b3dop::Box3DWorld& w = st.world;
	Pose cp;
	b3dop::MergedBody mb;
	bool awake = false;
	const bool have = bodyPose( w, c.body, cp ) && bodyMotion( w, c.body, mb, awake );
	// Held pieces simulate from here, though a static body is never awake.
	awake = awake || c.holder;
	++st.compoundsVersion;
	for ( Box3DCompoundMember& m : c.members )
	{
		st.compoundOf.erase( m.body );
		if ( m.entry )
			releasePiece( w, m, have ? &cp : nullptr, awake, mb );
	}
	w.destroyBody( c.body );
}

// Points each piece at its entry now (null: its point, and body, are gone).
// True if some piece is gone, was edited, or differs from what was merged.
bool resolveMembers( Box3DSharedState& st, Box3DCompound& c )
{
	bool changed = false;
	for ( const auto& held : c.holding )
	{
		const Box3DBodyMirror* h = st.mirror.find( held.first );
		changed =
			changed || !h || h->handle != held.second || !st.isLive( *h ) || !holds( *h ) || h->type != c.holderType;
	}
	for ( Box3DCompoundMember& m : c.members )
	{
		Box3DBodyMirror* e = st.mirror.find( m.key );
		if ( !e || e->handle != m.body || !st.isLive( *e ) )
		{
			m.entry = nullptr;
			changed = true;
			continue;
		}
		m.entry = e;
		if ( e->glueEdited || !eligible( *e ) || e->shapeSig != m.shapeSig || !( e->props == m.props ) )
			changed = true;
	}
	return changed;
}

// Which Glue bonds join two pieces of one compound. `nodes`: only the bonds of
// those glue nodes (the components a change was in); null: all.
void markCompoundBonds( Box3DSharedState& st, const std::vector<int>* nodes )
{
	auto mark = [&st]( Box3DJointEntry* e ) {
		const auto a = st.compoundOf.find( e->bodyA );
		const auto b = st.compoundOf.find( e->bodyB );
		// A bond to what holds a compound is inside it too: it reads nothing.
		const auto held = [&st]( const auto& in, b3dop::BodyHandle other ) {
			return in != st.compoundOf.end() && in->second.first->holder && other &&
				   st.world.typeByHandle( other ) != b3dop::BodySettings::Type::Dynamic;
		};
		e->inCompound =
			( a != st.compoundOf.end() && b != st.compoundOf.end() && a->second.first == b->second.first ) ||
			held( a, e->bodyB ) || held( b, e->bodyA );
	};
	if ( !nodes )
	{
		for ( Box3DJointEntry* e : st.glueBonds )
			mark( e );
		return;
	}
	for ( const int n : *nodes )
		for ( Box3DJointEntry* e : st.glueNodes[static_cast<size_t>( n )].bonds )
			mark( e );
}

} // namespace compoundsync

namespace
{

void dissolveAll( Box3DSharedState& st )
{
	for ( auto& c : st.compounds )
	{
		resolveMembers( st, *c );
		dissolve( st, *c );
	}
	st.compounds.clear();
	st.compoundOf.clear();
	++st.compoundsVersion;
}

} // namespace

namespace compoundsync
{

// Takes the pieces whose component is not `mainId` out of the compound and
// keeps the body (and the contacts of the pieces that stay): they are enabled
// where the compound has them, their shapes destroyed, and the body keeps the
// momentum of the pieces that stay, which still move as one rigid body. False,
// with nothing changed, if the compound's body cannot be read.
bool shrink( Box3DSharedState& st, Box3DCompound& c, const std::vector<int>& cid, int mainId )
{
	b3dop::Box3DWorld& w = st.world;
	Pose cp;
	b3dop::MergedBody was;
	bool awake = false;
	if ( !bodyPose( w, c.body, cp ) || !bodyMotion( w, c.body, was, awake ) )
		return false;
	awake = awake || c.holder; // as dissolve

	++st.compoundsVersion;
	std::vector<Box3DCompoundMember> kept;
	std::vector<std::pair<int, int>> doomed;
	kept.reserve( c.members.size() );
	for ( size_t k = 0; k < c.members.size(); ++k )
	{
		Box3DCompoundMember& m = c.members[k];
		if ( cid[k] == mainId )
		{
			kept.push_back( m );
			continue;
		}
		doomed.emplace_back( m.shapeFirst, m.shapeCount );
		st.compoundOf.erase( m.body );
		releasePiece( w, m, &cp, awake, was );
	}
	w.destroyShapeRangesByHandle( c.body, doomed );

	int first = 0;
	for ( size_t k = 0; k < kept.size(); ++k )
	{
		kept[k].shapeFirst = first;
		first += kept[k].shapeCount;
		st.compoundOf[kept[k].body] = { &c, static_cast<int>( k ) };
	}
	c.members = std::move( kept );
	c.shapeMembers.clear();
	c.shapeMembersCount = -1;
	w.applyMassFromShapes( c.body );
	applyMemberMass( w, c );
	updateBodyProps( w, c );

	// The pieces that stay move as a rigid body with the old motion: its
	// centre of mass moved, so its velocity is v + w x (new centre - old centre).
	b3dop::BodyState now;
	if ( !c.holder && awake && w.bodyStateByHandle( c.body, now ) )
	{
		float lin[3], ang[3];
		b3dop::pieceVelocity( was, now.com, lin, ang );
		w.setVelocityByHandle( c.body, lin, ang );
	}
	return true;
}

} // namespace compoundsync

namespace
{

// Merging a group: how many pieces are worth reading on several threads, and how
// many a thread takes at a time.
constexpr size_t kMinParallelMerge = 64;
constexpr size_t kMergeGrain = 16;

// Pieces merged at once before their shapes are added in bulk.
constexpr size_t kMinBulkMerge = 1024;

// What merge() works out about a piece before any shape is made.
struct MergePiece
{
	bool ok = false;
	b3dop::BakedShapes baked;
};

// The piece `e` as a member of a compound at `lead` (`conj`: its rotation
// inverted), its motion, and its shapes moved to where the compound has them.
// Only reads the world. False if the body's pose or mass cannot be read.
bool readMergePiece( const b3dop::Box3DWorld& w, Box3DBodyMirror& e, const Pose& lead, const float conj[4],
					 Box3DCompoundMember& m, b3dop::RigidPiece& pc, b3dop::BakedShapes& baked )
{
	Pose mp;
	float mass = 0, centre[3] = {}, inertia[3] = {}, off[3] = {};
	if ( !bodyPose( w, e.handle, mp ) || !w.getMassDataByHandle( e.handle, mass, centre, inertia, off ) )
		return false;
	m.key = keyOf( e );
	m.body = e.handle;
	m.entry = &e;
	const double d[3] = { mp.p[0] - lead.p[0], mp.p[1] - lead.p[1], mp.p[2] - lead.p[2] };
	double r[3];
	b3dop::quatRotate( conj, d, r );
	for ( int i = 0; i < 3; ++i )
		m.lp[i] = static_cast<float>( r[i] );
	b3dop::quatMul( conj, mp.q, m.lq );
	b3dop::sanitizeQuat( m.lq );
	w.bakeShapesByHandle( e.handle, m.lp, m.lq, baked );
	std::copy( centre, centre + 3, m.centre );
	std::copy( inertia, inertia + 3, m.inertia );
	std::copy( off, off + 3, m.inertiaOff );
	m.mass = mass;
	m.props = e.props;
	m.shapeSig = e.shapeSig;

	const double centre3[3] = { centre[0], centre[1], centre[2] };
	double c3[3];
	b3dop::quatRotate( mp.q, centre3, c3 );
	for ( int i = 0; i < 3; ++i )
	{
		pc.pos[i] = mp.p[i] + c3[i];
		pc.rot[i] = mp.q[i];
		pc.inertia[i] = inertia[i];
		pc.inertiaOff[i] = off[i];
	}
	pc.rot[3] = mp.q[3];
	pc.mass = mass;
	w.getVelocityByHandle( e.handle, pc.lin, pc.ang );
	return true;
}

// The compound body of `group`, with the pieces still simulated beside it
// (parkPieces makes it take their place). Null, with nothing changed, if Box3D
// refuses a shape.
std::unique_ptr<Box3DCompound> buildCompound( Box3DSharedState& st, const std::vector<Box3DBodyMirror*>& group,
											  const Box3DBodyMirror* holder )
{
	b3dop::Box3DWorld& w = st.world;
	Pose lead; // the compound body's origin: the holder's, to follow it exactly
	if ( !bodyPose( w, holder ? holder->handle : group[0]->handle, lead ) )
		return nullptr;

	b3dop::BodySettings bs = b3dop::nodeBodyDefaults();
	bs.type = holder ? holder->type : b3dop::BodySettings::Type::Dynamic;
	bs.startAwake = false;
	std::vector<std::pair<const b3dop::BodyProps*, float>> weighted;
	weighted.reserve( group.size() );
	for ( const Box3DBodyMirror* e : group )
	{
		bs.startAwake = bs.startAwake || e->awake || w.isAwakeByHandle( e->handle );
		weighted.emplace_back( &e->props, w.massByHandle( e->handle ) );
	}
	bs.props = b3dop::mergedBodyProps( weighted );
	bs.props.fixedRotation = bs.props.fixedRotation && !holder;
	const BodyHandle body = w.createBody( bs, lead.p, lead.q );
	if ( !body )
		return nullptr;

	auto c = std::make_unique<Box3DCompound>();
	c->body = body;
	c->serial = ++st.compoundSerial;
	c->bodyProps = bs.props;
	if ( holder )
	{
		c->holder = holder->handle;
		c->holderKey = keyOf( *holder );
		c->holderType = holder->type;
		c->writePieces = holder->type == b3dop::BodySettings::Type::Static;
	}
	float conj[4];
	b3dop::quatConj( lead.q, conj );
	// Read and bake the pieces first, on many threads: moving each hull is most
	// of the work, and only adding the shapes to the body changes the world.
	const size_t count = group.size();
	std::vector<MergePiece> ready( count );
	std::vector<b3dop::RigidPiece> pieces( count );
	c->members.resize( count );
	box3dParallelFor(
		count,
		[&]( size_t i ) {
			ready[i].ok = readMergePiece( w, *group[i], lead, conj, c->members[i], pieces[i], ready[i].baked );
		},
		kMinParallelMerge, kMergeGrain );
	int first = 0;
	bool ok = true;
	for ( size_t i = 0; i < count && ok; ++i )
	{
		Box3DCompoundMember& m = c->members[i];
		const int n = ready[i].ok ? w.copyShapesByHandle( m.body, body, m.lp, m.lq, &ready[i].baked ) : 0;
		ready[i].baked.clear();
		m.shapeFirst = first;
		m.shapeCount = n;
		first += n;
		ok = n > 0;
	}
	if ( !ok )
	{
		w.destroyBody( body ); // its shapes go with it; the pieces are untouched
		return nullptr;
	}

	// The copied shapes have their pieces' materials: the body's is the pieces' mean.
	w.setMaterialByHandle( body, bs.props.friction, bs.props.restitution );
	// The body's extents come with it: a kinematic compound without them looks still while it turns, and sleeps.
	w.applyMassFromShapes( body );
	applyMemberMass( w, *c );
	if ( holder )
		return c; // no mass or velocity of its own
	const b3dop::MergedBody mb = b3dop::mergePieces( pieces );
	if ( !bs.startAwake )
		w.sleepByHandle( body );
	else if ( mb.ok )
		w.setVelocityByHandle( body, mb.lin, mb.ang );
	return c;
}

// The compound takes the place of its pieces, which are parked (disabled).
void parkPieces( Box3DSharedState& st, std::unique_ptr<Box3DCompound> c )
{
	b3dop::Box3DWorld& w = st.world;
	Box3DCompound* raw = c.get();
	installPoseRefresher( st );
	++st.compoundsVersion;
	for ( size_t i = 0; i < raw->members.size(); ++i )
	{
		Box3DCompoundMember& m = raw->members[i];
		w.setEnabledByHandle( m.body, false );
		// Parked where it is: from now on it is brought up to date only when read.
		w.setLazyPose( m.body, true );
		m.entry->inCompound = true;
		m.entry->glueEdited = false;
		if ( st.compoundIds && !m.entry->compoundListed )
		{
			m.entry->compoundListed = true;
			st.compoundIdKeys.push_back( m.key );
		}
		st.compoundOf[m.body] = { raw, static_cast<int>( i ) };
	}
	st.compounds.push_back( std::move( c ) );
}

} // namespace

namespace compoundsync
{

// One compound from `group` (sorted by key, the first is the leader, the
// compound's origin). False, with nothing changed, if Box3D refuses a shape.
bool merge( Box3DSharedState& st, const std::vector<Box3DBodyMirror*>& group )
{
	std::unique_ptr<Box3DCompound> c = buildCompound( st, group, nullptr );
	if ( !c )
		return false;
	parkPieces( st, std::move( c ) );
	return true;
}

} // namespace compoundsync

void queueCompoundIds( Box3DSharedState& st )
{
	if ( !st.compoundIds || ( st.compounds.empty() && st.compoundIdKeys.empty() ) )
		return;
	const auto queue = [&st]( Box3DBodyMirror& entry, int id ) {
		Box3DPointWrite w;
		w.entry = &entry;
		w.objectId = entry.objectId;
		w.flags = Box3DPointWrite::kCompound;
		w.compoundId = id;
		st.pointWrites.push_back( w );
		entry.compoundShown = id;
	};
	for ( const std::unique_ptr<Box3DCompound>& c : st.compounds )
	{
		int64_t lowest = std::numeric_limits<int64_t>::max();
		for ( const Box3DCompoundMember& m : c->members )
			if ( m.entry )
				lowest = std::min( lowest, m.entry->pointId );
		const int id = static_cast<int>( lowest );
		for ( const Box3DCompoundMember& m : c->members )
		{
			if ( !m.entry || m.entry->compoundShown == id )
				continue;
			if ( !m.entry->compoundListed )
			{
				m.entry->compoundListed = true;
				st.compoundIdKeys.push_back( m.key );
			}
			queue( *m.entry, id );
		}
	}
	// Pieces that left their compound show -1 again.
	size_t kept = 0;
	for ( const uint64_t key : st.compoundIdKeys )
	{
		Box3DBodyMirror* entry = st.mirror.find( key );
		if ( !entry )
			continue;
		if ( entry->inCompound )
		{
			st.compoundIdKeys[kept++] = key;
			continue;
		}
		if ( entry->compoundShown != -1 )
			queue( *entry, -1 );
		entry->compoundListed = false;
	}
	st.compoundIdKeys.resize( kept );
}

namespace
{

// The glue groups of pieces this frame and what became of them (syncCompounds).
struct GroupPlan
{
	bool partial = false;		// only the components of the touched nodes
	b3dop::GlueComponents comp; // all the nodes' components
	Reach reach;				// or only those of the touched nodes
	std::vector<std::vector<Box3DBodyMirror*>> groups;
	// Each group's static and animated pieces, the one its compound follows first.
	std::vector<std::vector<Box3DBodyMirror*>> holders;
	std::vector<char> ok, covered;
	int componentOf( int node ) const
	{
		return partial ? reach.componentOf( node ) : comp.of[static_cast<size_t>( node )];
	}
};

// A holder of group `g`: static ones hold together (the first by key is followed), but two animated pieces, or
// one and a static one, may move apart: such a group is left to the welds.
void addHolder( GroupPlan& plan, size_t g, Box3DBodyMirror* e )
{
	using Type = b3dop::BodySettings::Type;
	std::vector<Box3DBodyMirror*>& h = plan.holders[g];
	if ( !h.empty() && ( e->type == Type::Kinematic || h.front()->type == Type::Kinematic ) )
		plan.ok[g] = 0;
	h.push_back( e );
	if ( keyOf( *e ) < keyOf( *h.front() ) )
		std::swap( h.front(), h.back() );
}

// The holders compound `c` watches: its group's.
void setHolding( Box3DCompound& c, const std::vector<Box3DBodyMirror*>& holders )
{
	c.holding.clear();
	for ( const Box3DBodyMirror* h : holders )
		c.holding.emplace_back( keyOf( *h ), h->handle );
}

// 1. Compounds whose pieces changed since they were merged. Only a full
// scan of an object (or a body added or removed) can change a piece's entry,
// settings or shapes; a step with none leaves them as merged, and checking
// every piece of every compound each frame was most of what a held compound
// cost. True if one was dissolved; `membership` is set then.
bool dissolveChangedCompounds( Box3DSharedState& st, bool& membership )
{
	bool dissolved = false;
	const bool piecesMayDiffer = st.fullScans > 0 || st.bodyVersion != st.groupsBodyVersion || st.groupsRecheck;
	for ( size_t i = 0; piecesMayDiffer && i < st.compounds.size(); )
	{
		Box3DCompound& c = *st.compounds[i];
		if ( resolveMembers( st, c ) )
		{
			dissolve( st, c );
			st.compounds.erase( st.compounds.begin() + static_cast<std::ptrdiff_t>( i ) );
			dissolved = true;
			membership = true;
		}
		else
		{
			++i;
		}
	}
	return dissolved;
}

// 2. The groups again, only when the glue graph or the bodies changed. When
// only bonds broke (the lists were taken apart in place), only the components
// those bonds were in are worked out again. True when the compounds and groups
// are settled without working them out. Bonds put in in place (glueGrown) can
// join components, which the shortcuts below, made for breaks, do not see: the
// touched components are worked out again (planPartialGroups).
bool settledWithoutRegrouping( Box3DSharedState& st, bool dissolved )
{
	const bool settled = !dissolved && !st.groupsRecheck && st.bodyVersion == st.groupsBodyVersion && !st.glueGrown;
	if ( settled && st.glueSignature == st.groupsSignature )
	{
		st.glueTouched.clear();
		return true;
	}
	// Only bonds broke (their two nodes are in glueTouched, a pair each), and
	// each broke inside one compound whose pieces are still joined some other
	// way: the components are as they were, so the compounds and the groups need
	// no work. (A bond that cuts a group in two, or one between pieces that are
	// not in a compound, takes the full way below.)
	if ( settled && st.tiedKnown && !st.glueTouched.empty() && st.glueTouched.size() % 2 == 0 )
	{
		bool unchanged = true;
		for ( size_t k = 0; unchanged && k + 1 < st.glueTouched.size(); k += 2 )
		{
			const int a = st.glueTouched[k], b = st.glueTouched[k + 1];
			const auto ca = st.compoundOf.find( st.glueNodes[static_cast<size_t>( a )].body );
			const auto cb = st.compoundOf.find( st.glueNodes[static_cast<size_t>( b )].body );
			unchanged = ca != st.compoundOf.end() && cb != st.compoundOf.end() &&
						ca->second.first == cb->second.first && stillJoined( st, a, b );
		}
		if ( unchanged )
		{
			st.groupsSignature = st.glueSignature;
			st.glueTouched.clear();
			noteGlueSetsCurrent( st ); // the components are as they were
			return true;
		}
	}
	// Bonds that cut pieces off a compound: those pieces leave it, with the work
	// in proportion to them. Whatever that cannot do stays in glueTouched.
	if ( settled && st.tiedKnown && !st.glueTouched.empty() )
	{
		splitOffSmallPieces( st );
		if ( st.glueTouched.empty() && !st.groupsRecheck )
		{
			st.groupsSignature = st.glueSignature;
			noteGlueSetsCurrent( st ); // the pieces that left have sets of their own
			return true;
		}
	}
	return false;
}

// The pieces of the components the touched nodes are in.
void planPartialGroups( Box3DSharedState& st, GroupPlan& plan )
{
	plan.reach = reachFrom( st, st.glueTouched );
	plan.groups.resize( plan.reach.nodes.size() );
	plan.holders.assign( plan.reach.nodes.size(), {} );
	plan.ok.assign( plan.reach.nodes.size(), 1 );
	for ( size_t g = 0; g < plan.reach.nodes.size(); ++g )
		for ( const int n : plan.reach.nodes[g] )
		{
			if ( Box3DBodyMirror* e = compoundPiece( st, n ) )
				plan.groups[g].push_back( e );
			else if ( Box3DBodyMirror* h = holderPiece( st, n ) )
				addHolder( plan, g, h );
			else
				plan.ok[g] = 0;
		}
}

// The pieces of every component of the glue graph.
void planAllGroups( Box3DSharedState& st, GroupPlan& plan )
{
	b3dop::Box3DWorld& w = st.world;
	const std::vector<b3dop::GlueBond> list = glueBondList( st, false, false );
	plan.comp = b3dop::glueComponents( st.glueNodes.size(), list );

	std::unordered_map<BodyHandle, Box3DBodyMirror*> byHandle;
	for ( auto& kv : st.objectSync )
		for ( Box3DBodyMirror* e : kv.second.bodies )
			if ( e && e->handle && !e->wholeObject )
				byHandle[e->handle] = e;

	// Another joint on a piece moves onto its compound (carryCompoundJoints), but one that cannot (carriable) would go
	// dormant with the piece's body, and one that stops its bodies colliding (filtersBodies) would do so for the whole
	// compound unless both are in the group.
	const auto groupOf = [&]( BodyHandle h ) {
		const auto n = st.glueNodeOf.find( h );
		return n == st.glueNodeOf.end() ? -1 : plan.comp.of[static_cast<size_t>( n->second )];
	};
	st.tiedBodies.clear();
	{
		const std::unordered_set<const Box3DJointEntry*> bondSet( st.glueBonds.begin(), st.glueBonds.end() );
		st.joints.forEach( [&]( const Box3DJointEntry& j ) {
			if ( bondSet.count( &j ) || !w.isJointValid( j.handle ) )
				return;
			if ( carriable( j ) && !( filtersBodies( j ) && groupOf( j.bodyA ) != groupOf( j.bodyB ) ) )
				return;
			if ( j.bodyA )
				st.tiedBodies.insert( j.bodyA );
			if ( j.bodyB )
				st.tiedBodies.insert( j.bodyB );
		} );
	}
	st.tiedKnown = true;

	const size_t groupCount = static_cast<size_t>( plan.comp.count );
	plan.groups.resize( groupCount );
	plan.holders.assign( groupCount, {} );
	plan.ok.assign( groupCount, 1 );
	for ( size_t i = 0; i < st.glueNodes.size(); ++i )
	{
		const size_t g = static_cast<size_t>( plan.comp.of[i] );
		const BodyHandle h = st.glueNodes[i].body;
		const auto it = byHandle.find( h );
		if ( it != byHandle.end() && eligible( *it->second ) && !st.tiedBodies.count( h ) )
			plan.groups[g].push_back( it->second );
		else if ( it != byHandle.end() && holds( *it->second ) )
			addHolder( plan, g, it->second ); // its other joints stay on its own body
		else
			plan.ok[g] = 0;
	}
}

// A compound still the group it was made from stays. One that lost pieces
// (a bond broke) keeps its body for the largest group of pieces left and
// lets the others go; the rest are dissolved. Pieces that leave may join a
// new compound afterwards. Only `affected` ones are looked at when partial.
void keepShrinkOrDissolve( Box3DSharedState& st, GroupPlan& plan,
						   const std::unordered_set<const Box3DCompound*>& affected, bool& membership )
{
	for ( size_t i = 0; i < st.compounds.size(); )
	{
		Box3DCompound& c = *st.compounds[i];
		if ( plan.partial && !affected.count( &c ) )
		{
			++i;
			continue;
		}
		std::vector<int> cid( c.members.size(), -1 ); // component of each piece
		std::unordered_map<int, size_t> count;		  // pieces per component here
		for ( size_t k = 0; k < c.members.size(); ++k )
		{
			const auto n = st.glueNodeOf.find( c.members[k].body );
			if ( n == st.glueNodeOf.end() )
				continue; // no bonds left
			cid[k] = plan.componentOf( n->second );
			if ( cid[k] >= 0 )
				++count[cid[k]];
		}
		size_t best = 0;
		const int stay = largestComponent( count, best );
		const std::vector<Box3DBodyMirror*>* holders = stay >= 0 ? &plan.holders[static_cast<size_t>( stay )] : nullptr;
		const BodyHandle holder = holders && !holders->empty() ? holders->front()->handle : 0;
		// A single piece is a compound only when held.
		const size_t fewest = c.holder ? 1 : 2;
		const bool usable = stay >= 0 && plan.ok[static_cast<size_t>( stay )] &&
							plan.groups[static_cast<size_t>( stay )].size() == best && best >= fewest &&
							best * 2 >= c.members.size() && c.holder == holder;
		if ( usable && best == c.members.size() )
		{
			setHolding( c, *holders ); // one may have joined
			plan.covered[static_cast<size_t>( stay )] = 1;
			++i;
		}
		else if ( usable && shrink( st, c, cid, stay ) )
		{
			setHolding( c, *holders );
			plan.covered[static_cast<size_t>( stay )] = 1;
			membership = true;
			++i;
		}
		else
		{
			dissolve( st, c );
			st.compounds.erase( st.compounds.begin() + static_cast<std::ptrdiff_t>( i ) );
			membership = true;
		}
	}
}

// 3. New compounds from the groups no compound covers.
void mergeNewGroups( Box3DSharedState& st, GroupPlan& plan, bool& membership )
{
	std::vector<size_t> fresh;
	size_t pieces = 0;
	for ( size_t g = 0; g < plan.groups.size(); ++g )
	{
		if ( plan.covered[g] || !plan.ok[g] || plan.groups[g].size() < ( plan.holders[g].empty() ? 2u : 1u ) )
			continue;
		std::sort( plan.groups[g].begin(), plan.groups[g].end(),
				   []( const Box3DBodyMirror* a, const Box3DBodyMirror* b ) { return keyOf( *a ) < keyOf( *b ); } );
		fresh.push_back( g );
		pieces += plan.groups[g].size();
	}
	// Much of the world merges (a first frame, a rebuild): the copied shapes'
	// broad-phase proxies are put in the tree together. All the bodies are built
	// before any piece is parked, since removing a proxy would end that early.
	const bool bulk = pieces >= kMinBulkMerge && pieces >= st.mirror.size() / 4;
	if ( bulk )
		st.world.beginBulkCreate();
	std::vector<std::unique_ptr<Box3DCompound>> made;
	made.reserve( fresh.size() );
	for ( const size_t g : fresh )
	{
		Box3DBodyMirror* holder = plan.holders[g].empty() ? nullptr : plan.holders[g].front();
		if ( std::unique_ptr<Box3DCompound> c = buildCompound( st, plan.groups[g], holder ) )
		{
			setHolding( *c, plan.holders[g] );
			made.push_back( std::move( c ) );
		}
	}
	if ( bulk )
		st.world.endBulkCreate();
	membership = membership || !made.empty();
	for ( std::unique_ptr<Box3DCompound>& c : made )
		parkPieces( st, std::move( c ) );
}

// Held compounds follow their holder: a kinematic one to the target its animated piece was given this step, a
// static one wherever its piece was put.
void driveHeldCompounds( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	for ( const std::unique_ptr<Box3DCompound>& c : st.compounds )
	{
		if ( !c->holder )
			continue;
		const Box3DBodyMirror* h = st.mirror.find( c->holderKey );
		if ( !h || h->handle != c->holder )
			continue;
		if ( c->holderType == b3dop::BodySettings::Type::Kinematic )
		{
			// A holder with fixed rotation does not turn with its point: no more does what is glued to it.
			Pose held;
			const bool fixed = w.fixedRotationByHandle( c->holder ) && bodyPose( w, c->holder, held );
			w.setTargetTransformByHandle( c->body, h->pos, fixed ? held.q : h->rot, st.stepDt );
			continue;
		}
		Pose at, to;
		if ( !bodyPose( w, c->body, at ) || !bodyPose( w, c->holder, to ) )
			continue;
		bool moved = b3dop::quatsDiffer( at.q, to.q, 1e-5 );
		for ( int i = 0; i < 3; ++i )
			moved = moved || std::fabs( at.p[i] - to.p[i] ) > 1e-5;
		if ( !moved )
			continue;
		w.setTransformByHandle( c->body, to.p, to.q );
		c->writePieces = true;
	}
}

void groupCompounds( Box3DSharedState& st, const SIM_Solver* solver )
{
	if ( !st.glueCompounds )
	{
		if ( !st.compounds.empty() )
		{
			dissolveAll( st );
			markCompoundBonds( st );
		}
		st.groupsRecheck = true; // so the touched nodes are not needed
		st.glueSets.known = false;
		st.glueTouched.clear();
		st.glueGrown = false;
		return;
	}

	// A scanned object's bodies may have new settings: a set kept as blocked may
	// not be any more, so the sets wait for the next full regrouping.
	if ( st.fullScans > 0 )
		st.glueSets.known = false;
	bool membership = false; // a compound was dissolved or made
	const bool dissolved = dissolveChangedCompounds( st, membership );
	// Bonds only added: their sets join, and only the joins that can make a
	// compound are worked out (the partial way, from their nodes).
	if ( !dissolved && onlyBondsAdded( st ) )
	{
		std::vector<int> seeds;
		{
			UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Planning Groups" );
			joinAddedBonds( st, seeds, membership );
		}
		st.glueTouched = std::move( seeds );
		st.glueGrown = false;
		if ( st.glueTouched.empty() )
		{
			st.groupsSignature = st.glueSignature;
			return;
		}
	}
	else if ( settledWithoutRegrouping( st, dissolved ) )
	{
		return;
	}

	GroupPlan plan;
	plan.partial = !dissolved && !st.groupsRecheck && st.bodyVersion == st.groupsBodyVersion &&
				   !st.glueTouched.empty() && st.tiedKnown;
	st.groupsSignature = st.glueSignature;
	st.groupsBodyVersion = st.bodyVersion;
	st.groupsRecheck = false;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Planning Groups" );
		if ( plan.partial )
			planPartialGroups( st, plan );
		else
			planAllGroups( st, plan );
		plan.covered.assign( plan.groups.size(), 0 );
	}

	UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Merging Groups" );
	// The compounds that can have changed: those with a piece in a component
	// worked out again.
	std::unordered_set<const Box3DCompound*> affected;
	std::vector<int> affectedNodes;
	if ( plan.partial )
		for ( const std::vector<int>& nodes : plan.reach.nodes )
			for ( const int n : nodes )
			{
				affectedNodes.push_back( n );
				const auto it = st.compoundOf.find( st.glueNodes[static_cast<size_t>( n )].body );
				if ( it != st.compoundOf.end() )
					affected.insert( it->second.first );
			}

	keepShrinkOrDissolve( st, plan, affected, membership );
	mergeNewGroups( st, plan, membership );
	st.glueTouched.clear();
	st.glueGrown = false;
	if ( membership )
		markCompoundBonds( st, plan.partial ? &affectedNodes : nullptr );

	// The sets as worked out: the components walked, or all of them.
	std::vector<char> blocked( plan.ok.size() );
	for ( size_t g = 0; g < plan.ok.size(); ++g )
		blocked[g] = !plan.ok[g];
	if ( plan.partial )
	{
		for ( size_t g = 0; g < plan.reach.nodes.size(); ++g )
			setGlueSet( st, plan.reach.nodes[g], blocked[g] != 0 );
		noteGlueSetsCurrent( st );
	}
	else
	{
		resetGlueSets( st, plan.comp.of, plan.comp.count, blocked );
	}
}

} // namespace

void syncCompounds( Box3DSharedState& st, const SIM_Solver* solver )
{
	groupCompounds( st, solver );
	// A joint that cannot be carried, made on a piece already parked: its group is worked out again, without it.
	if ( carryCompoundJoints( st ) )
	{
		st.groupsRecheck = true;
		groupCompounds( st, solver );
		carryCompoundJoints( st );
	}
	driveHeldCompounds( st );
}

void restartHeldCompounds( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	for ( const std::unique_ptr<Box3DCompound>& c : st.compounds )
	{
		Pose at;
		if ( c->holder && c->holderType == b3dop::BodySettings::Type::Kinematic && bodyPose( w, c->holder, at ) )
			w.setTransformByHandle( c->body, at.p, at.q );
	}
	driveHeldCompounds( st );
}
