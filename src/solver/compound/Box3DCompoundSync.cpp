// Box3DCompoundSync.cpp
//
// Glued groups as compound bodies: see Box3DCompoundSync.h. The maths is in
// core/Box3DCompound.h; this file keeps the groups in step with the bodies:
// merging, dissolving and shrinking compounds, and `syncCompounds`.
#include "solver/compound/Box3DCompoundSync.h"

#include "core/Box3DCompound.h"
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "core/Box3DShapes.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/Box3DState.h"
#include "solver/compound/Box3DCompoundInternal.h"
#include "solver/joints/Box3DJointSync.h"

#include <UT/UT_PerfMonAutoEvent.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace compoundsync;

bool glueSameGroup( const Box3DSharedState& st, b3dop::BodyHandle body, int group )
{
	const int n = glueNodeIndex( st, body );
	if ( n >= 0 )
		return static_cast<size_t>( n ) < st.glue.group.size() && st.glue.group[static_cast<size_t>( n )] == group;
	const auto g = st.compound.glueGroup.find( body );
	return g != st.compound.glueGroup.end() && g->second == group;
}

bool glueIgnoresContact( const Box3DSharedState& st, b3dop::BodyHandle other, int group )
{
	if ( glueSameGroup( st, other, group ) )
		return true;
	if ( st.world.type( other ) != b3dop::BodySettings::Type::Kinematic )
		return false;
	// A kinematic body at rest (the Solver SOP's collision pieces) is a ground
	// like any other: a landing on it is a hit. Only one that is moving is not.
	b3dop::BodyState state;
	if ( !st.world.bodyState( other, state ) )
		return false;
	const float speed2 = state.lin[0] * state.lin[0] + state.lin[1] * state.lin[1] + state.lin[2] * state.lin[2] +
						 state.ang[0] * state.ang[0] + state.ang[1] * state.ang[1] + state.ang[2] * state.ang[2];
	return speed2 > kMovingKinematicSpeed2;
}

int compoundGlueGroup( const Box3DSharedState& st, const Box3DCompound& c )
{
	for ( const Box3DCompoundMember& m : c.members )
	{
		const int n = glueNodeIndex( st, m.body );
		if ( n >= 0 && static_cast<size_t>( n ) < st.glue.group.size() )
			return st.glue.group[static_cast<size_t>( n )];
	}
	return -1;
}

namespace compoundsync
{

bool bodyPose( const b3dop::Box3DWorld& w, BodyHandle h, Pose& out )
{
	return w.getTransform( h, out.p, out.q );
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

bool bodyMotion( const b3dop::Box3DWorld& w, BodyHandle h, b3dop::MergedBody& mb, bool& awake )
{
	b3dop::BodyState s;
	if ( !w.bodyState( h, s ) )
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

// A piece the compound can carry: a plain dynamic body.
bool eligible( const Box3DBodyMirror& e )
{
	const b3dop::BodyProps& p = e.props;
	return e.handle && !e.wholeObject() && e.dynamic() && !e.animated() && !e.shapes.missing &&
		   !e.shapes.staticOnly() && p.enabled;
}

bool holds( const Box3DBodyMirror& e )
{
	using Type = b3dop::BodySettings::Type;
	return e.handle && !e.wholeObject() && !e.agentTransform() && e.props.enabled &&
		   ( e.type == Type::Static || ( e.type == Type::Kinematic && e.animated() ) );
}

uint64_t keyOf( const Box3DBodyMirror& e )
{
	return b3dop::makeBodyKey( e.objectId, e.pointId );
}

} // namespace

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
		const auto it = sp->compound.placeOf.find( h );
		if ( it == sp->compound.placeOf.end() )
			return;
		const Box3DCompound& c = *it->second.compound;
		Pose cp;
		if ( !bodyPose( sp->world, c.body, cp ) )
			return;
		const Pose pp = placed( cp, c.members[static_cast<size_t>( it->second.member )] );
		sp->world.setTransform( h, pp.p, pp.q );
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
		w.setEnabled( m.body, true );
	if ( e.glued.state == Box3DGluedPiece::State::Edited )
	{
		w.setVelocity( m.body, e.lin, e.ang );
	}
	else if ( cp )
	{
		const Pose pp = placed( *cp, m );
		w.setTransform( m.body, pp.p, pp.q );
		if ( awake )
		{
			float lin[3], ang[3];
			double com[3];
			centreOf( pp, m, com );
			b3dop::pieceVelocity( motion, com, lin, ang );
			w.setVelocity( m.body, lin, ang );
		}
		else
		{
			w.sleep( m.body );
		}
	}
	e.glued.state = Box3DGluedPiece::State::Free;
}

// The component with the most pieces (the lowest number on a tie), -1 if there
// are none; `best` is its piece count.
int largestComponent( const std::unordered_map<int, size_t>& count, size_t& best )
{
	int stay = -1;
	best = 0;
	for ( const auto& [group, members] : count )
		if ( members > best || ( members == best && group < stay ) )
		{
			stay = group;
			best = members;
		}
	return stay;
}

// The compound's mass and inertia from its members' own, which hold their inertia scale or custom or bounding box
// inertia: kept on it (memberMass) and set on its body with its extents, but a held one, which has no mass of its
// own. False if the body was not given them (held, or a member has no mass).
bool applyMemberMass( b3dop::Box3DWorld& w, Box3DCompound& c )
{
	// In the compound body's space, at rest: only the mass properties are read.
	c.memberMass = mergeInBlocks( c.members.size(), [&c]( size_t i ) {
		const Box3DCompoundMember& m = c.members[i];
		b3dop::RigidPiece pc;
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
		return pc;
	} );
	const b3dop::MergedBody& mb = c.memberMass;
	if ( c.holder || !mb.ok )
		return false;
	float com[3], diag[3], off[3];
	for ( int k = 0; k < 3; ++k )
	{
		com[k] = static_cast<float>( mb.com[k] );
		diag[k] = static_cast<float>( mb.inertia[4 * k] );
	}
	off[0] = static_cast<float>( mb.inertia[1] ); // xy
	off[1] = static_cast<float>( mb.inertia[2] ); // xz
	off[2] = static_cast<float>( mb.inertia[5] ); // yz
	w.setMassData( c.body, mb.mass, com, diag, off );
	return true;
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
		w.setMaterial( c.body, p.friction, p.restitution );
	if ( p.linearDamping != o.linearDamping || p.angularDamping != o.angularDamping )
		w.setDamping( c.body, p.linearDamping, p.angularDamping );
	if ( p.gravityScale != o.gravityScale )
		w.setGravityScale( c.body, p.gravityScale );
	if ( p.ccdThreshold != o.ccdThreshold )
		w.setCcdThreshold( c.body, p.ccdThreshold );
	if ( p.sleepThreshold != o.sleepThreshold )
		w.setSleepThreshold( c.body, p.sleepThreshold );
	if ( p.fastRotation != o.fastRotation )
		w.setFastRotation( c.body, p.fastRotation );
	if ( p.fixedRotation != o.fixedRotation )
		w.setFixedRotation( c.body, p.fixedRotation );
	if ( p.fastObject != o.fastObject )
		w.setBullet( c.body, p.fastObject );
	if ( p.contactRecycling != o.contactRecycling )
		w.setContactRecycling( c.body, p.contactRecycling );
	if ( p.enableSleep != o.enableSleep )
		w.setSleepEnabled( c.body, p.enableSleep );
	c.bodyProps = p;
}

} // namespace

namespace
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
	++st.compound.version;
	for ( Box3DCompoundMember& m : c.members )
	{
		st.compound.placeOf.erase( m.body );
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
	for ( const auto& [key, handle] : c.holding )
	{
		const Box3DBodyMirror* h = st.mirror.find( key );
		changed = changed || !h || h->handle != handle || !st.isLive( *h ) || !holds( *h ) || h->type != c.holderType;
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
		if ( e->glued.state == Box3DGluedPiece::State::Edited || !eligible( *e ) || e->shapes.sig != m.shapeSig ||
			 !( e->props == m.props ) )
			changed = true;
	}
	return changed;
}

// Which Glue bonds join two pieces of one compound.
void markCompoundBonds( Box3DSharedState& st )
{
	// Each glue node's compound (indexGlueNodes has the members' nodes).
	std::vector<const Box3DCompound*> of( st.glue.nodes.size(), nullptr );
	for ( const auto& c : st.compound.list )
		for ( const Box3DCompoundMember& m : c->members )
			if ( m.glueNode >= 0 )
				of[static_cast<size_t>( m.glueNode )] = c.get();
	// A bond to what holds a compound is inside it too: it reads nothing.
	const auto held = [&st]( const Box3DCompound* in, b3dop::BodyHandle other ) {
		return in && in->holder && other && st.world.type( other ) != b3dop::BodySettings::Type::Dynamic;
	};
	for ( size_t i = 0; i < st.glue.bonds.size(); ++i )
	{
		Box3DJointEntry* e = st.glue.bonds[i];
		const Box3DCompound* a = of[static_cast<size_t>( st.glue.bondNodes[i].first )];
		const Box3DCompound* b = of[static_cast<size_t>( st.glue.bondNodes[i].second )];
		e->inCompound = ( a && a == b ) || held( a, e->bodyB ) || held( b, e->bodyA );
	}
}

void dissolveAll( Box3DSharedState& st )
{
	for ( auto& c : st.compound.list )
	{
		resolveMembers( st, *c );
		dissolve( st, *c );
	}
	st.compound.list.clear();
	st.compound.placeOf.clear();
	++st.compound.version;
}

} // namespace

namespace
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

	++st.compound.version;
	std::vector<std::pair<int, int>> doomed;
	size_t kept = 0;
	int first = 0;
	for ( size_t k = 0; k < c.members.size(); ++k )
	{
		Box3DCompoundMember& m = c.members[k];
		if ( cid[k] != mainId )
		{
			doomed.emplace_back( m.shapeFirst, m.shapeCount );
			st.compound.placeOf.erase( m.body );
			releasePiece( w, m, &cp, awake, was );
			continue;
		}
		m.shapeFirst = first;
		first += m.shapeCount;
		if ( kept != k ) // the members move up over the ones that left
		{
			st.compound.placeOf[m.body] = { &c, static_cast<int>( kept ) };
			c.members[kept] = m;
		}
		++kept;
	}
	c.members.resize( kept );
	w.destroyShapeRanges( c.body, doomed );
	c.shapeMembers.clear();
	c.shapeMembersCount = -1;
	if ( !applyMemberMass( w, c ) )
		w.applyMassFromShapes( c.body );
	updateBodyProps( w, c );

	// The pieces that stay move as a rigid body with the old motion: its
	// centre of mass moved, so its velocity is v + w x (new centre - old centre).
	b3dop::BodyState now;
	if ( !c.holder && awake && w.bodyState( c.body, now ) )
	{
		float lin[3], ang[3];
		b3dop::pieceVelocity( was, now.com, lin, ang );
		w.setVelocity( c.body, lin, ang );
	}
	return true;
}

// Merging a group: how many pieces are worth reading on several threads, and how
// many a thread takes at a time.
constexpr size_t kMinParallelMerge = 64;
constexpr size_t kMergeGrain = 16;

// Pieces merged at once before their shapes are added in bulk.
constexpr size_t kMinBulkMerge = 1024;

// What buildCompound works out about a piece before any shape is made.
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
	if ( !bodyPose( w, e.handle, mp ) || !w.getMassData( e.handle, mass, centre, inertia, off ) )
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
	w.bakeShapes( e.handle, m.lp, m.lq, baked );
	std::copy( centre, centre + 3, m.centre );
	std::copy( inertia, inertia + 3, m.inertia );
	std::copy( off, off + 3, m.inertiaOff );
	m.mass = mass;
	m.props = e.props;
	m.shapeSig = e.shapes.sig;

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
	w.getVelocity( e.handle, pc.lin, pc.ang );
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
		bs.startAwake = bs.startAwake || e->awake || w.isAwake( e->handle );
		weighted.emplace_back( &e->props, w.mass( e->handle ) );
	}
	bs.props = b3dop::mergedBodyProps( weighted );
	bs.props.fixedRotation = bs.props.fixedRotation && !holder;
	const BodyHandle body = w.createBody( bs, lead.p, lead.q );
	if ( !body )
		return nullptr;

	auto c = std::make_unique<Box3DCompound>();
	c->body = body;
	c->serial = ++st.compound.serial;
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
		const int n = ready[i].ok ? w.copyShapes( m.body, body, m.lp, m.lq, &ready[i].baked ) : 0;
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
	w.setMaterial( body, bs.props.friction, bs.props.restitution );
	// The body's extents come with it: a kinematic compound without them looks still while it turns, and sleeps.
	if ( !applyMemberMass( w, *c ) )
		w.applyMassFromShapes( body );
	if ( holder )
		return c; // no mass or velocity of its own
	const b3dop::MergedBody mb = b3dop::mergePieces( pieces );
	if ( !bs.startAwake )
		w.sleep( body );
	else if ( mb.ok )
		w.setVelocity( body, mb.lin, mb.ang );
	return c;
}

// The compound takes the place of its pieces, which are parked (disabled).
void parkPieces( Box3DSharedState& st, std::unique_ptr<Box3DCompound> c )
{
	b3dop::Box3DWorld& w = st.world;
	Box3DCompound* raw = c.get();
	installPoseRefresher( st );
	++st.compound.version;
	for ( size_t i = 0; i < raw->members.size(); ++i )
	{
		Box3DCompoundMember& m = raw->members[i];
		w.setEnabled( m.body, false );
		// Parked where it is: from now on it is brought up to date only when read.
		w.setLazyPose( m.body, true );
		m.entry->glued.state = Box3DGluedPiece::State::Parked;
		if ( st.options.compoundIds && !m.entry->glued.idListed )
		{
			m.entry->glued.idListed = true;
			st.compound.idKeys.push_back( m.key );
		}
		st.compound.placeOf[m.body] = { raw, static_cast<int>( i ) };
	}
	st.compound.list.push_back( std::move( c ) );
}

} // namespace

void queueCompoundIds( Box3DSharedState& st )
{
	if ( !st.options.compoundIds || ( st.compound.list.empty() && st.compound.idKeys.empty() ) )
		return;
	const auto queue = [&st]( Box3DBodyMirror& entry, int id ) {
		Box3DPointWrite w;
		w.entry = &entry;
		w.objectId = entry.objectId;
		w.flags = Box3DPointWrite::kCompound;
		w.compoundId = id;
		st.pointWrites.push_back( w );
		entry.glued.idShown = id;
	};
	for ( const std::unique_ptr<Box3DCompound>& c : st.compound.list )
	{
		int64_t lowest = std::numeric_limits<int64_t>::max();
		for ( const Box3DCompoundMember& m : c->members )
			if ( m.entry )
				lowest = std::min( lowest, m.entry->pointId );
		const int id = static_cast<int>( lowest );
		for ( const Box3DCompoundMember& m : c->members )
		{
			if ( !m.entry || m.entry->glued.idShown == id )
				continue;
			if ( !m.entry->glued.idListed )
			{
				m.entry->glued.idListed = true;
				st.compound.idKeys.push_back( m.key );
			}
			queue( *m.entry, id );
		}
	}
	// Pieces that left their compound show -1 again.
	size_t kept = 0;
	for ( const uint64_t key : st.compound.idKeys )
	{
		Box3DBodyMirror* entry = st.mirror.find( key );
		if ( !entry )
			continue;
		if ( entry->inCompound() )
		{
			st.compound.idKeys[kept++] = key;
			continue;
		}
		if ( entry->glued.idShown != -1 )
			queue( *entry, -1 );
		entry->glued.idListed = false;
	}
	st.compound.idKeys.resize( kept );
}

namespace
{

// The glue groups of pieces and what became of them (syncCompounds).
struct GroupPlan
{
	b3dop::GlueComponents comp; // each glue node's group
	std::vector<std::vector<Box3DBodyMirror*>> groups;
	// Each group's static and animated pieces, the one its compound follows first.
	std::vector<std::vector<Box3DBodyMirror*>> holders;
	std::vector<char> ok, covered;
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

// 1. Compounds whose pieces changed since they were merged: only a full scan
// of an object, a body added or removed or a retype can do that, and checking
// every piece of every compound each frame was most of what a held compound
// cost. True if one was dissolved.
bool dissolveChangedCompounds( Box3DSharedState& st )
{
	bool dissolved = false;
	for ( size_t i = 0; i < st.compound.list.size(); )
	{
		Box3DCompound& c = *st.compound.list[i];
		if ( resolveMembers( st, c ) )
		{
			dissolve( st, c );
			st.compound.list.erase( st.compound.list.begin() + static_cast<std::ptrdiff_t>( i ) );
			dissolved = true;
		}
		else
		{
			++i;
		}
	}
	return dissolved;
}

// 2. The pieces of every component of the glue graph.
void planGroups( Box3DSharedState& st, GroupPlan& plan )
{
	b3dop::Box3DWorld& w = st.world;
	plan.comp = b3dop::glueComponents( st.glue.nodes.size(), glueBondList( st, false, false ) );

	// Another joint on a piece moves onto its compound (carryCompoundJoints), but one that cannot (carriable) would go
	// dormant with the piece's body, and one that stops its bodies colliding (filtersBodies) would do so for the whole
	// compound unless both are in the group.
	const auto groupOf = [&]( BodyHandle h ) {
		const int n = glueNodeIndex( st, h );
		return n < 0 ? -1 : plan.comp.of[static_cast<size_t>( n )];
	};
	std::unordered_set<BodyHandle> tied;
	st.joints.table.forEach( [&]( const Box3DJointEntry& j ) {
		if ( twoBodyBond( j ) || !w.isJointValid( j.handle ) )
			return;
		if ( carriable( j ) && !( filtersBodies( j ) && groupOf( j.bodyA ) != groupOf( j.bodyB ) ) )
			return;
		if ( j.bodyA )
			tied.insert( j.bodyA );
		if ( j.bodyB )
			tied.insert( j.bodyB );
	} );

	const size_t groupCount = static_cast<size_t>( plan.comp.count );
	plan.groups.resize( groupCount );
	plan.holders.assign( groupCount, {} );
	plan.ok.assign( groupCount, 1 );
	plan.covered.assign( groupCount, 0 );
	for ( size_t i = 0; i < st.glue.nodes.size(); ++i )
	{
		const size_t g = static_cast<size_t>( plan.comp.of[i] );
		const BodyHandle h = st.glue.nodes[i].body;
		Box3DBodyMirror* e = static_cast<Box3DBodyMirror*>( w.bodyUserData( h ) );
		const bool live = e && e->handle == h && st.isLive( *e );
		if ( live && eligible( *e ) && !tied.count( h ) )
			plan.groups[g].push_back( e );
		else if ( live && holds( *e ) )
			addHolder( plan, g, e ); // its other joints stay on its own body
		else
			plan.ok[g] = 0;
	}
}

// A compound still the group it was made from stays. One that lost pieces
// (a bond broke) keeps its body for the largest group of pieces left and
// lets the others go; the rest are dissolved. Pieces that leave may join a
// new compound afterwards.
void keepShrinkOrDissolve( Box3DSharedState& st, GroupPlan& plan )
{
	for ( size_t i = 0; i < st.compound.list.size(); )
	{
		Box3DCompound& c = *st.compound.list[i];
		std::vector<int> cid( c.members.size(), -1 ); // component of each piece
		std::unordered_map<int, size_t> count;		  // pieces per component here
		int runId = -1;								  // neighbours are mostly of one component
		size_t* run = nullptr;
		for ( size_t k = 0; k < c.members.size(); ++k )
		{
			const int n = glueNodeIndex( st, c.members[k].body );
			if ( n < 0 )
				continue; // no bonds left
			cid[k] = plan.comp.of[static_cast<size_t>( n )];
			if ( cid[k] != runId )
			{
				runId = cid[k];
				run = &count[runId];
			}
			++*run;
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
		if ( usable && ( best == c.members.size() || shrink( st, c, cid, stay ) ) )
		{
			setHolding( c, *holders ); // one may have joined
			plan.covered[static_cast<size_t>( stay )] = 1;
			++i;
		}
		else
		{
			dissolve( st, c );
			st.compound.list.erase( st.compound.list.begin() + static_cast<std::ptrdiff_t>( i ) );
		}
	}
}

// 3. New compounds from the groups no compound covers.
void mergeNewGroups( Box3DSharedState& st, GroupPlan& plan )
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
	for ( std::unique_ptr<Box3DCompound>& c : made )
		parkPieces( st, std::move( c ) );
}

// Held compounds follow their holder: a kinematic one to the target its animated piece was given this step, a
// static one wherever its piece was put.
void driveHeldCompounds( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	for ( const std::unique_ptr<Box3DCompound>& c : st.compound.list )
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
			const bool fixed = w.fixedRotation( c->holder ) && bodyPose( w, c->holder, held );
			w.setTargetTransform( c->body, h->pos, fixed ? held.q : h->rot, st.options.stepDt );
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
		w.setTransform( c->body, to.p, to.q );
		c->writePieces = true;
	}
}

// The compounds again, if the glue graph, the bodies or the switch changed since they were made.
void groupCompounds( Box3DSharedState& st, const SIM_Solver* solver )
{
	bool changed = st.compound.groupedVersion != st.glue.topologyVersion ||
				   st.compound.groupedBodyVersion != st.bodyVersion ||
				   st.compound.groupedAsCompounds != st.options.glueCompounds;
	// A piece's entry, settings or shapes change only with a full scan, a body added or removed, or a retype.
	const bool piecesMayDiffer =
		st.fullScans > 0 || st.compound.groupsRecheck || st.compound.groupedBodyVersion != st.bodyVersion;
	st.compound.groupsRecheck = false;
	if ( st.options.glueCompounds && piecesMayDiffer )
		changed = dissolveChangedCompounds( st ) || changed;
	if ( !changed )
		return;
	st.compound.groupedVersion = st.glue.topologyVersion;
	st.compound.groupedBodyVersion = st.bodyVersion;
	st.compound.groupedAsCompounds = st.options.glueCompounds;
	if ( st.options.glueCompounds )
	{
		GroupPlan plan;
		{
			UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Planning Groups" );
			planGroups( st, plan );
		}
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Merging Groups" );
		keepShrinkOrDissolve( st, plan );
		mergeNewGroups( st, plan );
		indexGlueNodes( st );
		markCompoundBonds( st );
		return;
	}
	const bool had = !st.compound.list.empty();
	if ( had )
		dissolveAll( st );
	indexGlueNodes( st );
	if ( had )
		markCompoundBonds( st );
}

} // namespace

void syncCompounds( Box3DSharedState& st, const SIM_Solver* solver )
{
	groupCompounds( st, solver );
	// A joint that cannot be carried, made on a piece already parked: its group is worked out again, without it.
	if ( carryCompoundJoints( st ) )
	{
		++st.glue.topologyVersion;
		groupCompounds( st, solver );
		carryCompoundJoints( st );
	}
	driveHeldCompounds( st );
}

void restartHeldCompounds( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	for ( const std::unique_ptr<Box3DCompound>& c : st.compound.list )
	{
		Pose at;
		if ( c->holder && c->holderType == b3dop::BodySettings::Type::Kinematic && bodyPose( w, c->holder, at ) )
			w.setTransform( c->body, at.p, at.q );
	}
	driveHeldCompounds( st );
}
