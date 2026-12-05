// Box3DSticky.cpp
//
// Sticky collisions, as RBD Bullet Solver has them: a piece whose point has `minstickycollisionimpulse` of 0 or more
// sticks to what it hits when a contact point pushes with at least that impulse. The solver finds those contact points
// after every Box3D step and decides which make lines (collectSticky); one found before the frame's last step is
// welded at once, so the pieces hold through the frame's later steps. When the frame is over each becomes a Glue line
// in a constraint network (writeSticky) with the contact's `collision_*` readings and, for a welded one, the weld's
// frames as its anchors' `current_*`. The next step's joint sync makes the joint from the line like any other, exactly
// where the weld held, and the weld is dropped (dropStickyWelds): a scrubbed or reloaded scene sticks the same pieces.
#include "Box3DJointSyncInternal.h"
#include "Box3DSolverInternal.h"

#include <GU/GU_PrimPoly.h>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace box3dsolver
{

namespace
{

constexpr uint64_t kColliderTag = 0xC011D3D000000000ull;

// A static collider's (or the ground's: handle 0) place in the parties' keys, which a piece's makeBodyKey never takes.
uint64_t colliderKey( b3dop::BodyHandle h )
{
	return b3dop::mixHash( kColliderTag, static_cast<uint64_t>( h ) );
}

uint64_t pieceKeyOf( const Box3DBodyMirror& m )
{
	return b3dop::makeBodyKey( m.objectId, m.pointId );
}

// The same whichever side asked.
uint64_t pairKeyOf( uint64_t a, uint64_t b )
{
	if ( a > b )
		std::swap( a, b );
	return b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, a ), b );
}

const Box3DStickyEntry* findSticky( const Box3DObjectSync& os, GA_Offset off )
{
	const auto it = std::lower_bound( os.sticky.begin(), os.sticky.end(), off,
									  []( const Box3DStickyEntry& e, GA_Offset o ) { return e.off < o; } );
	return it != os.sticky.end() && it->off == off ? &*it : nullptr;
}

const Box3DStickyEntry* stickyOf( const Box3DBodyMirror& m )
{
	return m.sync && m.pointOff >= 0 ? findSticky( *m.sync, static_cast<GA_Offset>( m.pointOff ) ) : nullptr;
}

// Changes with the attributes' data ids and the point count (an added or removed point moves the offsets).
uint64_t stickySignature( const GU_Detail* gdp )
{
	uint64_t h = b3dop::mixHash( b3dop::kHashSeed, static_cast<uint64_t>( gdp->getNumPoints() ) );
	for ( const char* name : { kStickyMinImpulseName, kStickyMaxObjectsName, kStickyMaxPointsName, kStickyIgnoreName } )
	{
		const GA_Attribute* a = gdp->findPointAttribute( name );
		h = b3dop::mixHash( h, a ? static_cast<uint64_t>( a->getDataId() ) + 1 : 0 );
	}
	return h;
}

void readSticky( const GU_Detail* gdp, std::vector<Box3DStickyEntry>& out )
{
	out.clear();
	const GA_ROHandleF minH( gdp, GA_ATTRIB_POINT, kStickyMinImpulseName );
	if ( !minH.isValid() )
		return;
	const GA_ROHandleI maxObjectsH( gdp, GA_ATTRIB_POINT, kStickyMaxObjectsName );
	const GA_ROHandleI maxPointsH( gdp, GA_ATTRIB_POINT, kStickyMaxPointsName );
	const GA_ROHandleS ignoreH( gdp, GA_ATTRIB_POINT, kStickyIgnoreName );
	for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it )
	{
		const float minImpulse = minH.get( *it );
		if ( !( minImpulse >= 0.0f ) ) // off below 0 (and for NaN)
			continue;
		Box3DStickyEntry e;
		e.off = *it;
		e.minImpulse = minImpulse;
		if ( maxObjectsH.isValid() )
			e.maxObjects = maxObjectsH.get( *it );
		if ( maxPointsH.isValid() )
			e.maxPoints = std::max( 1, maxPointsH.get( *it ) );
		if ( ignoreH.isValid() )
			if ( const char* s = ignoreH.get( *it ) )
				e.ignore = s;
		out.push_back( std::move( e ) );
	}
}

using StickyCounts = Box3DStickyCounts;

uint64_t partyOfAnchor( const jointsync::AnchorBody& b )
{
	return b.entry ? pieceKeyOf( *b.entry ) : colliderKey( b.handle );
}

// Changes when any network's sticky lines, `broken` group or point names might (their data ids), or the bodies they
// name do: what the cached line counts depend on.
uint64_t stickyStateKey( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	uint64_t h = b3dop::mixHash( b3dop::kHashSeed, st.bodyVersion );
	for ( auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.visited != st.syncStamp )
			continue;
		const SIM_Object* obj = box3dObjectById( objects, net.objectId, st.objectsSorted );
		NetworkSource src;
		src.inGroup = net.inGroup;
		src.relName = net.relName;
		const SIM_Geometry* geo = obj ? networkGeometry( *obj, src ) : nullptr;
		if ( !geo )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		const GU_Detail* gdp = lock.getGdp();
		if ( !gdp )
			continue;
		const GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kStickyGroup );
		const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
		const GA_Attribute* name = gdp->findPointAttribute( "name" );
		h = b3dop::mixHash( h, kv.first );
		h = b3dop::mixHash( h, grp ? static_cast<uint64_t>( grp->getDataId() ) + 1 : 0 );
		h = b3dop::mixHash( h, broken ? static_cast<uint64_t>( broken->getDataId() ) + 1 : 0 );
		h = b3dop::mixHash( h, name ? static_cast<uint64_t>( name->getDataId() ) + 1 : 0 );
		h = b3dop::mixHash( h, static_cast<uint64_t>( gdp->getNumPrimitives() ) );
	}
	return h;
}

// The lines the networks already hold: their two anchors' names, resolved as the joint sync does, not the ones
// in the `broken` group.
void countExistingLines( Box3DSharedState& st, SIM_ObjectArray& objects, StickyCounts& counts )
{
	jointsync::Anchors anchors( st, objects );
	for ( auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.visited != st.syncStamp )
			continue;
		const SIM_Object* obj = box3dObjectById( objects, net.objectId, st.objectsSorted );
		if ( !obj )
			continue;
		NetworkSource src;
		src.inGroup = net.inGroup;
		src.relName = net.relName;
		const SIM_Geometry* geo = networkGeometry( *obj, src );
		if ( !geo )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		const GU_Detail* gdp = lock.getGdp();
		if ( !gdp )
			continue;
		const GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kStickyGroup );
		const GA_ROHandleS nameH( gdp, GA_ATTRIB_POINT, "name" );
		if ( !grp || !nameH.isValid() )
			continue;
		const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
		const GA_Range lineRange( *grp );
		for ( GA_Iterator it( lineRange ); !it.atEnd(); ++it )
		{
			const GA_Offset prim = *it;
			if ( ( broken && broken->contains( prim ) ) || gdp->getPrimitiveVertexCount( prim ) != 2 )
				continue;
			uint64_t party[2];
			bool ok = true;
			for ( int k = 0; k < 2 && ok; ++k )
			{
				const GA_Offset pt = gdp->vertexPoint( gdp->getPrimitiveVertexOffset( prim, k ) );
				const char* name = nameH.get( pt );
				jointsync::AnchorBody body;
				ok = anchors.resolve( name ? name : "", body );
				if ( ok )
					party[k] = partyOfAnchor( body );
			}
			if ( ok )
				counts.add( party[0], party[1] );
		}
	}
}

// Where a pair's lines go. The pair's own object's internal network when both are in one object (Use Internal
// Constraint Networks), else the named network (empty: the first found), else the asking piece's object's internal
// one. Null: there is none.
Box3DJointNetwork* pickNetwork( Box3DSharedState& st, const Box3DStickyHit& h, uint64_t& keyOut )
{
	Box3DJointNetwork* best = nullptr;
	uint64_t bestKey = 0;
	const auto consider = [&]( uint64_t key, Box3DJointNetwork& net ) {
		if ( !best || key < bestKey )
		{
			best = &net;
			bestKey = key;
		}
	};
	const auto live = [&]( const Box3DJointNetwork& net ) {
		return net.visited == st.syncStamp && net.kinds.count( kStickyKindName );
	};
	if ( st.stickyInternal && h.b && h.b->objectId == h.a->objectId )
	{
		for ( auto& kv : st.jointNetworks )
			if ( kv.second.relName.empty() && kv.second.objectId == h.a->objectId && live( kv.second ) )
				consider( kv.first, kv.second );
		if ( best )
		{
			keyOut = bestKey;
			return best;
		}
	}
	for ( auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.relName.empty() || !live( net ) )
			continue;
		if ( st.stickyNetwork.empty() || net.relName == st.stickyNetwork )
			consider( kv.first, kv.second );
	}
	if ( !best )
		for ( auto& kv : st.jointNetworks )
			if ( kv.second.relName.empty() && kv.second.objectId == h.a->objectId && live( kv.second ) )
				consider( kv.first, kv.second );
	keyOut = bestKey;
	return best;
}

// A piece's `name` as the joint sync finds it again: its point's, if it is the first with it. The reverse of
// Box3DObjectSync::byName, made once per object into `byObject` (kept for the frame:
// Box3DSharedState::stickyPieceNames).
class PieceNames
{
public:
	using ByObject =
		std::unordered_map<const Box3DObjectSync*, std::unordered_map<const Box3DBodyMirror*, const std::string*>>;

	PieceNames( const std::unordered_map<int, std::string>& objectNames, ByObject& byObject )
		: myObjectNames( objectNames )
		, myByObject( byObject )
	{
	}

	const std::string* of( const Box3DBodyMirror& m )
	{
		Box3DObjectSync* os = m.sync;
		if ( !os )
			return nullptr;
		// An RBD Object style body is its object, which the joint sync finds by the object's name.
		if ( os->wholeObject )
		{
			const auto it = myObjectNames.find( m.objectId );
			return it != myObjectNames.end() && !it->second.empty() ? &it->second : nullptr;
		}
		if ( !os->namesKnown )
			return nullptr;
		auto it = myByObject.find( os );
		if ( it == myByObject.end() )
		{
			auto& rev = myByObject[os];
			for ( const auto& kv : os->byName )
				rev.emplace( kv.second, &kv.first );
			it = myByObject.find( os );
		}
		const auto found = it->second.find( &m );
		return found == it->second.end() ? nullptr : found->second;
	}

private:
	const std::unordered_map<int, std::string>& myObjectNames;
	ByObject& myByObject;
};

// `ignore` is a list of object name patterns (the syntax of `collisionignore`): true if `name` matches one.
bool ignored( const std::string& ignore, const std::string& name )
{
	if ( ignore.empty() )
		return false;
	return UT_String( name.c_str() ).multiMatch( ignore.c_str(), true, " 	" ) != 0;
}

// Appends the lines to `gdp` and puts them in the sticky groups. P gets the contact point; current_P /
// current_orient the weld's frames now, or for a line with no weld the contact point (the hit was in the frame's last
// step: the pieces are where it found them). The joint sync takes current_* as the anchors' place now, not moved with
// the piece since rest as P is, so the joint holds the pieces as the weld did. The new primitives go in `made`; true
// when an attribute was added, which the network's other primitives then read too.
bool writeLines( GU_Detail* gdp, const std::vector<const Box3DStickyLine*>& lines, const b3dop::Box3DWorld& world,
				 std::vector<GA_Offset>& made )
{
	bool added = false;
	const auto ensureStringPoint = [&]( const char* name ) {
		if ( gdp->findPointAttribute( name ) )
			return;
		gdp->addStringTuple( GA_ATTRIB_POINT, name, 1 );
		added = true;
	};
	const auto ensureFloatPoint = [&]( const char* name, int size, bool quat ) {
		if ( gdp->findPointAttribute( name ) )
			return;
		added = true;
		gdp->addFloatTuple( GA_ATTRIB_POINT, name, size, GA_Defaults( 0.0 ) );
		if ( quat )
			if ( GA_Attribute* a = gdp->findPointAttribute( name ) )
				a->setTypeInfo( GA_TYPE_QUATERNION );
	};
	const auto ensureFloatPrim = [&]( const char* name, int size, double def ) {
		if ( gdp->findPrimitiveAttribute( name ) )
			return;
		gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, name, size, GA_Defaults( def ) );
		added = true;
	};
	ensureStringPoint( "name" );
	ensureFloatPoint( kCurrentP, 3, false );
	ensureFloatPoint( kCurrentOrient, 4, true );
	if ( !gdp->findPrimitiveAttribute( kConstraintName ) )
	{
		gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, kConstraintName, 1 );
		added = true;
	}
	// A line without `strength` keeps its node's (Glue's rule for an unset attribute).
	ensureFloatPrim( "strength", 1, static_cast<double>( b3dop::kUnsetFloat ) );
	ensureFloatPrim( "collision_depth", 1, 0.0 );
	ensureFloatPrim( "collision_impulse", 1, 0.0 );
	ensureFloatPrim( "collision_pos", 3, 0.0 );
	ensureFloatPrim( "collision_normal", 3, 0.0 );

	GA_RWHandleV3D pH( gdp->getP() );
	GA_RWHandleV3D currentPH( gdp, GA_ATTRIB_POINT, kCurrentP );
	GA_RWHandleQD currentQH( gdp, GA_ATTRIB_POINT, kCurrentOrient );
	GA_RWHandleQD orientH( gdp, GA_ATTRIB_POINT, "orient" );
	GA_RWHandleS nameH( gdp, GA_ATTRIB_POINT, "name" );
	GA_RWHandleS kindH( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	GA_RWHandleF strengthH( gdp, GA_ATTRIB_PRIMITIVE, "strength" );
	GA_RWHandleF depthH( gdp, GA_ATTRIB_PRIMITIVE, "collision_depth" );
	GA_RWHandleF impulseH( gdp, GA_ATTRIB_PRIMITIVE, "collision_impulse" );
	GA_RWHandleV3 posH( gdp, GA_ATTRIB_PRIMITIVE, "collision_pos" );
	GA_RWHandleV3 normalH( gdp, GA_ATTRIB_PRIMITIVE, "collision_normal" );

	GA_PrimitiveGroup* all = gdp->findPrimitiveGroup( kStickyGroup );
	if ( !all )
		all = gdp->newPrimitiveGroup( kStickyGroup );
	// Last frame's new lines are no longer new.
	if ( GA_PrimitiveGroup* old = gdp->findPrimitiveGroup( kNewStickyGroup ) )
		gdp->destroyPrimitiveGroup( old );
	GA_PrimitiveGroup* fresh = gdp->newPrimitiveGroup( kNewStickyGroup );

	const UT_QuaternionD identity( 0.0, 0.0, 0.0, 1.0 );
	for ( const Box3DStickyLine* line : lines )
	{
		const Box3DStickyHit& h = line->hit;
		GU_PrimPoly* poly = GU_PrimPoly::build( gdp, 2, GU_POLY_OPEN, 1 );
		if ( !poly )
			continue;
		const UT_Vector3D pos( h.pos[0], h.pos[1], h.pos[2] );
		b3dop::JointFrame now[2];
		for ( b3dop::JointFrame& f : now )
			for ( int k = 0; k < 3; ++k )
				f.pos[k] = h.pos[k];
		if ( line->weld )
			world.jointWorldFrames( line->weld, now[0], now[1] ); // leaves them be if the weld is gone
		for ( int k = 0; k < 2; ++k )
		{
			const GA_Offset pt = poly->getPointOffset( k );
			const b3dop::JointFrame& f = now[k];
			pH.set( pt, pos );
			currentPH.set( pt, UT_Vector3D( f.pos[0], f.pos[1], f.pos[2] ) );
			currentQH.set( pt, UT_QuaternionD( f.rot[0], f.rot[1], f.rot[2], f.rot[3] ) );
			if ( orientH.isValid() )
				orientH.set( pt, identity );
			nameH.set( pt, k == 0 ? line->nameA.c_str() : line->nameB.c_str() );
		}
		const GA_Offset prim = poly->getMapOffset();
		kindH.set( prim, kStickyKindName );
		strengthH.set( prim, -1.0f ); // "infinite strength": a negative one never breaks
		depthH.set( prim, h.depth );
		impulseH.set( prim, h.impulse );
		posH.set( prim, UT_Vector3( static_cast<float>( h.pos[0] ), static_cast<float>( h.pos[1] ),
									static_cast<float>( h.pos[2] ) ) );
		normalH.set( prim, UT_Vector3( h.normal[0], h.normal[1], h.normal[2] ) );
		all->addOffset( prim );
		fresh->addOffset( prim );
		made.push_back( prim );
	}
	for ( GA_Attribute* a :
		  { gdp->getP(), gdp->findPointAttribute( kCurrentP ), gdp->findPointAttribute( kCurrentOrient ),
			gdp->findPointAttribute( "orient" ), gdp->findPointAttribute( "name" ),
			gdp->findPrimitiveAttribute( kConstraintName ), gdp->findPrimitiveAttribute( "strength" ),
			gdp->findPrimitiveAttribute( "collision_depth" ), gdp->findPrimitiveAttribute( "collision_impulse" ),
			gdp->findPrimitiveAttribute( "collision_pos" ), gdp->findPrimitiveAttribute( "collision_normal" ) } )
		if ( a )
			a->bumpDataId();
	all->bumpDataId();
	fresh->bumpDataId();
	return added;
}

// Decides which of one step's hits (st.stickyHits) make lines, under the asking pieces' rules and the lines the
// networks and the frame's earlier steps hold, and appends them to st.stickyLines; with `weld`, each is welded now.
void decideHits( Box3DSharedState& st, SIM_ObjectArray& objects, bool weld, const SIM_Solver* solver )
{
	std::vector<Box3DStickyHit>& hits = st.stickyHits;
	// The strongest first, so a pair's limited lines are its hardest hits, and the same contact point seen from both
	// pieces (each asks) is the one line.
	std::stable_sort( hits.begin(), hits.end(), []( const Box3DStickyHit& x, const Box3DStickyHit& y ) {
		const uint64_t kx = pairKeyOf( x.keyA, x.keyB ), ky = pairKeyOf( y.keyA, y.keyB );
		return kx != ky ? kx < ky : x.impulse > y.impulse;
	} );
	StickyCounts& counts = st.stickyCounts;
	if ( !st.stickyCountsKnown )
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Sticky Collisions}/{Deciding}/{Counting Lines" );
		counts = StickyCounts();
		countExistingLines( st, objects, counts );
		st.stickyCountsKnown = true;
	}
	// Made on the frame's first hit and kept for its later steps: no sync runs between them.
	std::unordered_map<int, std::string>& objectNames = st.stickyObjectNames;
	if ( objectNames.empty() )
		for ( int i = 0; i < objects.entries(); ++i )
		{
			const UT_String& nm = objects( i )->getName();
			objectNames[objects( i )->getObjectId()] = nm.isstring() ? nm.buffer() : "";
		}
	PieceNames names( objectNames, st.stickyPieceNames );
	const auto allowedMore = [&]( const Box3DBodyMirror* m, uint64_t key, bool newPair ) {
		const Box3DStickyEntry* e = m ? stickyOf( *m ) : nullptr;
		if ( !e || !newPair || e->maxObjects <= 0 )
			return true;
		const auto it = counts.stuck.find( key );
		return ( it == counts.stuck.end() ? 0 : it->second ) < e->maxObjects;
	};
	// Rigid, unbreakable and not colliding, as the Glue line with strength -1 that replaces it.
	static const b3dop::JointSettings kWeld = b3dop::Box3DWorld::defaultJointSettings( b3dop::JointType::Weld );
	size_t i = 0;
	while ( i < hits.size() )
	{
		const uint64_t pair = pairKeyOf( hits[i].keyA, hits[i].keyB );
		size_t end = i;
		while ( end < hits.size() && pairKeyOf( hits[end].keyA, hits[end].keyB ) == pair )
			++end;
		// The pair's contact points, strongest first, one line each.
		std::vector<const Box3DStickyHit*> chosen;
		for ( size_t k = i; k < end; ++k )
		{
			const Box3DStickyHit& h = hits[k];
			bool same = false;
			for ( const Box3DStickyHit* c : chosen )
				same = same || ( std::abs( c->pos[0] - h.pos[0] ) < 1e-5 && std::abs( c->pos[1] - h.pos[1] ) < 1e-5 &&
								 std::abs( c->pos[2] - h.pos[2] ) < 1e-5 );
			if ( !same )
				chosen.push_back( &h );
		}
		i = end;
		const Box3DStickyHit& first = *chosen.front();
		const Box3DStickyEntry* entry = stickyOf( *first.a );
		const auto existing = counts.lines.find( pair );
		const int have = existing == counts.lines.end() ? 0 : existing->second;
		const bool newPair = have == 0;
		const std::string otherName = first.b			   ? objectNames[first.b->objectId]
									  : first.colliderName ? *first.colliderName
														   : std::string();
		if ( !entry || ignored( entry->ignore, otherName ) || !allowedMore( first.a, first.keyA, newPair ) ||
			 ( first.b && !allowedMore( first.b, first.keyB, newPair ) ) )
			continue;
		const int room = std::max( 1, entry->maxPoints ) - have;
		if ( room <= 0 )
			continue;
		uint64_t netKey = 0;
		const Box3DJointNetwork* net = pickNetwork( st, first, netKey );
		// One writeSticky cannot write to makes no line, so no weld that would let go next frame and no count.
		SIM_Object* netObj = net ? box3dObjectById( objects, net->objectId, st.objectsSorted ) : nullptr;
		NetworkSource src;
		if ( net )
		{
			src.inGroup = net->inGroup;
			src.relName = net->relName;
		}
		if ( !netObj || !writableNetworkGeometry( *netObj, src ) )
		{
			++st.stickyNoNetwork;
			continue;
		}
		const std::string* nameA = names.of( *first.a );
		const std::string* nameB = first.b ? names.of( *first.b ) : nullptr;
		if ( !nameA || ( first.b && !nameB ) )
		{
			++st.stickyNoName;
			continue;
		}
		const std::string colliderName = first.colliderName ? *first.colliderName : std::string();
		int made = 0;
		for ( const Box3DStickyHit* c : chosen )
		{
			if ( made >= room )
				break;
			Box3DStickyLine line;
			line.hit = *c;
			line.nameA = *nameA;
			line.nameB = nameB ? *nameB : colliderName;
			line.network = netKey;
			if ( weld )
			{
				b3dop::JointFrame f;
				for ( int k = 0; k < 3; ++k )
					f.pos[k] = c->pos[k];
				// Body A is the line's anchor A (first.a), whichever side read this point.
				const b3dop::BodyHandle other = c->a == first.a ? c->other : c->a->handle;
				line.weld = st.world.createJoint( b3dop::JointType::Weld, first.a->handle, other, f, f, kWeld );
			}
			st.stickyLines.push_back( std::move( line ) );
			++made;
		}
		for ( int k = 0; k < made; ++k )
			counts.add( first.keyA, first.keyB );
	}
}

} // namespace

void readStickyOf( Box3DObjectSync& os, const GU_Detail* gdp )
{
	const uint64_t sig = stickySignature( gdp );
	if ( sig == os.stickySig )
		return;
	readSticky( gdp, os.sticky );
	os.stickySig = sig;
}

void refreshSticky( Box3DSharedState& st )
{
	bool any = false;
	for ( const auto& kv : st.objectSync )
		any = any || ( kv.second.visited == st.syncStamp && !kv.second.sticky.empty() );
	st.anySticky = any;
}

void beginSticky( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	// The networks as the counts left them at the end of the last frame, or edited since (upstream, a scrub, bodies
	// that came or went): only an edit counts again. With no point asking (anySticky, refreshSticky's), the networks
	// are not looked at and the counts go.
	if ( !st.anySticky )
		st.stickyCountsKnown = false;
	else if ( st.stickyCountsKnown && st.stickyCountsKey != stickyStateKey( st, objects ) )
		st.stickyCountsKnown = false;
	st.stickyHits.clear();
	st.stickySlots.clear();
	st.stickyLines.clear();
	st.stickyNoName = 0;
	st.stickyNoNetwork = 0;
	st.stickyObjectNames.clear();
	st.stickyPieceNames.clear();
}

void dropStickyWelds( Box3DSharedState& st )
{
	for ( const b3dop::JointHandle h : st.stickyWelds )
		st.world.destroyJoint( h, false ); // the line's joint holds the same pose: no need to wake its bodies
	st.stickyWelds.clear();
}

namespace
{

// Pieces of the asking objects one block of the contact walk takes: each block picks out the asking ones and makes
// its own list of hits, joined in block order.
constexpr size_t kStickyBlock = 256;
// Blocks below which the walk stays on this thread.
constexpr size_t kMinParallelStickyBlocks = 4;

// One block's hits and their slot keys (findStickyHits).
struct StickyBlock
{
	std::vector<Box3DStickyHit> hits;
	std::vector<uint64_t> slotKeys;
};

// One step's contact points that carried enough impulse and were not decided in an earlier step of the frame: into
// st.stickyHits, with their slot keys in `slotKeys`, in the order of the asking pieces. Only awake bodies: a sleeping
// one was not solved in the step, so its contacts carried no impulse in it. The pieces are read in blocks on many
// threads (Box3D's contact getters only read).
void findStickyHits( Box3DSharedState& st, std::vector<uint64_t>& slotKeys )
{
	// Compound bodies have no user data to tell their pieces apart by, and affectors are told apart by handle.
	std::unordered_set<b3dop::BodyHandle> compoundBodies;
	for ( const auto& c : st.compounds )
		compoundBodies.insert( c->body );
	std::unordered_map<b3dop::BodyHandle, const std::string*> colliders;
	for ( const auto& kv : st.affectors )
		if ( kv.second.handle )
			colliders.emplace( kv.second.handle, &kv.second.name );

	// The asking objects' pieces as one list in blocks: an object's place in it starts at its `first`. Kept between
	// steps; bound here, as the blocks run on other threads.
	struct Span
	{
		const Box3DObjectSync* os;
		size_t first;
	};
	thread_local std::vector<Span> spanStore;
	thread_local std::vector<StickyBlock> blockStore;
	std::vector<Span>& spans = spanStore;
	std::vector<StickyBlock>& blocks = blockStore;
	spans.clear();
	size_t pieces = 0;
	for ( const auto& kv : st.objectSync )
	{
		const Box3DObjectSync& os = kv.second;
		if ( os.visited != st.syncStamp || os.sticky.empty() || os.bodies.empty() )
			continue;
		spans.push_back( { &os, pieces } );
		pieces += os.bodies.size();
	}
	const size_t blockCount = ( pieces + kStickyBlock - 1 ) / kStickyBlock;
	if ( blocks.size() < blockCount )
		blocks.resize( blockCount );

	const Box3DSharedState& cst = st;
	box3dParallelFor(
		blockCount,
		[&]( size_t b ) {
			StickyBlock& out = blocks[b];
			out.hits.clear();
			out.slotKeys.clear();
			std::vector<b3dop::ManifoldPointInfo> points;
			const size_t begin = b * kStickyBlock, last = std::min( pieces, begin + kStickyBlock );
			// The span the block starts in: the last whose first piece is at or before it.
			size_t span =
				static_cast<size_t>( std::upper_bound( spans.begin(), spans.end(), begin,
													   []( size_t k, const Span& sp ) { return k < sp.first; } ) -
									 spans.begin() - 1 );
			for ( size_t k = begin; k < last; ++k )
			{
				while ( span + 1 < spans.size() && spans[span + 1].first <= k )
					++span;
				const Box3DObjectSync& os = *spans[span].os;
				const Box3DBodyMirror* m = os.bodies[k - spans[span].first];
				if ( !m || !m->handle || m->pointOff < 0 || m->inCompound || m->agentBody || !cst.isLive( *m ) )
					continue;
				const Box3DStickyEntry* e = findSticky( os, static_cast<GA_Offset>( m->pointOff ) );
				if ( !e || !cst.world.isAwakeByHandle( m->handle ) )
					continue;
				points.clear();
				cst.world.manifoldPointsByHandle( m->handle, points );
				uint64_t lastManifold = 0;
				int ordinal = 0;
				for ( const b3dop::ManifoldPointInfo& p : points )
				{
					// The same contact point over the frame's steps (and its sibling points) is one hit.
					const uint64_t manifold = b3dop::mixHash( p.contact, static_cast<uint64_t>( p.manifold ) );
					ordinal = manifold == lastManifold ? ordinal + 1 : 0;
					lastManifold = manifold;
					if ( !( p.impulse > 0.0f ) || p.impulse < e->minImpulse )
						continue;
					Box3DStickyHit h;
					h.a = m;
					h.keyA = pieceKeyOf( *m );
					h.other = p.other;
					if ( p.otherUserData )
					{
						const Box3DBodyMirror* o = static_cast<const Box3DBodyMirror*>( p.otherUserData );
						if ( !cst.isLive( *o ) || o->agentBody )
							continue;
						h.b = o;
						h.keyB = pieceKeyOf( *o );
					}
					else if ( compoundBodies.count( p.other ) )
					{
						continue; // which piece of the compound it is, is not known here
					}
					else
					{
						const auto c = colliders.find( p.other );
						h.colliderName = c != colliders.end() ? c->second : nullptr;
						h.keyB = colliderKey( c != colliders.end() ? p.other : 0 );
					}
					const uint64_t slotKey =
						b3dop::mixHash( b3dop::mixHash( manifold, static_cast<uint64_t>( ordinal ) ), h.keyA );
					if ( cst.stickySlots.count( slotKey ) )
						continue; // decided in an earlier step
					for ( int i = 0; i < 3; ++i )
					{
						h.pos[i] = p.pos[i];
						h.normal[i] = p.normal[i];
					}
					h.depth = std::max( 0.0f, -p.separation );
					h.impulse = p.impulse;
					out.hits.push_back( h );
					out.slotKeys.push_back( slotKey );
				}
			}
		},
		kMinParallelStickyBlocks );
	for ( size_t b = 0; b < blockCount; ++b )
	{
		st.stickyHits.insert( st.stickyHits.end(), blocks[b].hits.begin(), blocks[b].hits.end() );
		slotKeys.insert( slotKeys.end(), blocks[b].slotKeys.begin(), blocks[b].slotKeys.end() );
	}
}

} // namespace

void collectSticky( Box3DSharedState& st, SIM_ObjectArray& objects, bool weld, const SIM_Solver* solver )
{
	if ( !st.anySticky )
		return;
	UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Sticky Collisions" );
	st.stickyHits.clear();
	std::vector<uint64_t> slotKeys; // this step's, parallel to stickyHits
	{
		UT_PerfMonAutoSolveEvent find( solver, "Stepping Simulation}/{Sticky Collisions}/{Finding Contacts" );
		findStickyHits( st, slotKeys );
	}
	if ( st.stickyHits.empty() )
		return;
	UT_PerfMonAutoSolveEvent decide( solver, "Stepping Simulation}/{Sticky Collisions}/{Deciding" );
	st.stickySlots.insert( slotKeys.begin(), slotKeys.end() );
	decideHits( st, objects, weld, solver );
	st.stickyHits.clear();
}

StickyStats writeSticky( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	std::unordered_map<uint64_t, std::vector<const Box3DStickyLine*>> byNetwork;
	std::vector<uint64_t> networkOrder;
	for ( const Box3DStickyLine& line : st.stickyLines )
	{
		std::vector<const Box3DStickyLine*>& lines = byNetwork[line.network];
		if ( lines.empty() )
			networkOrder.push_back( line.network );
		lines.push_back( &line );
	}

	// Last frame's new lines stop being new in the networks nothing is added to this frame.
	std::vector<uint64_t> toClear;
	for ( const uint64_t key : st.stickyNewNets )
		if ( !byNetwork.count( key ) )
			toClear.push_back( key );

	const auto writeNetwork = [&]( uint64_t key, const std::vector<const Box3DStickyLine*>* lines ) {
		const auto netIt = st.jointNetworks.find( key );
		if ( netIt == st.jointNetworks.end() || netIt->second.visited != st.syncStamp )
		{
			st.stickyNewNets.erase( key );
			return;
		}
		Box3DJointNetwork& net = netIt->second;
		SIM_Object* obj = box3dObjectById( objects, net.objectId, st.objectsSorted );
		NetworkSource src;
		src.inGroup = net.inGroup;
		src.relName = net.relName;
		SIM_GeometryCopy* geo = obj ? writableNetworkGeometry( *obj, src ) : nullptr;
		if ( !geo )
			return;
		// With nothing else changed since the network's fingerprint was taken (a full read still to come zeroes it)
		// and no attribute added that its other lines would read, the next sync reads only the new lines.
		bool appendOnly = false;
		std::vector<GA_Offset> made;
		{
			SIM_GeometryAutoWriteLock lock( geo );
			GU_Detail* gdp = &lock.getGdp();
			if ( lines )
			{
				const bool unchanged = net.fingerprint != 0 && networkFingerprint( gdp ) == net.fingerprint;
				appendOnly = !writeLines( gdp, *lines, st.world, made ) && unchanged;
			}
			else if ( GA_PrimitiveGroup* old = gdp->findPrimitiveGroup( kNewStickyGroup ) )
				gdp->destroyPrimitiveGroup( old );
		}
		if ( lines && !appendOnly )
		{
			// The whole network to read next step: the fingerprint is not ours to keep.
			net.fingerprint = 0;
			net.valueKnown = false;
			net.appended.clear();
			st.stickyNewNets.insert( key );
		}
		else
		{
			// Dropping the marker group adds no joint, and the new lines are read on their own: neither is an edit,
			// so record the geometry as it is now.
			if ( lines )
			{
				st.stickyNewNets.insert( key );
				net.appended.insert( net.appended.end(), made.begin(), made.end() );
			}
			else
				st.stickyNewNets.erase( key );
			// (a full read still to come stays to come)
			const SIM_Geometry* rgeo = net.fingerprint != 0 ? networkGeometry( *obj, src ) : nullptr;
			if ( rgeo )
			{
				SIM_GeometryAutoReadLock rlock( rgeo );
				if ( const GU_Detail* rgdp = rlock.getGdp() )
				{
					net.fingerprint = networkFingerprint( rgdp );
					if ( net.trackValues )
					{
						net.valueHash = networkValueHash( rgdp );
						net.valueKnown = true;
					}
				}
			}
		}
	};
	for ( const uint64_t key : networkOrder )
		writeNetwork( key, &byNetwork[key] );
	for ( const uint64_t key : toClear )
		writeNetwork( key, nullptr );

	// The welds hold until the next joint sync has made the lines' joints.
	for ( const Box3DStickyLine& line : st.stickyLines )
		if ( line.weld )
			st.stickyWelds.push_back( line.weld );
	// The counts include what was just written, and the solver's other writes this frame (joints written back, the
	// geometry copied for writing) add no line: they are not edits.
	if ( st.stickyCountsKnown )
		st.stickyCountsKey = stickyStateKey( st, objects );

	StickyStats stats;
	stats.noName = st.stickyNoName;
	stats.noNetwork = st.stickyNoNetwork;
	st.stickyLines.clear();
	return stats;
}

} // namespace box3dsolver
