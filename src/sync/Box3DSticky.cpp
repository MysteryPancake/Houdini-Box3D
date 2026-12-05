// Box3DSticky.cpp
//
// Sticky collisions, as RBD Bullet Solver has them: a piece whose point has `minstickycollisionimpulse` of 0 or more
// sticks to what it hits when a contact point pushes with at least that impulse. The solver finds those contact points
// after every Box3D step (collectSticky) and, when the frame is over, adds a Glue line for each to a constraint network
// (writeSticky) with the contact's `collision_*` readings. The next step's joint sync makes the weld from the line like
// any other, so a scrubbed or reloaded scene sticks the same pieces: nothing is kept in the world.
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
// Box3DObjectSync::byName, made once per object.
class PieceNames
{
public:
	explicit PieceNames( const std::unordered_map<int, std::string>& objectNames )
		: myObjectNames( objectNames )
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
	std::unordered_map<const Box3DObjectSync*, std::unordered_map<const Box3DBodyMirror*, const std::string*>>
		myByObject;
};

// `ignore` is a list of object name patterns (the syntax of `collisionignore`): true if `name` matches one.
bool ignored( const std::string& ignore, const std::string& name )
{
	if ( ignore.empty() )
		return false;
	return UT_String( name.c_str() ).multiMatch( ignore.c_str(), true, " 	" ) != 0;
}

struct StickyLine
{
	const Box3DStickyHit* hit = nullptr;
	std::string nameA, nameB; // the anchors' names; B's is empty for the world
};

// Appends the lines to `gdp` and puts them in the sticky groups. P and current_P both get the contact point (an
// anchor at its place now: the joint sync does not move current_* with the piece since rest, as it does P).
void writeLines( GU_Detail* gdp, const std::vector<StickyLine>& lines )
{
	const auto ensureStringPoint = [&]( const char* name ) {
		if ( !gdp->findPointAttribute( name ) )
			gdp->addStringTuple( GA_ATTRIB_POINT, name, 1 );
	};
	const auto ensureFloatPoint = [&]( const char* name, int size, bool quat ) {
		if ( gdp->findPointAttribute( name ) )
			return;
		gdp->addFloatTuple( GA_ATTRIB_POINT, name, size, GA_Defaults( 0.0 ) );
		if ( quat )
			if ( GA_Attribute* a = gdp->findPointAttribute( name ) )
				a->setTypeInfo( GA_TYPE_QUATERNION );
	};
	const auto ensureFloatPrim = [&]( const char* name, int size, double def ) {
		if ( !gdp->findPrimitiveAttribute( name ) )
			gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, name, size, GA_Defaults( def ) );
	};
	ensureStringPoint( "name" );
	ensureFloatPoint( kCurrentP, 3, false );
	ensureFloatPoint( kCurrentOrient, 4, true );
	if ( !gdp->findPrimitiveAttribute( kConstraintName ) )
		gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, kConstraintName, 1 );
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
	for ( const StickyLine& line : lines )
	{
		const Box3DStickyHit& h = *line.hit;
		GU_PrimPoly* poly = GU_PrimPoly::build( gdp, 2, GU_POLY_OPEN, 1 );
		if ( !poly )
			continue;
		const UT_Vector3D pos( h.pos[0], h.pos[1], h.pos[2] );
		for ( int k = 0; k < 2; ++k )
		{
			const GA_Offset pt = poly->getPointOffset( k );
			pH.set( pt, pos );
			currentPH.set( pt, pos );
			currentQH.set( pt, identity );
			if ( orientH.isValid() )
				orientH.set( pt, identity );
			nameH.set( pt, k == 0 ? line.nameA.c_str() : line.nameB.c_str() );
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

void collectSticky( Box3DSharedState& st )
{
	if ( !st.anySticky )
		return;
	// Compound bodies have no user data to tell their pieces apart by, and affectors are told apart by handle.
	std::unordered_set<b3dop::BodyHandle> compoundBodies;
	for ( const auto& c : st.compounds )
		compoundBodies.insert( c->body );
	std::unordered_map<b3dop::BodyHandle, const std::string*> colliders;
	for ( const auto& kv : st.affectors )
		if ( kv.second.handle )
			colliders.emplace( kv.second.handle, &kv.second.name );

	thread_local std::vector<b3dop::ManifoldPointInfo> points;
	for ( const auto& kv : st.objectSync )
	{
		const Box3DObjectSync& os = kv.second;
		if ( os.visited != st.syncStamp || os.sticky.empty() )
			continue;
		for ( const Box3DBodyMirror* m : os.bodies )
		{
			if ( !m || !m->handle || m->pointOff < 0 || m->inCompound || m->agentBody || !st.isLive( *m ) )
				continue;
			const Box3DStickyEntry* e = findSticky( os, static_cast<GA_Offset>( m->pointOff ) );
			if ( !e )
				continue;
			points.clear();
			st.world.manifoldPointsByHandle( m->handle, points );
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
				if ( p.otherUserData )
				{
					const Box3DBodyMirror* o = static_cast<const Box3DBodyMirror*>( p.otherUserData );
					if ( !st.isLive( *o ) || o->agentBody )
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
				for ( int k = 0; k < 3; ++k )
				{
					h.pos[k] = p.pos[k];
					h.normal[k] = p.normal[k];
				}
				h.depth = std::max( 0.0f, -p.separation );
				h.impulse = p.impulse;
				const uint64_t slotKey =
					b3dop::mixHash( b3dop::mixHash( manifold, static_cast<uint64_t>( ordinal ) ), h.keyA );
				const auto slot = st.stickySlots.emplace( slotKey, st.stickyHits.size() );
				if ( slot.second )
					st.stickyHits.push_back( h );
				else if ( h.impulse > st.stickyHits[slot.first->second].impulse )
					st.stickyHits[slot.first->second] = h; // the strongest reading of it
			}
		}
	}
}

StickyStats writeSticky( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	std::vector<Box3DStickyHit> hits;
	hits.swap( st.stickyHits );
	std::unordered_map<uint64_t, std::vector<StickyLine>> byNetwork;
	std::vector<uint64_t> networkOrder;
	int noName = 0, noNetwork = 0;

	if ( !hits.empty() )
	{
		// The strongest first, so a pair's limited lines are its hardest hits, and the same contact point seen from
		// both pieces (each asks) is the one line.
		std::stable_sort( hits.begin(), hits.end(), []( const Box3DStickyHit& x, const Box3DStickyHit& y ) {
			const uint64_t kx = pairKeyOf( x.keyA, x.keyB ), ky = pairKeyOf( y.keyA, y.keyB );
			return kx != ky ? kx < ky : x.impulse > y.impulse;
		} );
		StickyCounts& counts = st.stickyCounts;
		if ( !st.stickyCountsKnown || st.stickyCountsKey != stickyStateKey( st, objects ) )
		{
			counts = StickyCounts();
			countExistingLines( st, objects, counts );
			st.stickyCountsKnown = true;
		}
		std::unordered_map<int, std::string> objectNames;
		for ( int i = 0; i < objects.entries(); ++i )
		{
			const UT_String& nm = objects( i )->getName();
			objectNames[objects( i )->getObjectId()] = nm.isstring() ? nm.buffer() : "";
		}
		PieceNames names( objectNames );
		const auto allowedMore = [&]( const Box3DBodyMirror* m, uint64_t key, bool newPair ) {
			const Box3DStickyEntry* e = m ? stickyOf( *m ) : nullptr;
			if ( !e || !newPair || e->maxObjects <= 0 )
				return true;
			const auto it = counts.stuck.find( key );
			return ( it == counts.stuck.end() ? 0 : it->second ) < e->maxObjects;
		};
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
					same =
						same || ( std::abs( c->pos[0] - h.pos[0] ) < 1e-5 && std::abs( c->pos[1] - h.pos[1] ) < 1e-5 &&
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
			Box3DJointNetwork* net = pickNetwork( st, first, netKey );
			if ( !net )
			{
				++noNetwork;
				continue;
			}
			const std::string* nameA = names.of( *first.a );
			const std::string* nameB = first.b ? names.of( *first.b ) : nullptr;
			const std::string colliderName = first.colliderName ? *first.colliderName : std::string();
			if ( !nameA || ( first.b && !nameB ) )
			{
				++noName;
				continue;
			}
			std::vector<StickyLine>& lines = byNetwork[netKey];
			if ( lines.empty() )
				networkOrder.push_back( netKey );
			int made = 0;
			for ( const Box3DStickyHit* c : chosen )
			{
				if ( made >= room )
					break;
				StickyLine line;
				line.hit = c;
				line.nameA = *nameA;
				line.nameB = nameB ? *nameB : colliderName;
				lines.push_back( std::move( line ) );
				++made;
			}
			for ( int k = 0; k < made; ++k )
				counts.add( first.keyA, first.keyB );
		}
	}

	// Last frame's new lines stop being new in the networks nothing is added to this frame.
	std::vector<uint64_t> toClear;
	for ( const uint64_t key : st.stickyNewNets )
		if ( !byNetwork.count( key ) )
			toClear.push_back( key );

	const auto writeNetwork = [&]( uint64_t key, const std::vector<StickyLine>* lines ) {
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
		{
			SIM_GeometryAutoWriteLock lock( geo );
			GU_Detail* gdp = &lock.getGdp();
			if ( lines )
				writeLines( gdp, *lines );
			else if ( GA_PrimitiveGroup* old = gdp->findPrimitiveGroup( kNewStickyGroup ) )
				gdp->destroyPrimitiveGroup( old );
		}
		if ( lines )
		{
			// Lines to read next step: the fingerprint is not ours to keep.
			net.fingerprint = 0;
			net.valueKnown = false;
			st.stickyNewNets.insert( key );
		}
		else
		{
			// Dropping the marker group adds no joint: it is not an edit, so record the geometry as it is now.
			st.stickyNewNets.erase( key );
			if ( const SIM_Geometry* rgeo = networkGeometry( *obj, src ) )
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

	if ( !hits.empty() )
		st.stickyCountsKey = stickyStateKey( st, objects ); // the counts already include what was just written

	StickyStats stats;
	stats.noName = noName;
	stats.noNetwork = noNetwork;
	return stats;
}

} // namespace box3dsolver
