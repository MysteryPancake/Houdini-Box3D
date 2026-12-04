// Box3DWorldContacts.cpp
//
// Box3DWorld's contacts and events: the impulse a body's contacts carried, the
// contact points and supports, and impulse, hit and move events.
#include "Box3DDebug.h"
#include "Box3DShapes.h"
#include "Box3DWorldInternal.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace b3dop
{

namespace
{
// Scratch for a body's shapes (reused, so a call does not allocate).
thread_local std::vector<b3ShapeId> tShapes;
} // namespace

namespace
{

// Shape id -> creation index of the first `got` of `shapes` (newest first),
// sorted by id and searched with findShapeIndex. (A hash map cleared for every
// call costs its bucket count, which a large compound left behind.)
using ShapeIndex = std::vector<std::pair<uint64_t, int>>;

void indexShapes( const std::vector<b3ShapeId>& shapes, int got, ShapeIndex& out )
{
	out.clear();
	for ( int i = 0; i < got; ++i )
		out.emplace_back( b3StoreShapeId( shapes[static_cast<size_t>( i )] ), got - 1 - i );
	std::sort( out.begin(), out.end() );
}

// The entry of `key` in `index`, or null.
const std::pair<uint64_t, int>* findShapeIndex( const ShapeIndex& index, uint64_t key )
{
	const auto it = std::lower_bound( index.begin(), index.end(), key,
									  []( const std::pair<uint64_t, int>& e, uint64_t k ) { return e.first < k; } );
	return it == index.end() || it->first != key ? nullptr : &*it;
}

void toBodyMove( const b3BodyMoveEvent& e, BodyMove& out )
{
	out.userData = e.userData;
	out.handle = b3StoreBodyId( e.bodyId );
	storePos( e.transform.p, out.pos );
	storeQuat( e.transform.q, out.rot );
	storeVec3( e.linearVelocity, out.lin );
	storeVec3( e.angularVelocity, out.ang );
	out.fellAsleep = e.fellAsleep;
}

bool sameBody( const b3BodyId& a, const b3BodyId& b )
{
	return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
}

// The body's contacts into `data` (a scratch buffer that only grows, so a call
// does not zero what it is about to overwrite); how many.
int fetchContacts( b3BodyId id, std::vector<b3ContactData>& data )
{
	const int cap = b3Body_GetContactCapacity( id );
	if ( cap <= 0 )
		return 0;
	if ( data.size() < static_cast<size_t>( cap ) )
		data.resize( static_cast<size_t>( cap ) );
	return b3Body_GetContactData( id, data.data(), cap );
}

} // namespace

float Box3DWorld::contactImpulseByHandle( BodyHandle h, const BodyHandle* skip, size_t skipCount,
										  const std::function<bool( BodyHandle )>* ignore ) const
{
	if ( !h )
		return 0.0f;
	const b3BodyId id = b3LoadBodyId( h );
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	float total = 0.0f;
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		if ( skipCount > 0 || ignore )
		{
			const b3BodyId a = b3Shape_GetBody( cd.shapeIdA );
			const b3BodyId other = sameBody( a, id ) ? b3Shape_GetBody( cd.shapeIdB ) : a;
			const BodyHandle otherHandle = b3StoreBodyId( other );
			if ( std::find( skip, skip + skipCount, otherHandle ) != skip + skipCount )
				continue;
			if ( ignore && ( *ignore )( otherHandle ) )
				continue;
		}
		for ( int m = 0; m < cd.manifoldCount; ++m )
		{
			const b3Manifold& man = cd.manifolds[m];
			for ( int k = 0; k < man.pointCount; ++k )
				if ( man.points[k].totalNormalImpulse > 0.0f )
					total += man.points[k].totalNormalImpulse;
		}
	}
	return total;
}

int Box3DWorld::contactImpulsesByShape( BodyHandle h, std::vector<float>& out,
										const std::function<bool( BodyHandle )>* ignore ) const
{
	out.clear();
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	thread_local std::vector<b3ShapeId> shapes;
	const int got = bodyShapes( id, shapes );
	if ( got <= 0 )
		return 0;
	out.assign( static_cast<size_t>( got ), 0.0f );
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	if ( n <= 0 )
		return got; // no contacts: no need to index the shapes
	thread_local ShapeIndex indexOf;
	indexShapes( shapes, got, indexOf );
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		const bool aIsMine = sameBody( b3Shape_GetBody( cd.shapeIdA ), id );
		const b3ShapeId mine = aIsMine ? cd.shapeIdA : cd.shapeIdB;
		const uint64_t mineKey = b3StoreShapeId( mine );
		const auto* it = findShapeIndex( indexOf, mineKey );
		if ( !it )
			continue;
		if ( ignore && ( *ignore )( b3StoreBodyId( b3Shape_GetBody( aIsMine ? cd.shapeIdB : cd.shapeIdA ) ) ) )
			continue;
		float total = 0.0f;
		for ( int m = 0; m < cd.manifoldCount; ++m )
		{
			const b3Manifold& man = cd.manifolds[m];
			for ( int k = 0; k < man.pointCount; ++k )
				if ( man.points[k].totalNormalImpulse > 0.0f )
					total += man.points[k].totalNormalImpulse;
		}
		out[static_cast<size_t>( it->second )] += total;
	}
	return got;
}

int Box3DWorld::contactImpulsesByShapeKey( BodyHandle h, std::vector<ShapeImpulse>& out,
										   const std::function<bool( BodyHandle )>* ignore ) const
{
	out.clear();
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		const bool aIsMine = sameBody( b3Shape_GetBody( cd.shapeIdA ), id );
		float total = 0.0f;
		for ( int m = 0; m < cd.manifoldCount; ++m )
		{
			const b3Manifold& man = cd.manifolds[m];
			for ( int k = 0; k < man.pointCount; ++k )
				if ( man.points[k].totalNormalImpulse > 0.0f )
					total += man.points[k].totalNormalImpulse;
		}
		if ( !( total > 0.0f ) )
			continue;
		if ( ignore && ( *ignore )( b3StoreBodyId( b3Shape_GetBody( aIsMine ? cd.shapeIdB : cd.shapeIdA ) ) ) )
			continue;
		ShapeImpulse s;
		s.shape = b3StoreShapeId( aIsMine ? cd.shapeIdA : cd.shapeIdB );
		s.impulse = total;
		out.push_back( s );
	}
	return static_cast<int>( out.size() );
}

int Box3DWorld::shapeKeysByHandle( BodyHandle h, std::vector<uint64_t>& out ) const
{
	out.clear();
	if ( !h )
		return 0;
	const int got = bodyShapes( b3LoadBodyId( h ), tShapes );
	if ( got <= 0 )
		return 0;
	out.resize( static_cast<size_t>( got ) );
	// bodyShapes lists the newest first.
	for ( int i = 0; i < got; ++i )
		out[static_cast<size_t>( got - 1 - i )] = b3StoreShapeId( tShapes[static_cast<size_t>( i )] );
	return got;
}

int Box3DWorld::getContactsByHandle( BodyHandle h, std::vector<ContactPoint>& out ) const
{
	out.clear();
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		const b3BodyId a = b3Shape_GetBody( cd.shapeIdA );
		const b3BodyId b = b3Shape_GetBody( cd.shapeIdB );
		const bool thisIsA = sameBody( a, id );
		const b3BodyId other = thisIsA ? b : a;
		const b3Pos centerA = b3Body_GetWorldCenter( a ); // anchors are relative to A's centre of mass
		for ( int m = 0; m < cd.manifoldCount; ++m )
		{
			const b3Manifold& man = cd.manifolds[m];
			for ( int k = 0; k < man.pointCount; ++k )
			{
				const b3ManifoldPoint& mp = man.points[k];
				if ( !( mp.totalNormalImpulse > 0.0f ) )
					continue;
				ContactPoint cp;
				cp.other = b3StoreBodyId( other );
				cp.pos[0] = static_cast<double>( centerA.x ) + static_cast<double>( mp.anchorA.x );
				cp.pos[1] = static_cast<double>( centerA.y ) + static_cast<double>( mp.anchorA.y );
				cp.pos[2] = static_cast<double>( centerA.z ) + static_cast<double>( mp.anchorA.z );
				const float sgn = thisIsA ? 1.0f : -1.0f; // the manifold normal points from A to B
				cp.normal[0] = sgn * man.normal.x;
				cp.normal[1] = sgn * man.normal.y;
				cp.normal[2] = sgn * man.normal.z;
				cp.impulse = mp.totalNormalImpulse;
				out.push_back( cp );
			}
		}
	}
	return static_cast<int>( out.size() );
}

int Box3DWorld::manifoldPointsByHandle( BodyHandle h, std::vector<ManifoldPointInfo>& out ) const
{
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	if ( !b3Body_IsValid( id ) )
		return 0;
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	const size_t before = out.size();
	void* const userData = b3Body_GetUserData( id );
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		const uint64_t contact = ( static_cast<uint64_t>( static_cast<uint32_t>( cd.contactId.index1 ) ) << 32 ) |
								 static_cast<uint64_t>( cd.contactId.generation );
		const b3BodyId a = b3Shape_GetBody( cd.shapeIdA );
		const b3BodyId b = b3Shape_GetBody( cd.shapeIdB );
		const bool thisIsA = sameBody( a, id );
		const b3BodyId other = thisIsA ? b : a;
		const b3Pos centerA = b3Body_GetWorldCenter( a ); // anchors are relative to A's centre of mass
		const float sgn = thisIsA ? 1.0f : -1.0f;		  // the manifold normal points from A to B
		ManifoldPointInfo info;
		info.body = h;
		info.other = b3StoreBodyId( other );
		info.shape = b3StoreShapeId( thisIsA ? cd.shapeIdA : cd.shapeIdB );
		info.otherShape = b3StoreShapeId( thisIsA ? cd.shapeIdB : cd.shapeIdA );
		info.userData = userData;
		info.otherUserData = b3Body_GetUserData( other );
		info.contact = contact;
		for ( int m = 0; m < cd.manifoldCount; ++m )
		{
			const b3Manifold& man = cd.manifolds[m];
			info.manifold = m;
			info.normal[0] = sgn * man.normal.x;
			info.normal[1] = sgn * man.normal.y;
			info.normal[2] = sgn * man.normal.z;
			for ( int k = 0; k < man.pointCount; ++k )
			{
				const b3ManifoldPoint& mp = man.points[k];
				info.pos[0] = static_cast<double>( centerA.x ) + static_cast<double>( mp.anchorA.x );
				info.pos[1] = static_cast<double>( centerA.y ) + static_cast<double>( mp.anchorA.y );
				info.pos[2] = static_cast<double>( centerA.z ) + static_cast<double>( mp.anchorA.z );
				info.separation = mp.separation;
				info.impulse = mp.totalNormalImpulse > 0.0f ? mp.totalNormalImpulse : 0.0f;
				info.triangle = mp.triangleIndex;
				info.feature = static_cast<int>( mp.triangleFeature );
				info.persisted = mp.persisted;
				out.push_back( info );
			}
		}
	}
	return static_cast<int>( out.size() - before );
}

void Box3DWorld::enableContactImpulseEvents( bool on )
{
	if ( isValid() )
		b3World_EnableContactImpulseEvents( myImpl->worldId, on );
}

namespace
{

void toContactImpulse( const b3ContactImpulseEvent& e, ContactImpulse& c )
{
	c.a = b3StoreBodyId( e.bodyIdA );
	c.b = b3StoreBodyId( e.bodyIdB );
	c.shapeA = b3StoreShapeId( e.shapeIdA );
	c.shapeB = b3StoreShapeId( e.shapeIdB );
	c.userDataA = e.userDataA;
	c.userDataB = e.userDataB;
	storePos( e.point, c.pos );
	storeVec3( e.normal, c.normal );
	c.impulse = e.impulse;
	c.awakeA = e.awakeA;
	c.awakeB = e.awakeB;
}

// getContactImpulseEventsFor's table of shape keys: a slot per key, hashed.
constexpr int kShapeSlotBits = 12;
constexpr size_t kShapeSlots = static_cast<size_t>( 1 ) << kShapeSlotBits;

size_t shapeSlot( uint64_t key )
{
	return static_cast<size_t>( ( key * 0x9E3779B97F4A7C15ull ) >> ( 64 - kShapeSlotBits ) );
}

} // namespace

int Box3DWorld::getContactImpulseEvents( std::vector<ContactImpulse>& out ) const
{
	if ( !isValid() )
	{
		out.clear();
		return 0;
	}
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	// Every element is overwritten below, so a vector of the right size is not
	// cleared first (it would be written twice).
	out.resize( static_cast<size_t>( ev.impulseCount ) );
	for ( int i = 0; i < ev.impulseCount; ++i )
		toContactImpulse( ev.impulseEvents[i], out[static_cast<size_t>( i )] );
	return ev.impulseCount;
}

int Box3DWorld::getContactImpulseEventsFor( const std::vector<HitContact>& hits,
											std::vector<ContactImpulse>& out ) const
{
	out.clear();
	if ( !isValid() || hits.empty() )
		return 0;
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	// The hits' shape pairs, each as (smaller key, larger key), sorted; and a bit
	// per shape key hashed into a small table, which turns nearly every other
	// point away with no search.
	thread_local std::vector<std::pair<uint64_t, uint64_t>> pairs;
	pairs.clear();
	pairs.reserve( hits.size() );
	uint64_t seen[kShapeSlots / 64] = {};
	const auto mark = [&seen]( uint64_t key ) { seen[shapeSlot( key ) >> 6] |= 1ull << ( shapeSlot( key ) & 63 ); };
	const auto marked = [&seen]( uint64_t key ) {
		return ( seen[shapeSlot( key ) >> 6] >> ( shapeSlot( key ) & 63 ) & 1ull ) != 0;
	};
	for ( const HitContact& h : hits )
	{
		pairs.emplace_back( std::min( h.shapeA, h.shapeB ), std::max( h.shapeA, h.shapeB ) );
		mark( h.shapeA );
		mark( h.shapeB );
	}
	std::sort( pairs.begin(), pairs.end() );
	pairs.erase( std::unique( pairs.begin(), pairs.end() ), pairs.end() );
	for ( int i = 0; i < ev.impulseCount; ++i )
	{
		const b3ContactImpulseEvent& e = ev.impulseEvents[i];
		const uint64_t a = b3StoreShapeId( e.shapeIdA );
		const uint64_t b = b3StoreShapeId( e.shapeIdB );
		if ( !marked( a ) || !marked( b ) ||
			 !std::binary_search( pairs.begin(), pairs.end(), std::make_pair( std::min( a, b ), std::max( a, b ) ) ) )
			continue;
		out.emplace_back();
		toContactImpulse( e, out.back() );
	}
	return static_cast<int>( out.size() );
}

int Box3DWorld::getContactImpulseSums( std::vector<ContactImpulseSum>& out ) const
{
	out.clear();
	if ( !isValid() )
		return 0;
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	out.reserve( static_cast<size_t>( ev.impulseCount ) / 2 + 1 );
	for ( int i = 0; i < ev.impulseCount; ++i )
	{
		const b3ContactImpulseEvent& e = ev.impulseEvents[i];
		if ( !( e.impulse > 0.0f ) )
			continue;
		const BodyHandle a = b3StoreBodyId( e.bodyIdA );
		const BodyHandle b = b3StoreBodyId( e.bodyIdB );
		if ( !out.empty() && out.back().a == a && out.back().b == b )
			out.back().impulse += e.impulse;
		else
			out.push_back( { a, b, e.impulse } );
	}
	return static_cast<int>( out.size() );
}

namespace
{

// One side of a touch event: its body, shape and user data, or zeros when the
// shape is gone (an end event may name one that was destroyed).
void touchSide( b3ShapeId shape, BodyHandle& body, uint64_t& key, void*& userData )
{
	if ( !b3Shape_IsValid( shape ) )
	{
		body = 0;
		key = 0;
		userData = nullptr;
		return;
	}
	const b3BodyId id = b3Shape_GetBody( shape );
	body = b3StoreBodyId( id );
	key = b3StoreShapeId( shape );
	userData = b3Body_GetUserData( id );
}

} // namespace

int Box3DWorld::getTouchEvents( std::vector<TouchEvent>& out, bool append ) const
{
	if ( !append )
		out.clear();
	if ( !isValid() )
		return 0;
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	const size_t before = out.size();
	out.reserve( before + static_cast<size_t>( ev.beginCount ) + static_cast<size_t>( ev.endCount ) );
	for ( int i = 0; i < ev.beginCount + ev.endCount; ++i )
	{
		const bool begin = i < ev.beginCount;
		const b3ShapeId sa = begin ? ev.beginEvents[i].shapeIdA : ev.endEvents[i - ev.beginCount].shapeIdA;
		const b3ShapeId sb = begin ? ev.beginEvents[i].shapeIdB : ev.endEvents[i - ev.beginCount].shapeIdB;
		TouchEvent t;
		t.begin = begin;
		touchSide( sa, t.a, t.shapeA, t.userDataA );
		touchSide( sb, t.b, t.shapeB, t.userDataB );
		if ( t.a || t.b )
			out.push_back( t );
	}
	return static_cast<int>( out.size() - before );
}

int Box3DWorld::touchingByHandle( BodyHandle h, std::vector<TouchingBody>& out ) const
{
	out.clear();
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	if ( !b3Body_IsValid( id ) )
		return 0;
	thread_local std::vector<b3ContactData> data;
	const int n = fetchContacts( id, data );
	out.reserve( static_cast<size_t>( n ) );
	for ( int i = 0; i < n; ++i )
	{
		const b3ContactData& cd = data[static_cast<size_t>( i )];
		const bool thisIsA = sameBody( b3Shape_GetBody( cd.shapeIdA ), id );
		const b3ShapeId mine = thisIsA ? cd.shapeIdA : cd.shapeIdB;
		const b3ShapeId theirs = thisIsA ? cd.shapeIdB : cd.shapeIdA;
		const b3BodyId other = b3Shape_GetBody( theirs );
		TouchingBody t;
		t.other = b3StoreBodyId( other );
		t.shape = b3StoreShapeId( mine );
		t.otherShape = b3StoreShapeId( theirs );
		t.otherUserData = b3Body_GetUserData( other );
		out.push_back( t );
	}
	return static_cast<int>( out.size() );
}

int Box3DWorld::getHitContacts( std::vector<HitContact>& out ) const
{
	out.clear();
	if ( !isValid() )
		return 0;
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	out.resize( static_cast<size_t>( ev.hitCount ) );
	for ( int i = 0; i < ev.hitCount; ++i )
	{
		const b3ContactHitEvent& e = ev.hitEvents[i];
		HitContact& h = out[static_cast<size_t>( i )];
		h.a = b3StoreBodyId( b3Shape_GetBody( e.shapeIdA ) );
		h.b = b3StoreBodyId( b3Shape_GetBody( e.shapeIdB ) );
		h.shapeA = b3StoreShapeId( e.shapeIdA );
		h.shapeB = b3StoreShapeId( e.shapeIdB );
		h.approachSpeed = e.approachSpeed;
	}
	return ev.hitCount;
}

void Box3DWorld::updateHitEvents( bool append )
{
	if ( !append )
		myImpl->hitPairs.clear();
	if ( !isValid() )
		return;
	const b3ContactEvents ev = b3World_GetContactEvents( myImpl->worldId );
	for ( int i = 0; i < ev.hitCount; ++i )
	{
		const BodyHandle a = b3StoreBodyId( b3Shape_GetBody( ev.hitEvents[i].shapeIdA ) );
		const BodyHandle b = b3StoreBodyId( b3Shape_GetBody( ev.hitEvents[i].shapeIdB ) );
		myImpl->hitPairs.emplace_back( std::min( a, b ), std::max( a, b ) );
	}
	// Sorted once per step (the vector keeps its capacity), so a lookup is a
	// binary search.
	std::sort( myImpl->hitPairs.begin(), myImpl->hitPairs.end() );
	myImpl->hitPairs.erase( std::unique( myImpl->hitPairs.begin(), myImpl->hitPairs.end() ), myImpl->hitPairs.end() );
}

bool Box3DWorld::hadHitEvent( BodyHandle a, BodyHandle b ) const
{
	return std::binary_search( myImpl->hitPairs.begin(), myImpl->hitPairs.end(),
							   std::make_pair( std::min( a, b ), std::max( a, b ) ) );
}

int Box3DWorld::getMoveEvents( std::vector<BodyMove>& out ) const
{
	if ( !isValid() )
	{
		out.clear();
		return 0;
	}
	const b3BodyEvents ev = b3World_GetBodyEvents( myImpl->worldId );
	// Every element is overwritten, so only resize (clear + resize would zero it
	// every step).
	if ( out.size() != static_cast<size_t>( ev.moveCount ) )
		out.resize( static_cast<size_t>( ev.moveCount ) );
	for ( int i = 0; i < ev.moveCount; ++i )
		toBodyMove( ev.moveEvents[i], out[static_cast<size_t>( i )] );
	return ev.moveCount;
}

} // namespace b3dop
