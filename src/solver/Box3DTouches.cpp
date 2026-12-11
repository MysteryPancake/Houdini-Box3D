// Box3DTouches.cpp
//
// After the step: Add Touch Data, what each piece touches written on its point as `touchcount`, `touchids`,
// `touchbegan` and `touchended`.
#include "solver/Box3DTouches.h"

#include "dop/SIM_SolverBox3D.h"
#include "solver/Box3DPointWrite.h"
#include "solver/Box3DPostStep.h"
#include "solver/Box3DSolverInternal.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>

namespace box3dsolver
{

namespace
{

using Ids = std::vector<int>;

// The `id` a piece is known by in `touchids`, -1 for what is no piece (the ground, a collider).
constexpr int kNotAPiece = -1;

void sortUnique( Ids& v )
{
	std::sort( v.begin(), v.end() );
	v.erase( std::unique( v.begin(), v.end() ), v.end() );
}

// a - b, and the ids in both (all sorted).
Ids setDifference( const Ids& a, const Ids& b )
{
	Ids out;
	std::set_difference( a.begin(), a.end(), b.begin(), b.end(), std::back_inserter( out ) );
	return out;
}

Ids setIntersection( const Ids& a, const Ids& b )
{
	Ids out;
	std::set_intersection( a.begin(), a.end(), b.begin(), b.end(), std::back_inserter( out ) );
	return out;
}

Ids setUnion( const Ids& a, const Ids& b )
{
	Ids out;
	std::set_union( a.begin(), a.end(), b.begin(), b.end(), std::back_inserter( out ) );
	return out;
}

uint64_t pieceKey( const Box3DBodyMirror& m )
{
	return b3dop::makeBodyKey( m.objectId, m.pointId );
}

// Which piece a body, or one shape of it, is: the body's user data, else (a glued compound has none) the piece
// whose shape it is. A compound's shapes are indexed once, on its first use.
class PieceResolver
{
public:
	explicit PieceResolver( Box3DSharedState& st )
		: myState( st )
	{
	}

	Box3DBodyMirror* piece( b3dop::BodyHandle body, uint64_t shape, void* userData )
	{
		if ( userData )
		{
			Box3DBodyMirror* m = static_cast<Box3DBodyMirror*>( userData );
			return myState.isLive( *m ) ? m : nullptr;
		}
		const Compound* c = compound( body );
		if ( !c )
			return nullptr;
		const auto it = std::lower_bound( c->pieceOfShape.begin(), c->pieceOfShape.end(), shape,
										  []( const auto& e, uint64_t k ) { return e.first < k; } );
		return it == c->pieceOfShape.end() || it->first != shape ? nullptr : it->second;
	}

	// The compound whose body this is, or null.
	struct Compound
	{
		const Box3DCompound* compound = nullptr;
		bool built = false;
		std::vector<std::pair<uint64_t, Box3DBodyMirror*>> pieceOfShape; // sorted by shape key
	};
	const Compound* compound( b3dop::BodyHandle body )
	{
		if ( myState.compound.list.empty() || !body )
			return nullptr;
		if ( !myBuilt )
		{
			myBuilt = true;
			for ( const auto& c : myState.compound.list )
				myCompounds[c->body].compound = c.get();
		}
		const auto it = myCompounds.find( body );
		if ( it == myCompounds.end() )
			return nullptr;
		Compound& c = it->second;
		if ( !c.built )
		{
			c.built = true;
			myState.world.shapeKeys( body, myKeys );
			for ( const Box3DCompoundMember& m : c.compound->members )
				for ( int i = m.shapeFirst; i < m.shapeFirst + m.shapeCount; ++i )
					if ( m.entry && static_cast<size_t>( i ) < myKeys.size() )
						c.pieceOfShape.emplace_back( myKeys[static_cast<size_t>( i )], m.entry );
			std::sort( c.pieceOfShape.begin(), c.pieceOfShape.end() );
		}
		return &c;
	}

	// The `id` of what the other side of a contact is.
	int otherId( const b3dop::TouchingBody& t )
	{
		const Box3DBodyMirror* m = piece( t.other, t.otherShape, t.otherUserData );
		return m ? static_cast<int>( m->pointId ) : kNotAPiece;
	}

private:
	Box3DSharedState& myState;
	bool myBuilt = false;
	std::unordered_map<b3dop::BodyHandle, Compound> myCompounds;
	std::vector<uint64_t> myKeys;
};

// What one piece touches this frame and what Box3D's events said of it.
struct TouchItem
{
	int objectId = 0;
	Box3DBodyMirror* entry = nullptr;
	GA_Offset off = GA_INVALID_OFFSET;
	Ids cur;
	bool processed = false;
};

// The ids a piece's begin and end events named this frame.
struct TouchEventIds
{
	Ids began, ended;
};

void readIds( const GA_RWHandleIA& h, GA_Offset off, Ids& out )
{
	out.clear();
	if ( !h.isValid() )
		return;
	UT_Int32Array a;
	h.get( off, a );
	for ( exint i = 0; i < a.entries(); ++i )
		out.push_back( a( i ) );
	sortUnique( out );
}

void writeIds( const GA_RWHandleIA& h, GA_Offset off, const Ids& v )
{
	UT_Int32Array a;
	for ( const int id : v )
		a.append( id );
	h.set( off, a );
}

GA_RWHandleIA ensureArray( GU_Detail* gdp, const char* name )
{
	if ( !gdp->findPointAttribute( name ) )
		gdp->addIntArray( GA_ATTRIB_POINT, name, 1 );
	return GA_RWHandleIA( gdp, GA_ATTRIB_POINT, name );
}

// The objects whose Geometry is written, and the attributes the solver made on
// them.
SIM_GeometryCopy* touchGeometry( Box3DSharedState& st, SIM_ObjectArray& objects, int objectId, SIM_Object*& obj )
{
	obj = box3dObjectById( objects, objectId );
	return obj ? box3dWritableGeometry( *obj, SIM_GEOMETRY_DATANAME ) : nullptr;
}

// An object that no longer asks: its attributes go.
void removeTouchData( Box3DSharedState& st, SIM_ObjectArray& objects, int objectId )
{
	SIM_Object* obj = nullptr;
	SIM_GeometryCopy* geo = touchGeometry( st, objects, objectId, obj );
	if ( !geo )
		return;
	{
		SIM_GeometryAutoWriteLock lock( geo );
		GU_Detail* gdp = &lock.getGdp();
		for ( const char* name : { kTouchCountName, kTouchIdsName, kTouchBeganName, kTouchEndedName } )
			gdp->destroyAttribute( GA_ATTRIB_POINT, name );
	}
	noteOwnWrite( st, *obj );
}

// Pieces that ask and have no state yet get one (and are looked at), and the
// states of pieces that are gone or no longer ask are dropped. Only done when
// the bodies or the asking objects changed.
void refreshTouchStates( Box3DSharedState& st, const Ids& tracked )
{
	if ( st.touch.bodyVersion == st.bodyVersion && st.touch.tracked == tracked )
		return;
	for ( auto it = st.touch.states.begin(); it != st.touch.states.end(); )
	{
		const Box3DBodyMirror* m = st.mirror.find( it->first );
		if ( m && st.isLive( *m ) && std::binary_search( tracked.begin(), tracked.end(), m->objectId ) )
			++it;
		else
			it = st.touch.states.erase( it );
	}
	for ( const int objectId : tracked )
		for ( Box3DBodyMirror* m : st.objectSync[objectId].bodies )
		{
			if ( !m || m->pointOff < 0 || m->agentBody || !st.isLive( *m ) )
				continue;
			if ( st.touch.states.try_emplace( pieceKey( *m ) ).second )
				st.touch.fresh.push_back( pieceKey( *m ) );
		}
	st.touch.bodyVersion = st.bodyVersion;
	st.touch.tracked = tracked;
}

} // namespace

// Add Touch Data. Box3D makes a begin or end touch event whenever a contact starts or stops touching (every
// shape asks for them: a push per change). They say which bodies changed, and those bodies' touching contacts are
// then read as they are, so the written sets are always what Box3D has now: a rebuilt world, a body deleted while
// touching or an object switched on in the middle of a run need no special case. The events also give the
// pairs that began and ended inside one frame (Substeps), which the sets alone do not show.
//
// Per piece, with `prev` what it touched at the end of the last frame (read from its point the first time, so a
// reloaded scene carries on): touchids = now, touchbegan = now - prev and the pairs that did both in the frame,
// touchended = prev - now and the same pairs. A piece with nothing new is not written.
bool wantsTouches( const Box3DSharedState& st )
{
	return std::any_of( st.objectSync.begin(), st.objectSync.end(), [&]( const auto& kv ) {
		return kv.second.visited == st.syncStamp && kv.second.touchEvents && !kv.second.wholeObject;
	} );
}

void collectTouches( Box3DSharedState& st )
{
	if ( wantsTouches( st ) )
		st.world.getTouchEvents( st.touch.events, true );
}

void recordTouches( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	Ids tracked;
	for ( const auto& [objectId, os] : st.objectSync )
		if ( os.visited == st.syncStamp && os.touchEvents && !os.wholeObject )
			tracked.push_back( objectId );
	std::sort( tracked.begin(), tracked.end() );

	// Objects that had the attributes and no longer ask.
	for ( const int id : st.touch.tracked )
		if ( !std::binary_search( tracked.begin(), tracked.end(), id ) )
			removeTouchData( st, objects, id );
	if ( tracked.empty() )
	{
		st.touch.states.clear();
		st.touch.fresh.clear();
		st.touch.transient.clear();
		st.touch.tracked.clear();
		st.touch.events.clear();
		st.touch.bodyVersion = ~static_cast<uint64_t>( 0 );
		return;
	}
	refreshTouchStates( st, tracked );

	PieceResolver res( st );
	const auto stateOf = [&]( const Box3DBodyMirror& m ) -> Box3DPieceTouches* {
		const auto it = st.touch.states.find( pieceKey( m ) );
		return it == st.touch.states.end() ? nullptr : &it->second;
	};

	// What the events said, per piece that asks.
	std::unordered_map<uint64_t, TouchEventIds> eventIds;
	std::unordered_set<b3dop::BodyHandle> dirty;
	for ( const b3dop::TouchEvent& ev : st.touch.events )
	{
		const Box3DBodyMirror* a = res.piece( ev.a, ev.shapeA, ev.userDataA );
		const Box3DBodyMirror* b = res.piece( ev.b, ev.shapeB, ev.userDataB );
		if ( ev.a )
			dirty.insert( ev.a );
		if ( ev.b )
			dirty.insert( ev.b );
		// A begin whose shape is gone already: a contact collideMarked made, then destroyed by a Glue break before the
		// step. It names no piece, so it is dropped; the bodies' touching contacts say what they touch now.
		if ( ev.begin && ( !ev.a || !ev.b ) )
			continue;
		const int idA = a ? static_cast<int>( a->pointId ) : kNotAPiece;
		const int idB = b ? static_cast<int>( b->pointId ) : kNotAPiece;
		if ( a && stateOf( *a ) )
		{
			TouchEventIds& e = eventIds[pieceKey( *a )];
			( ev.begin ? e.began : e.ended ).push_back( idB );
		}
		if ( b && stateOf( *b ) )
		{
			TouchEventIds& e = eventIds[pieceKey( *b )];
			( ev.begin ? e.began : e.ended ).push_back( idA );
		}
	}
	st.touch.events.clear();

	// The bodies to read: those of the events, and those of pieces not written yet. A glued piece is read through
	// its compound's body.
	std::vector<TouchItem> work;
	std::unordered_set<uint64_t> inWork;
	const std::unordered_set<uint64_t> freshKeys( st.touch.fresh.begin(), st.touch.fresh.end() );
	for ( const uint64_t key : st.touch.fresh )
	{
		Box3DBodyMirror* m = st.mirror.find( key );
		if ( !m || !st.isLive( *m ) )
			continue;
		b3dop::BodyHandle body = m->handle;
		if ( m->inCompound )
		{
			const auto c = st.compound.placeOf.find( m->handle );
			if ( c != st.compound.placeOf.end() )
				body = c->second.compound->body;
		}
		if ( body )
			dirty.insert( body );
		else
		{
			work.push_back( { m->objectId, m, GA_INVALID_OFFSET, {}, false } ); // no body: touches nothing
			inWork.insert( key );
		}
	}

	std::vector<b3dop::TouchingBody> touching;
	std::unordered_map<Box3DBodyMirror*, Ids> byPiece;
	for ( const b3dop::BodyHandle body : dirty )
	{
		st.world.touching( body, touching );
		if ( void* userData = st.world.bodyUserData( body ) )
		{
			Box3DBodyMirror* m = static_cast<Box3DBodyMirror*>( userData );
			// A glued piece's own body is disabled: it is read through its compound's body below.
			if ( m->inCompound || !st.isLive( *m ) || !stateOf( *m ) || !inWork.insert( pieceKey( *m ) ).second )
				continue;
			TouchItem item;
			item.objectId = m->objectId;
			item.entry = m;
			for ( const b3dop::TouchingBody& t : touching )
				item.cur.push_back( res.otherId( t ) );
			sortUnique( item.cur );
			work.push_back( std::move( item ) );
		}
		else if ( const PieceResolver::Compound* c = res.compound( body ) )
		{
			byPiece.clear();
			for ( const b3dop::TouchingBody& t : touching )
				if ( Box3DBodyMirror* owner = res.piece( body, t.shape, nullptr ) )
					byPiece[owner].push_back( res.otherId( t ) );
			for ( const Box3DCompoundMember& member : c->compound->members )
			{
				Box3DBodyMirror* m = member.entry;
				if ( !m || !st.isLive( *m ) || !stateOf( *m ) || !inWork.insert( pieceKey( *m ) ).second )
					continue;
				TouchItem item;
				item.objectId = m->objectId;
				item.entry = m;
				const auto got = byPiece.find( m );
				if ( got != byPiece.end() )
					item.cur = std::move( got->second );
				sortUnique( item.cur );
				work.push_back( std::move( item ) );
			}
		}
	}
	// The pieces whose began / ended lists are cleared now.
	for ( const uint64_t key : st.touch.transient )
	{
		Box3DBodyMirror* m = st.mirror.find( key );
		Box3DPieceTouches* state = m && st.isLive( *m ) ? stateOf( *m ) : nullptr;
		if ( state && inWork.insert( key ).second )
			work.push_back( { m->objectId, m, GA_INVALID_OFFSET, state->now, false } );
	}

	// Write them, an object at a time.
	forEachObjectRun( work, [&]( size_t begin, size_t end ) {
		SIM_Object* obj = nullptr;
		SIM_GeometryCopy* geo = touchGeometry( st, objects, work[begin].objectId, obj );
		if ( !geo )
			return;
		bool wrote = false;
		{
			SIM_GeometryAutoWriteLock lock( geo );
			GU_Detail* gdp = &lock.getGdp();
			const bool had = gdp->findPointAttribute( kTouchIdsName ) != nullptr;
			// Adding the attributes changes the geometry: an own write even if no point is written.
			wrote = !had || !gdp->findPointAttribute( kTouchCountName ) ||
					!gdp->findPointAttribute( kTouchBeganName ) || !gdp->findPointAttribute( kTouchEndedName );
			if ( !gdp->findPointAttribute( kTouchCountName ) )
				gdp->addIntTuple( GA_ATTRIB_POINT, kTouchCountName, 1, GA_Defaults( 0 ) );
			const GA_RWHandleIA idsH = ensureArray( gdp, kTouchIdsName );
			const GA_RWHandleIA beganH = ensureArray( gdp, kTouchBeganName );
			const GA_RWHandleIA endedH = ensureArray( gdp, kTouchEndedName );
			GA_RWHandleI countH( gdp, GA_ATTRIB_POINT, kTouchCountName );
			if ( !idsH.isValid() || !beganH.isValid() || !endedH.isValid() || !countH.isValid() )
				return;
			const PointAttrs a( gdp );
			resolvePointOffsets( gdp, a, work, begin, end );
			Ids prev, began, ended, cycled;
			for ( size_t k = begin; k < end; ++k )
			{
				TouchItem& item = work[k];
				if ( item.off == GA_INVALID_OFFSET )
					continue;
				Box3DPieceTouches* state = stateOf( *item.entry );
				if ( !state )
					continue;
				if ( state->fresh )
					readIds( idsH, item.off, prev );
				else
					prev = state->now;
				// Pairs that began and stopped again inside the frame.
				cycled.clear();
				const auto ev = eventIds.find( pieceKey( *item.entry ) );
				if ( ev != eventIds.end() )
				{
					sortUnique( ev->second.began );
					sortUnique( ev->second.ended );
					cycled = setIntersection( ev->second.began, ev->second.ended );
				}
				began = setUnion( setDifference( item.cur, prev ), cycled );
				ended = setUnion( setDifference( prev, item.cur ), cycled );
				const bool changed =
					item.cur != prev || !began.empty() || !ended.empty() || state->transient || ( state->fresh && had );
				if ( changed )
				{
					countH.set( item.off, static_cast<int>( item.cur.size() ) );
					writeIds( idsH, item.off, item.cur );
					writeIds( beganH, item.off, began );
					writeIds( endedH, item.off, ended );
					wrote = true;
				}
				state->now = item.cur;
				state->fresh = false;
				state->transient = !began.empty() || !ended.empty();
				item.processed = true;
			}
			if ( wrote )
			{
				countH.getAttribute()->bumpDataId();
				idsH.getAttribute()->bumpDataId();
				beganH.getAttribute()->bumpDataId();
				endedH.getAttribute()->bumpDataId();
			}
		}
		if ( wrote )
			noteOwnWrite( st, *obj );
	} );

	// What is still not written, and what has lists to clear next frame.
	std::vector<uint64_t> fresh, transient;
	for ( const TouchItem& item : work )
	{
		const Box3DPieceTouches* state = stateOf( *item.entry );
		if ( !state )
			continue;
		if ( state->fresh )
			fresh.push_back( pieceKey( *item.entry ) );
		if ( state->transient )
			transient.push_back( pieceKey( *item.entry ) );
	}
	for ( const uint64_t key : freshKeys )
	{
		const auto it = st.touch.states.find( key );
		if ( !inWork.count( key ) && it != st.touch.states.end() && it->second.fresh )
			fresh.push_back( key );
	}
	st.touch.fresh.swap( fresh );
	st.touch.transient.swap( transient );
}

} // namespace box3dsolver
