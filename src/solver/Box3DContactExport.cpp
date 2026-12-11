// Box3DContactExport.cpp
//
// Export Contact Points: every manifold point of the last Box3D step, touching
// or speculative, as points in each object's kContactsDataName geometry, for
// the Box3D Solver SOP's Show Contact Points guide (debugging jitter and ghost
// collisions).
#include "solver/Box3DContactExport.h"

#include "solver/Box3DSolverInternal.h"
#include "solver/Box3DWholeObject.h"

#include <GA/GA_AIFTuple.h>
#include <GU/GU_Detail.h>
#include <SIM/SIM_GeometryCopy.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <unordered_map>
#include <vector>

namespace box3dsolver
{

namespace
{

// Which piece a side of a contact is: the body's own entry, or for a compound
// body (no entry of its own) the piece whose shape the point is on. A
// compound's shapes are indexed on its first lookup.
class PieceLookup
{
public:
	explicit PieceLookup( const Box3DSharedState& st )
		: myState( st )
	{
		for ( const auto& c : st.compounds )
			myCompounds[c->body].compound = c.get();
	}

	const Box3DBodyMirror* find( b3dop::BodyHandle body, void* userData, uint64_t shape )
	{
		if ( userData )
			return static_cast<const Box3DBodyMirror*>( userData );
		const auto it = myCompounds.find( body );
		if ( it == myCompounds.end() )
			return nullptr;
		Lookup& l = it->second;
		if ( !l.indexed )
		{
			l.indexed = true;
			myState.world.shapeKeysByHandle( body, myKeys );
			for ( const Box3DCompoundMember& m : l.compound->members )
				for ( int i = m.shapeFirst; i < m.shapeFirst + m.shapeCount; ++i )
					if ( static_cast<size_t>( i ) < myKeys.size() )
						l.pieceOfShape[myKeys[static_cast<size_t>( i )]] = m.entry;
		}
		const auto p = l.pieceOfShape.find( shape );
		return p == l.pieceOfShape.end() ? nullptr : p->second;
	}

	// The object a compound's contacts are written to: its first piece's.
	int objectOf( const Box3DCompound& c ) const
	{
		for ( const Box3DCompoundMember& m : c.members )
			if ( m.entry )
				return m.entry->objectId;
		return -1;
	}

private:
	struct Lookup
	{
		const Box3DCompound* compound = nullptr;
		bool indexed = false;
		std::unordered_map<uint64_t, const Box3DBodyMirror*> pieceOfShape;
	};
	const Box3DSharedState& myState;
	std::unordered_map<b3dop::BodyHandle, Lookup> myCompounds;
	std::vector<uint64_t> myKeys;
};

// The body's manifold points added to `out`, leaving out the contacts an
// earlier body already listed (each contact is written once, by the first of
// its bodies visited).
void gatherBody( const Box3DSharedState& st, b3dop::BodyHandle h,
				 std::unordered_map<uint64_t, b3dop::BodyHandle>& owner, std::vector<b3dop::ManifoldPointInfo>& scratch,
				 std::vector<b3dop::ManifoldPointInfo>& out )
{
	scratch.clear();
	st.world.manifoldPointsByHandle( h, scratch );
	for ( const b3dop::ManifoldPointInfo& p : scratch )
		if ( owner.emplace( p.contact, h ).first->second == h )
			out.push_back( p );
}

void writeContacts( GU_Detail& gdp, const std::vector<b3dop::ManifoldPointInfo>& points, PieceLookup& pieces )
{
	gdp.clearAndDestroy();
	// 64-bit P, as the world is double precision: points far from the origin
	// keep their place.
	GA_Attribute* pos = gdp.getP();
	if ( const GA_AIFTuple* tuple = pos->getAIFTuple() )
		if ( tuple->getStorage( pos ) != GA_STORE_REAL64 )
			tuple->setStorage( pos, GA_STORE_REAL64 );
	GA_RWHandleV3 normal( gdp.addNormalAttribute( GA_ATTRIB_POINT ) );
	GA_RWHandleF separation( gdp.addFloatTuple( GA_ATTRIB_POINT, "separation", 1 ) );
	GA_RWHandleF impulse( gdp.addFloatTuple( GA_ATTRIB_POINT, "impulse", 1 ) );
	GA_RWHandleI persisted( gdp.addIntTuple( GA_ATTRIB_POINT, "persisted", 1 ) );
	GA_RWHandleI manifold( gdp.addIntTuple( GA_ATTRIB_POINT, "manifold", 1 ) );
	GA_RWHandleI triangle( gdp.addIntTuple( GA_ATTRIB_POINT, "triangle", 1, GA_Defaults( -1 ) ) );
	GA_RWHandleI feature( gdp.addIntTuple( GA_ATTRIB_POINT, "feature", 1 ) );
	GA_RWHandleI piece( gdp.addIntTuple( GA_ATTRIB_POINT, "piece", 1, GA_Defaults( -1 ) ) );
	GA_RWHandleI otherObj( gdp.addIntTuple( GA_ATTRIB_POINT, "otherobjid", 1, GA_Defaults( -1 ) ) );
	GA_RWHandleI otherPiece( gdp.addIntTuple( GA_ATTRIB_POINT, "otherpiece", 1, GA_Defaults( -1 ) ) );
	if ( points.empty() )
		return;
	const GA_Offset start = gdp.appendPointBlock( static_cast<GA_Size>( points.size() ) );
	for ( size_t i = 0; i < points.size(); ++i )
	{
		const b3dop::ManifoldPointInfo& p = points[i];
		const GA_Offset off = start + static_cast<GA_Offset>( i );
		gdp.setPos3( off, UT_Vector3D( p.pos[0], p.pos[1], p.pos[2] ) );
		normal.set( off, UT_Vector3( p.normal[0], p.normal[1], p.normal[2] ) );
		separation.set( off, p.separation );
		impulse.set( off, p.impulse );
		persisted.set( off, p.persisted ? 1 : 0 );
		manifold.set( off, p.manifold );
		triangle.set( off, p.triangle );
		feature.set( off, p.feature );
		// A compound's piece, an agent's rig transform or the ground has no
		// point number of its own: -1.
		if ( const Box3DBodyMirror* self = pieces.find( p.body, p.userData, p.shape ) )
			piece.set( off, static_cast<int>( self->pointIndex ) );
		if ( const Box3DBodyMirror* other = pieces.find( p.other, p.otherUserData, p.otherShape ) )
		{
			otherObj.set( off, other->objectId );
			otherPiece.set( off, static_cast<int>( other->pointIndex ) );
		}
	}
}

// Takes the data off an object that has it.
void removeFrom( SIM_Object& obj )
{
	if ( obj.getConstNamedSubData( kContactsDataName ) )
		obj.removeNamedSubData( kContactsDataName );
}

} // namespace

void exportContactPoints( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	PieceLookup pieces( st );
	// Compound bodies by the object they are written to.
	std::unordered_map<int, std::vector<b3dop::BodyHandle>> compoundsOf;
	for ( const auto& c : st.compounds )
		if ( c->body )
			compoundsOf[pieces.objectOf( *c )].push_back( c->body );

	std::unordered_map<uint64_t, b3dop::BodyHandle> owner;
	std::vector<b3dop::ManifoldPointInfo> scratch, points;
	for ( int i = 0; i < objects.entries(); ++i )
	{
		SIM_Object* obj = objects( i );
		if ( !obj )
			continue;
		const auto sync = st.objectSync.find( obj->getObjectId() );
		if ( sync == st.objectSync.end() )
		{
			removeFrom( *obj ); // no bodies here: nothing it carries is current
			continue;
		}
		points.clear();
		// Only dynamic bodies are walked: every contact has one, so a static or
		// kinematic collider's contacts are written on the pieces touching it.
		const auto visit = [&]( const Box3DBodyMirror* e ) {
			if ( e && e->handle && e->dynamic() && !e->inCompound && st.isLive( *e ) )
				gatherBody( st, e->handle, owner, scratch, points );
		};
		if ( sync->second.wholeObject )
			visit( st.mirror.find( b3dop::makeBodyKey( obj->getObjectId(), kWholeObjectId ) ) );
		else
			for ( const Box3DBodyMirror* e : sync->second.bodies )
				visit( e );
		const auto comp = compoundsOf.find( obj->getObjectId() );
		if ( comp != compoundsOf.end() )
			for ( const b3dop::BodyHandle h : comp->second )
				gatherBody( st, h, owner, scratch, points );

		SIM_GeometryCopy* data = SIM_DATA_CREATE( *obj, kContactsDataName, SIM_GeometryCopy, SIM_DATA_RETURN_EXISTING );
		if ( !data )
			continue;
		SIM_GeometryAutoWriteLock lock( data );
		writeContacts( lock.getGdp(), points, pieces );
	}
}

void removeContactPoints( SIM_ObjectArray& objects )
{
	// Every object is looked at, not only those this state wrote to: a cached
	// frame the world was rebuilt from may carry the data too.
	for ( int i = 0; i < objects.entries(); ++i )
		if ( SIM_Object* obj = objects( i ) )
			removeFrom( *obj );
}

} // namespace box3dsolver
