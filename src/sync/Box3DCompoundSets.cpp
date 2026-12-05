// Box3DCompoundSets.cpp
//
// The glue components kept between frames (Box3DGlueSets): bonds that are only
// added join their sets in place, so a frame of new bonds (sticky collisions
// landing) looks at the joins and not at the whole glue graph. A set that can
// never be one compound (it holds a static piece, say) stays so whatever joins
// it, which is what lets a join into it end there.
#include "Box3DCompoundInternal.h"
#include "Box3DState.h"

#include <algorithm>
#include <cstddef>
#include <vector>

using namespace compoundsync;

namespace
{

int newSet( Box3DGlueSets& s )
{
	if ( !s.unused.empty() )
	{
		const int id = s.unused.back();
		s.unused.pop_back();
		return id;
	}
	s.sets.emplace_back();
	return static_cast<int>( s.sets.size() - 1 );
}

// A node of set `id` that is still in it (-1: none).
int liveNode( const Box3DGlueSets& s, int id )
{
	for ( const int n : s.sets[static_cast<size_t>( id )].nodes )
		if ( s.of[static_cast<size_t>( n )] == id )
			return n;
	return -1;
}

// Takes `node` out of its set: an emptied set is free to reuse, and one that
// holds many nodes that left is compacted.
void leaveSet( Box3DGlueSets& s, int node )
{
	const int id = s.of[static_cast<size_t>( node )];
	if ( id < 0 )
		return;
	s.of[static_cast<size_t>( node )] = -1;
	Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
	if ( --set.size == 0 )
	{
		set = Box3DGlueSet();
		s.unused.push_back( id );
		return;
	}
	if ( set.lead == node )
		set.lead = liveNode( s, id );
	if ( set.nodes.size() > 2 * set.size + 16 )
		set.nodes.erase( std::remove_if( set.nodes.begin(), set.nodes.end(),
										 [&s, id]( int n ) { return s.of[static_cast<size_t>( n )] != id; } ),
						 set.nodes.end() );
}

void addToSet( Box3DGlueSets& s, int id, int node )
{
	s.of[static_cast<size_t>( node )] = id;
	Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
	set.nodes.push_back( node );
	++set.size;
}

// The set of `node`, a new one of its own if it has none (a node added since).
int ensureSet( Box3DSharedState& st, int node )
{
	Box3DGlueSets& s = st.glueSets;
	if ( s.of[static_cast<size_t>( node )] >= 0 )
		return s.of[static_cast<size_t>( node )];
	const int id = newSet( s );
	addToSet( s, id, node );
	Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
	set.blocked = !compoundPiece( st, node );
	set.lead = set.blocked ? -1 : node;
	return id;
}

// Joins the sets of `a` and `b`, the larger taking in the smaller: the set they
// are in if that changed anything, else -1. The two can be one compound only if
// both could and their pieces are alike.
int joinSets( Box3DSharedState& st, int a, int b )
{
	Box3DGlueSets& s = st.glueSets;
	int big = ensureSet( st, a ), small = ensureSet( st, b );
	if ( big == small )
		return -1;
	if ( s.sets[static_cast<size_t>( big )].size < s.sets[static_cast<size_t>( small )].size )
		std::swap( big, small );
	Box3DGlueSet& into = s.sets[static_cast<size_t>( big )];
	Box3DGlueSet& from = s.sets[static_cast<size_t>( small )];
	bool blocked = into.blocked || from.blocked || into.lead < 0 || from.lead < 0;
	if ( !blocked )
	{
		const Box3DBodyMirror* ea = compoundPiece( st, into.lead );
		const Box3DBodyMirror* eb = compoundPiece( st, from.lead );
		blocked = !ea || !eb || !sameBodyLevel( ea->props, eb->props );
	}
	for ( const int n : from.nodes )
		if ( s.of[static_cast<size_t>( n )] == small )
		{
			s.of[static_cast<size_t>( n )] = big;
			into.nodes.push_back( n );
			++into.size;
		}
	into.blocked = blocked;
	from = Box3DGlueSet();
	s.unused.push_back( small );
	return big;
}

} // namespace

namespace compoundsync
{

Box3DBodyMirror* compoundPiece( Box3DSharedState& st, int node )
{
	const BodyHandle h = st.glueNodes[static_cast<size_t>( node )].body;
	Box3DBodyMirror* e = static_cast<Box3DBodyMirror*>( st.world.bodyUserDataByHandle( h ) );
	if ( !e || e->handle != h || e->wholeObject || !st.isLive( *e ) || !eligible( *e ) || st.tiedBodies.count( h ) )
		return nullptr;
	return e;
}

void resetGlueSets( Box3DSharedState& st, const std::vector<int>& of, int count, const std::vector<char>& blocked,
					const std::vector<int>& leads )
{
	Box3DGlueSets& s = st.glueSets;
	s.of.assign( of.size(), -1 );
	s.sets.assign( static_cast<size_t>( count ), Box3DGlueSet() );
	s.unused.clear();
	for ( size_t i = 0; i < of.size(); ++i )
		if ( of[i] >= 0 )
			addToSet( s, of[i], static_cast<int>( i ) );
	for ( size_t g = 0; g < s.sets.size(); ++g )
	{
		s.sets[g].blocked = blocked[g] != 0;
		s.sets[g].lead = blocked[g] ? -1 : leads[g];
		if ( s.sets[g].size == 0 )
			s.unused.push_back( static_cast<int>( g ) );
	}
	s.known = true;
	noteGlueSetsCurrent( st );
}

void setGlueSet( Box3DSharedState& st, const std::vector<int>& nodes, bool blocked, int lead )
{
	Box3DGlueSets& s = st.glueSets;
	if ( !s.known || nodes.empty() )
		return;
	if ( s.of.size() < st.glueNodes.size() )
		s.of.resize( st.glueNodes.size(), -1 );
	const int id = newSet( s );
	for ( const int n : nodes )
		if ( s.of[static_cast<size_t>( n )] != id )
		{
			leaveSet( s, n );
			addToSet( s, id, n );
		}
	Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
	set.blocked = blocked || lead < 0;
	set.lead = set.blocked ? -1 : lead;
}

void noteGlueSetsCurrent( Box3DSharedState& st )
{
	st.glueSets.bonds = st.glueBonds.size();
	st.glueSets.cut = st.glueCutVersion;
}

bool onlyBondsAdded( const Box3DSharedState& st )
{
	const Box3DGlueSets& s = st.glueSets;
	return s.known && st.glueGrown && s.cut == st.glueCutVersion && s.bonds <= st.glueBonds.size() &&
		   s.of.size() <= st.glueNodes.size() && !st.groupsRecheck && st.bodyVersion == st.groupsBodyVersion &&
		   st.tiedKnown;
}

void joinAddedBonds( Box3DSharedState& st, std::vector<int>& seeds, bool& membership )
{
	Box3DGlueSets& s = st.glueSets;
	s.of.resize( st.glueNodes.size(), -1 );
	std::vector<int> changed; // sets that changed (some emptied by a later join)
	for ( size_t i = s.bonds; i < st.glueBonds.size(); ++i )
	{
		const int id = joinSets( st, st.glueBondNodes[i].first, st.glueBondNodes[i].second );
		if ( id >= 0 )
			changed.push_back( id );
	}
	// Pieces now on a joint that is not a bond (addGlueBonds touched their nodes
	// and put their bodies in tiedBodies): a set that holds one cannot be a
	// compound.
	for ( const int n : st.glueTouched )
	{
		const int id = ensureSet( st, n );
		Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
		if ( !set.blocked && st.tiedBodies.count( st.glueNodes[static_cast<size_t>( n )].body ) )
		{
			set.blocked = true;
			set.lead = -1;
			changed.push_back( id );
		}
	}
	noteGlueSetsCurrent( st );

	std::sort( changed.begin(), changed.end() );
	changed.erase( std::unique( changed.begin(), changed.end() ), changed.end() );
	bool anyBlocked = false;
	for ( const int id : changed )
	{
		const Box3DGlueSet& set = s.sets[static_cast<size_t>( id )];
		if ( set.size == 0 )
			continue;
		if ( set.blocked )
			anyBlocked = true;
		else if ( set.size >= 2 )
			seeds.push_back( liveNode( s, id ) );
	}
	std::sort( seeds.begin(), seeds.end() ); // by node, not by the sets' history
	if ( !anyBlocked )
		return;

	// A compound covers the whole of a set that could be one: if that set is now
	// blocked, the compound goes.
	std::vector<int> affectedNodes;
	for ( size_t i = 0; i < st.compounds.size(); )
	{
		Box3DCompound& c = *st.compounds[i];
		int id = -1;
		for ( const Box3DCompoundMember& m : c.members )
		{
			const auto n = st.glueNodeOf.find( m.body );
			if ( n != st.glueNodeOf.end() )
			{
				id = s.of[static_cast<size_t>( n->second )];
				break;
			}
		}
		if ( id < 0 || !s.sets[static_cast<size_t>( id )].blocked )
		{
			++i;
			continue;
		}
		for ( const Box3DCompoundMember& m : c.members )
		{
			const auto n = st.glueNodeOf.find( m.body );
			if ( n != st.glueNodeOf.end() )
				affectedNodes.push_back( n->second );
		}
		dissolve( st, c );
		st.compounds.erase( st.compounds.begin() + static_cast<std::ptrdiff_t>( i ) );
		membership = true;
	}
	if ( !affectedNodes.empty() )
		markCompoundBonds( st, &affectedNodes );
}

} // namespace compoundsync
