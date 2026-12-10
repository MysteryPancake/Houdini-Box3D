// Box3DGlueFilter.cpp
//
// No contacts inside a glue group, as in RBD Bullet Solver, where a glue
// cluster is one rigid body. Two pieces bonded to each other never collide
// (their weld says so); this keeps apart the rest of the group too: pieces on
// welds that are not bonded to each other. Each group has a
// number (Box3DWorld::setNoCollideGroups) that its largest part keeps when it
// splits, so only the smaller parts have their pairs looked for again. Static
// and kinematic pieces have no number and join nothing: two structures glued to
// one ground are on welds that bend, and must not pass through each other.
// While bonds are only added (sticky collisions landing), their numbers join in
// place and only the bodies whose number changed are given theirs.
#include "Box3DCompoundSync.h"
#include "Box3DJointSync.h"
#include "Box3DState.h"
#include "core/Box3DCompound.h"

#include <algorithm>
#include <utility>
#include <vector>

namespace
{

// Bonds only added since the last pass (no bond cut, no body added, removed or
// retyped, the world's list as it was left): each new bond between two dynamic
// pieces joins their numbers, the larger group keeping its own as the full pass
// would, and only the bodies whose number changed, and compounds without
// theirs, are given one. False when that does not hold: the full pass runs.
bool joinNoCollideGroups( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	if ( st.glueNoCollideCut != st.glueCutVersion || st.glueNoCollideBodyVersion != st.bodyVersion ||
		 st.glueNoCollideBonds > st.glueBonds.size() || st.glueNoCollideOf.size() > st.glueNodes.size() ||
		 w.noCollideBodyCount() != st.glueNoCollideBodies )
		return false;
	std::vector<int>& of = st.glueNoCollideOf;
	auto& members = st.glueNoCollideMembers;
	of.resize( st.glueNodes.size(), 0 );
	const auto dynamic = [&]( int n ) {
		return w.typeByHandle( st.glueNodes[static_cast<size_t>( n )].body ) == b3dop::BodySettings::Type::Dynamic;
	};
	std::vector<int> moved; // nodes whose number changed (some more than once)
	for ( size_t i = st.glueNoCollideBonds; i < st.glueBonds.size(); ++i )
	{
		int a = st.glueBondNodes[i].first, b = st.glueBondNodes[i].second;
		if ( st.glueBonds[i]->broken || a == b || !dynamic( a ) || !dynamic( b ) )
			continue;
		int na = of[static_cast<size_t>( a )], nb = of[static_cast<size_t>( b )];
		if ( na == nb && na > 0 )
			continue;
		if ( na == 0 && nb == 0 )
		{
			const int g = ++st.glueNoCollideLast;
			of[static_cast<size_t>( a )] = of[static_cast<size_t>( b )] = g;
			members[g] = { a, b };
			moved.push_back( a );
			moved.push_back( b );
			continue;
		}
		// A node alone (no number) counts one.
		const size_t sa = na ? members[na].size() : 1, sb = nb ? members[nb].size() : 1;
		if ( sa < sb || ( sa == sb && na == 0 ) )
		{
			std::swap( a, b );
			std::swap( na, nb );
		}
		std::vector<int>& into = members[na];
		if ( nb == 0 )
		{
			of[static_cast<size_t>( b )] = na;
			into.push_back( b );
			moved.push_back( b );
			continue;
		}
		const auto from = members.find( nb );
		for ( const int n : from->second )
		{
			of[static_cast<size_t>( n )] = na;
			into.push_back( n );
			moved.push_back( n );
		}
		members.erase( from );
	}
	st.glueNoCollideBonds = st.glueBonds.size();

	std::sort( moved.begin(), moved.end() );
	moved.erase( std::unique( moved.begin(), moved.end() ), moved.end() );
	std::vector<std::pair<b3dop::BodyHandle, int>> bodies;
	bodies.reserve( moved.size() );
	for ( const int n : moved )
		bodies.emplace_back( st.glueNodes[static_cast<size_t>( n )].body, of[static_cast<size_t>( n )] );
	// A compound's pieces are all of one group. A held one has no number: it never moves of its own.
	for ( const auto& c : st.compounds )
		for ( const Box3DCompoundMember& m : c->members )
		{
			const auto n = st.glueNodeOf.find( m.body );
			if ( c->holder || n == st.glueNodeOf.end() )
				continue;
			const int number = of[static_cast<size_t>( n->second )];
			if ( number > 0 && w.noCollideGroupByHandle( c->body ) != number )
				bodies.emplace_back( c->body, number );
			break;
		}
	w.updateNoCollideGroups( bodies );
	st.glueNoCollideBodies = w.noCollideBodyCount();
	return true;
}

} // namespace

void applyGlueNoCollide( Box3DSharedState& st, bool retyped )
{
	b3dop::Box3DWorld& w = st.world;
	// The same bonds, but a compound was made or its body replaced since: its
	// new body has no number yet.
	const bool bodiesKnown = w.noCollideBodyCount() == st.glueNoCollideBodies &&
							 std::all_of( st.compounds.begin(), st.compounds.end(), [&w]( const auto& c ) {
								 return c->holder || w.noCollideGroupByHandle( c->body ) != 0;
							 } );
	if ( !retyped && st.glueNoCollideKnown && bodiesKnown && st.glueNoCollideSignature == st.glueSignature &&
		 st.glueNoCollideNodes == st.glueNodes.size() )
		return;
	const bool joined = !retyped && st.glueNoCollideKnown && joinNoCollideGroups( st );
	st.glueNoCollideKnown = true;
	st.glueNoCollideSignature = st.glueSignature;
	st.glueNoCollideNodes = st.glueNodes.size();
	if ( joined )
		return;
	// What the full pass is for, so the next one can join in place.
	st.glueNoCollideCut = st.glueCutVersion;
	st.glueNoCollideBodyVersion = st.bodyVersion;
	st.glueNoCollideBonds = st.glueBonds.size();
	st.glueNoCollideOf.clear();
	st.glueNoCollideMembers.clear();
	if ( st.glueNodes.empty() && w.noCollideBodyCount() == 0 )
	{
		st.glueNoCollideBodies = 0;
		return;
	}

	std::vector<char> dynamic( st.glueNodes.size(), 0 );
	for ( size_t i = 0; i < dynamic.size(); ++i )
		dynamic[i] = w.typeByHandle( st.glueNodes[i].body ) == b3dop::BodySettings::Type::Dynamic;
	std::vector<b3dop::GlueBond> bonds = glueBondList( st, false, true );
	for ( b3dop::GlueBond& g : bonds )
		if ( g.a >= 0 && g.b >= 0 && !( dynamic[static_cast<size_t>( g.a )] && dynamic[static_cast<size_t>( g.b )] ) )
			g.a = g.b = -1;
	const std::vector<int> groups = b3dop::glueComponents( st.glueNodes.size(), bonds ).of;

	std::vector<int> previous( st.glueNodes.size(), 0 );
	for ( size_t i = 0; i < previous.size(); ++i )
		previous[i] = w.noCollideGroupByHandle( st.glueNodes[i].body );
	const std::vector<int> numbers = b3dop::stableGroupNumbers( groups, previous, st.glueNoCollideLast );
	st.glueNoCollideOf = numbers;
	for ( size_t i = 0; i < numbers.size(); ++i )
		if ( numbers[i] > 0 )
			st.glueNoCollideMembers[numbers[i]].push_back( static_cast<int>( i ) );

	std::vector<std::pair<b3dop::BodyHandle, int>> bodies;
	bodies.reserve( numbers.size() + st.compounds.size() );
	for ( size_t i = 0; i < numbers.size(); ++i )
		if ( numbers[i] > 0 )
			bodies.emplace_back( st.glueNodes[i].body, numbers[i] );
	// A compound's pieces are all of one group. A held one has no number: it never moves of its own.
	for ( const auto& c : st.compounds )
		for ( const Box3DCompoundMember& m : c->members )
		{
			const auto n = st.glueNodeOf.find( m.body );
			if ( c->holder || n == st.glueNodeOf.end() )
				continue;
			bodies.emplace_back( c->body, numbers[static_cast<size_t>( n->second )] );
			break;
		}
	w.setNoCollideGroups( bodies );
	st.glueNoCollideBodies = w.noCollideBodyCount();
}
