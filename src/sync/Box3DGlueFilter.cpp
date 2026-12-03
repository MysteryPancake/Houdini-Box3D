// Box3DGlueFilter.cpp
//
// No contacts inside a glue group, as in RBD Bullet Solver, where a glue
// cluster is one rigid body. Two pieces bonded to each other never collide
// (their weld says so); this keeps apart the rest of the group too: pieces on
// welds, and pieces held out of a compound against its body. Each group has a
// number (Box3DWorld::setNoCollideGroups) that its largest part keeps when it
// splits, so only the smaller parts have their pairs looked for again. Static
// and kinematic pieces have no number and join nothing: two structures glued to
// one ground are on welds that bend, and must not pass through each other.
#include "Box3DCompoundSync.h"
#include "Box3DJointSync.h"
#include "Box3DState.h"
#include "core/Box3DCompound.h"

#include <algorithm>
#include <utility>
#include <vector>

void applyGlueNoCollide( Box3DSharedState& st, bool retyped )
{
	b3dop::Box3DWorld& w = st.world;
	// The same bonds, but a compound was made or its body replaced since: its
	// new body has no number yet.
	const bool bodiesKnown = w.noCollideBodyCount() == st.glueNoCollideBodies &&
							 std::all_of( st.compounds.begin(), st.compounds.end(),
										  [&w]( const auto& c ) { return w.noCollideGroupByHandle( c->body ) != 0; } );
	if ( !retyped && st.glueNoCollideKnown && bodiesKnown && st.glueNoCollideSignature == st.glueSignature &&
		 st.glueNoCollideNodes == st.glueNodes.size() )
		return;
	st.glueNoCollideKnown = true;
	st.glueNoCollideSignature = st.glueSignature;
	st.glueNoCollideNodes = st.glueNodes.size();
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

	std::vector<std::pair<b3dop::BodyHandle, int>> bodies;
	bodies.reserve( numbers.size() + st.compounds.size() );
	for ( size_t i = 0; i < numbers.size(); ++i )
		if ( numbers[i] > 0 )
			bodies.emplace_back( st.glueNodes[i].body, numbers[i] );
	// A compound's pieces are all of one group.
	for ( const auto& c : st.compounds )
		for ( const Box3DCompoundMember& m : c->members )
		{
			const auto n = st.glueNodeOf.find( m.body );
			if ( n == st.glueNodeOf.end() )
				continue;
			bodies.emplace_back( c->body, numbers[static_cast<size_t>( n->second )] );
			break;
		}
	w.setNoCollideGroups( bodies );
	st.glueNoCollideBodies = w.noCollideBodyCount();
}
