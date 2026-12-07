// Box3DJointThresholds.cpp
//
// The Box3D Solver SOP's Break Thresholds, tested after each step on the
// readings the write-back put on the constraint primitives, as RBD Bullet
// Solver's break wrangle (Force excepted, see the asset's b3d_solver_breaks.py).
// The asset writes its entries as a dictionary array detail attribute
// (kBreakEntries) on the constraints it gives the Constraint Network DOP; each
// step the solver reads it from that SOP, found through the node that made the
// network's geometry, so an animated entry applies at the step's time.
// applyThresholdBreaks (Box3DJointBreak.cpp) breaks what this finds.
#include "Box3DJointNetwork.h"
#include "Box3DState.h"
#include "core/Box3DBreakRules.h"

#include <GA/GA_Handle.h>
#include <GOP/GOP_Manager.h>
#include <GU/GU_Detail.h>
#include <GU/GU_DetailHandle.h>
#include <OP/OP_Context.h>
#include <OP/OP_Node.h>
#include <SOP/SOP_Node.h>
#include <UT/UT_Options.h>
#include <UT/UT_String.h>
#include <UT/UT_StringHolder.h>
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace
{

double optionNumber( const UT_Options& o, const char* name, double fallback )
{
	fpreal64 f = 0.0;
	if ( o.importOption( name, f ) )
		return f;
	int64 i = 0;
	if ( o.importOption( name, i ) )
		return static_cast<double>( i );
	return fallback;
}

bool optionFlag( const UT_Options& o, const char* name )
{
	return optionNumber( o, name, 0.0 ) != 0.0;
}

std::string optionString( const UT_Options& o, const char* name )
{
	UT_StringHolder s;
	return o.importOption( name, s ) ? s.toStdString() : std::string();
}

// One entry from its dictionary: the asset's keys (b3d_solver_breaks.py's
// ENTRY_VEX), its thresholds as `use_<reading>`, `<reading>`, `var_<reading>`,
// `attrib_<reading>` and `update_<reading>`.
b3dop::BreakRule readRule( const UT_Options& o )
{
	b3dop::BreakRule r;
	r.names = optionString( o, "names" );
	r.group = optionString( o, "group" );
	r.switchToNext = optionFlag( o, "mode" );
	r.useAtFrame = optionFlag( o, "useatframe" );
	r.atFrame = optionNumber( o, "atframe", 0.0 );
	r.useFromFrame = optionFlag( o, "usefromframe" );
	r.fromFrame = optionNumber( o, "fromframe", 0.0 );
	for ( int k = 0; k < b3dop::kBreakReadings; ++k )
	{
		const std::string key = b3dop::kBreakReadingNames[k];
		b3dop::BreakThreshold& t = r.thresholds[k];
		t.use = optionFlag( o, ( "use_" + key ).c_str() );
		t.value = static_cast<float>( optionNumber( o, key.c_str(), 0.0 ) );
		t.variance = static_cast<float>( optionNumber( o, ( "var_" + key ).c_str(), -1.0 ) );
		t.attrib = optionString( o, ( "attrib_" + key ).c_str() );
		t.update = optionFlag( o, ( "update_" + key ).c_str() );
	}
	return r;
}

// The SOP whose geometry the network was made from, cooked at `time`: the SOP
// Path of the node that made it (a Constraint Network DOP's SOP import).
GU_DetailHandle networkSourceGeometry( int creatorId, double time )
{
	OP_Node* creator = creatorId >= 0 ? OP_Node::lookupNode( creatorId ) : nullptr;
	if ( !creator || !creator->getParmList() || !creator->getParmList()->getParmPtr( "soppath" ) )
		return GU_DetailHandle();
	UT_String path;
	creator->evalString( path, "soppath", 0, time );
	SOP_Node* sop = path.isstring() ? creator->findSOPNode( path.c_str() ) : nullptr;
	if ( !sop )
		return GU_DetailHandle();
	OP_Context context( time );
	return sop->getCookedGeoHandle( context );
}

} // namespace

void refreshNetworkBreaks( const Box3DBreakClock& clock, Box3DJointNetwork& net )
{
	Box3DNetworkBreaks& b = net.breaks;
	// The geometry changed upstream (an attribute a threshold reads, say): every
	// constraint is tested, quiet or not.
	b.testAll = b.edited;
	b.edited = false;
	b.live.clear();
	if ( !b.present )
	{
		// No entries on the network: its SOP is not cooked.
		b.rules.clear();
		b.hash = 0;
		b.testAll = false;
		return;
	}
	const GU_DetailHandle handle = networkSourceGeometry( net.creatorId, clock.time );
	GU_DetailHandleAutoReadLock lock( handle );
	const GU_Detail* gdp = lock.getGdp();
	GA_ROHandleDictA entriesH( gdp ? gdp->findAttribute( GA_ATTRIB_DETAIL, kBreakEntries ) : nullptr );
	UT_Array<UT_OptionsHolder> entries;
	if ( entriesH.isValid() )
		entriesH.get( GA_DETAIL_OFFSET, entries );
	uint64_t hash = b3dop::kHashSeed;
	for ( const UT_OptionsHolder& e : entries )
		hash = b3dop::mixHash( hash, e ? e->hash() : 0u );
	if ( entries.isEmpty() )
		hash = 0;
	if ( hash != b.hash )
	{
		// New entries: every constraint is tested against them.
		b.hash = hash;
		b.rules.clear();
		for ( const UT_OptionsHolder& e : entries )
			if ( e )
				b.rules.push_back( readRule( *e ) );
		b.testAll = true;
	}
	if ( b.rules.empty() )
	{
		b.testAll = false;
		return;
	}
	bool update = false;
	for ( const b3dop::BreakRule& r : b.rules )
	{
		// At Frame now, or From Frame reached this step: constraints whose
		// readings did not change can break too.
		if ( r.atFrameHits( clock.frame, clock.window ) || r.fromFrameReached( clock.frame, clock.stepFrames ) )
			b.testAll = true;
		update = update || r.anyUpdate();
		// A group that reads an attribute can hold different constraints from one
		// step to the next (the step may have written it), so every one is tested.
		if ( r.groupIsDynamic() )
			b.testAll = true;
	}
	if ( update )
	{
		// Update from Input: the live input changes what the thresholds are, so
		// every constraint is tested against it.
		b.testAll = true;
		b.live = handle;
	}
}

namespace
{

// What one entry reads for one reading: the attribute its threshold is scaled
// by, here and in the live input.
struct ScaleHandles
{
	GA_ROHandleF here, live, next;
};

// A switched constraint's value of an attribute: its next_<attribute> when that
// is set (the switch takes it), else its own.
float afterSwitch( const GA_ROHandleF& own, const GA_ROHandleF& next, GA_Offset prim, bool switched )
{
	if ( switched && next.isValid() )
	{
		const float v = next.get( prim );
		if ( !b3dop::isUnsetFloat( v ) )
			return v;
	}
	return own.get( prim );
}

} // namespace

void findThresholdBreaks( const Box3DNetworkBreaks& breaks, const Box3DBreakClock& clock, const GU_Detail* gdp,
						  const std::vector<Box3DJointEntry*>* entries, std::vector<ThresholdHit>& hits )
{
	hits.clear();
	const size_t ruleCount = breaks.rules.size();
	if ( ruleCount == 0 || !gdp )
		return;
	const GA_ROHandleS nameH( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	if ( !nameH.isValid() )
		return;

	// Each entry this step: At Frame comes up, its thresholds apply (From Frame
	// reached), or it does nothing.
	std::vector<char> atHit( ruleCount ), thresholdsOn( ruleCount );
	bool any = false;
	for ( size_t r = 0; r < ruleCount; ++r )
	{
		const b3dop::BreakRule& rule = breaks.rules[r];
		atHit[r] = rule.atFrameHits( clock.frame, clock.window );
		bool use = false;
		for ( const b3dop::BreakThreshold& t : rule.thresholds )
			use = use || t.use;
		thresholdsOn[r] = use && !rule.fromFrameWaits( clock.frame );
		any = any || atHit[r] || thresholdsOn[r];
	}
	if ( !any )
		return;

	const GA_ROHandleS nextH( gdp, GA_ATTRIB_PRIMITIVE, kNextConstraintName );
	const GA_ROHandleI idH( gdp, GA_ATTRIB_PRIMITIVE, kPrimId );
	const GA_ROHandleF restH( gdp, GA_ATTRIB_PRIMITIVE, "restlength" );
	const GA_ROHandleF nextRestH( gdp, GA_ATTRIB_PRIMITIVE, "next_restlength" );
	const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
	GA_ROHandleF readingH[b3dop::kBreakReadings];
	for ( int k = 0; k < b3dop::kBreakReadings; ++k )
		readingH[k] = GA_ROHandleF( gdp, GA_ATTRIB_PRIMITIVE, b3dop::kBreakReadingNames[k] );

	// Update from Input: the live input's constraints by __primid.
	GU_DetailHandleAutoReadLock liveLock( breaks.live );
	const GU_Detail* live = liveLock.getGdp();
	std::vector<GA_Offset> liveById;
	if ( live )
	{
		const GA_ROHandleI liveIdH( live, GA_ATTRIB_PRIMITIVE, kPrimId );
		if ( liveIdH.isValid() )
		{
			GA_Offset off;
			GA_FOR_ALL_PRIMOFF( live, off )
			{
				const int id = liveIdH.get( off );
				if ( id < 0 )
					continue;
				if ( static_cast<size_t>( id ) >= liveById.size() )
					liveById.resize( static_cast<size_t>( id ) + 1, GA_INVALID_OFFSET );
				if ( liveById[static_cast<size_t>( id )] == GA_INVALID_OFFSET )
					liveById[static_cast<size_t>( id )] = off; // the first, as findattribval
			}
		}
	}
	std::vector<ScaleHandles> scale( ruleCount * b3dop::kBreakReadings );
	for ( size_t r = 0; r < ruleCount; ++r )
		for ( int k = 0; k < b3dop::kBreakReadings; ++k )
		{
			const b3dop::BreakThreshold& t = breaks.rules[r].thresholds[k];
			if ( !t.use || t.attrib.empty() )
				continue;
			ScaleHandles& h = scale[r * b3dop::kBreakReadings + static_cast<size_t>( k )];
			h.here = GA_ROHandleF( gdp, GA_ATTRIB_PRIMITIVE, t.attrib.c_str() );
			h.next = GA_ROHandleF( gdp, GA_ATTRIB_PRIMITIVE, ( "next_" + t.attrib ).c_str() );
			if ( t.update && live && !liveById.empty() )
				h.live = GA_ROHandleF( live, GA_ATTRIB_PRIMITIVE, t.attrib.c_str() );
		}

	// Each entry's Group, parsed on the constraints as they are now (a pattern or
	// an @attribute expression): null takes every constraint. A group that
	// parses to nothing takes none. The manager keeps the groups it makes.
	GOP_Manager groupManager;
	std::vector<const GA_PrimitiveGroup*> groupOf( ruleCount, nullptr );
	std::vector<char> hasGroup( ruleCount, 0 );
	for ( size_t r = 0; r < ruleCount; ++r )
	{
		if ( !breaks.rules[r].usesGroup() )
			continue;
		hasGroup[r] = 1;
		groupOf[r] =
			groupManager.parsePrimitiveGroups( breaks.rules[r].group.c_str(), GOP_Manager::GroupCreator( gdp ) );
	}
	const auto inGroup = [&]( size_t r, GA_Offset prim ) {
		return !hasGroup[r] || ( groupOf[r] && groupOf[r]->containsOffset( prim ) );
	};

	// Which entries a constraint_name is taken by: true if any.
	const auto takenBy = [&]( const char* name, std::vector<char>& m ) {
		m.assign( ruleCount, 0 );
		bool any = false;
		const UT_String n( name ? name : "" );
		for ( size_t r = 0; r < ruleCount; ++r )
		{
			m[r] = !breaks.rules[r].names.empty() && n.multiMatch( breaks.rules[r].names.c_str(), true, " 	" );
			any = any || m[r];
		}
		return any;
	};
	// Worked out once per name in the string table (few distinct ones), by its
	// index: slotOf[index + 1] is its place in `masks`, -1 not looked at yet, -2
	// taken by no entry.
	std::vector<std::vector<char>> masks;
	std::vector<int> slotOf;
	const auto entriesOf = [&]( GA_Offset prim ) -> const std::vector<char>* {
		const GA_StringIndexType index = nameH.getIndex( prim );
		const size_t i = index < 0 ? 0 : static_cast<size_t>( index ) + 1;
		if ( i >= slotOf.size() )
			slotOf.resize( i + 1, -1 );
		if ( slotOf[i] == -1 )
		{
			std::vector<char> m;
			if ( takenBy( nameH.get( prim ).c_str(), m ) )
			{
				slotOf[i] = static_cast<int>( masks.size() );
				masks.push_back( std::move( m ) );
			}
			else
				slotOf[i] = -2;
		}
		return slotOf[i] >= 0 ? &masks[static_cast<size_t>( slotOf[i] )] : nullptr;
	};

	// Does a reading of the primitive pass entry r's threshold? `switched`: an
	// earlier entry switched it, so its next settings count, as Bullet's takenext.
	const auto passes = [&]( size_t r, GA_Offset prim, bool switched ) {
		const b3dop::BreakRule& rule = breaks.rules[r];
		const int64_t id = idH.isValid() ? idH.get( prim ) : static_cast<int64_t>( gdp->primitiveIndex( prim ) );
		for ( int k = 0; k < b3dop::kBreakReadings; ++k )
		{
			const b3dop::BreakThreshold& t = rule.thresholds[k];
			if ( !t.use || !readingH[k].isValid() )
				continue;
			float limit = t.value;
			if ( t.variance >= 0.0f )
				limit *= b3dop::breakVarianceFactor( id, t.variance );
			const ScaleHandles& h = scale[r * b3dop::kBreakReadings + static_cast<size_t>( k )];
			if ( h.here.isValid() )
			{
				float value = afterSwitch( h.here, h.next, prim, switched );
				if ( h.live.isValid() && id >= 0 && static_cast<size_t>( id ) < liveById.size() &&
					 liveById[static_cast<size_t>( id )] != GA_INVALID_OFFSET )
					value = h.live.get( liveById[static_cast<size_t>( id )] );
				limit *= value;
			}
			// Not below 0: a line whose `restlength` is not set holds kUnsetFloat.
			const float rest = k == static_cast<int>( b3dop::BreakReading::Distance ) && restH.isValid()
								   ? std::max( afterSwitch( restH, nextRestH, prim, switched ), 0.0f )
								   : 0.0f;
			if ( readingH[k].get( prim ) > limit + rest )
				return true;
		}
		return false;
	};

	// The entries in order, as Bullet's loop over them: a constraint one switches
	// to its next_constraint_name, which later entries see (and can delete); a
	// switch with no next name deletes it.
	std::vector<char> switchedTakes; // the entries a switched constraint's new name is taken by
	const auto test = [&]( GA_Offset prim ) {
		const std::vector<char>* takes = entriesOf( prim );
		if ( !takes || ( broken && broken->containsOffset( prim ) ) )
			return;
		bool switched = false;
		for ( size_t r = 0; r < ruleCount; ++r )
		{
			if ( !( *takes )[r] || !inGroup( r, prim ) ||
				 !( atHit[r] || ( thresholdsOn[r] && passes( r, prim, switched ) ) ) )
				continue;
			if ( breaks.rules[r].switchToNext && !switched && nextH.isValid() )
			{
				const UT_StringHolder& next = nextH.get( prim );
				if ( next.isstring() )
				{
					switched = true;
					takenBy( next.c_str(), switchedTakes );
					takes = &switchedTakes;
					continue;
				}
			}
			// (switched first: it is broken under its next name and settings)
			hits.push_back( { prim, switched, switched } );
			return;
		}
		if ( switched )
			hits.push_back( { prim, true, false } );
	};

	if ( entries )
	{
		for ( const Box3DJointEntry* e : *entries )
			if ( !e->quiet && e->prim >= 0 && e->prim < gdp->getNumPrimitiveOffsets() &&
				 gdp->getPrimitiveMap().isOffsetActive( e->prim ) )
				test( e->prim );
		return;
	}
	GA_Offset off;
	GA_FOR_ALL_PRIMOFF( gdp, off )
	{
		test( off );
	}
}
