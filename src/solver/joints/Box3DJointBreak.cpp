// Box3DJointBreak.cpp
//
// Constraint networks after the step: Glue's impulse model, joints that break
// (or switch to their next constraint) and the live frames and feedback
// attributes written onto the networks. Box3DJointSync.cpp reads the networks
// and makes the joints.
#include "core/Box3DCompound.h"
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "dop/SIM_Box3DWorld.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/compound/Box3DCompoundSync.h"
#include "solver/joints/Box3DJointNetwork.h"
#include "solver/joints/Box3DJointSync.h"

#include <GA/GA_AIFStringTuple.h>
#include <GA/GA_AIFTuple.h>
#include <GA/GA_AttributeDict.h>
#include <GA/GA_Defaults.h>
#include <GA/GA_Handle.h>
#include <GA/GA_Primitive.h>
#include <GU/GU_Detail.h>
#include <SIM/SIM_Geometry.h>
#include <SIM/SIM_GeometryCopy.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <UT/UT_ParallelUtil.h>
#include <UT/UT_PerfMonAutoEvent.h>
#include <UT/UT_Quaternion.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_Vector3.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace
{

// A point float attribute, made if missing (a quaternion one typed so). One
// stored 32-bit beside a 64-bit P, made before P became 64-bit, is widened, so
// it keeps what is written.
void ensurePointFloat( GU_Detail* gdp, const char* name, int size, bool quat, GA_Storage storage = GA_STORE_REAL32 )
{
	GA_Attribute* attr = gdp->findPointAttribute( name );
	if ( !attr )
	{
		gdp->addFloatTuple( GA_ATTRIB_POINT, name, size, GA_Defaults( 0.0 ), nullptr, nullptr, storage );
		if ( quat )
			if ( GA_Attribute* added = gdp->findPointAttribute( name ) )
				added->setTypeInfo( GA_TYPE_QUATERNION );
		return;
	}
	const GA_AIFTuple* tuple = attr->getAIFTuple();
	if ( storage == GA_STORE_REAL64 && tuple && tuple->getStorage( attr ) == GA_STORE_REAL32 )
		tuple->setStorage( attr, GA_STORE_REAL64 );
}

// After the step, for a written network, what a joint writes once after it is
// made: joints made from P / orient save their local frames to local_P /
// local_orient (relative to their pieces: exact on a rebuild, wherever the
// pieces are), and a distance joint made with a negative rest length gets its
// starting distance written to `auto_restlength` (not `restlength`, which
// multiplies the node's value), so a world rebuilt mid-simulation keeps it.
// Serial, over the joints markQuietJoints listed (JointsToWrite::made). The
// live frames and readings are writeJointResults'.
template <class PrimOk>
void writeMadeJoints( const b3dop::Box3DWorld& world, GU_Detail* gdp, const std::vector<Box3DJointEntry*>& entries,
					  const PrimOk& primOk )
{
	bool wroteRestLength = false, wroteLocal = false;
	GA_RWHandleF restLengthH;
	GA_RWHandleV3 localPH;
	GA_RWHandleQ localQH;
	for ( Box3DJointEntry* e : entries )
	{
		if ( e->quiet || ( e->madeRestLength < 0.0f && !e->writeLocal ) )
			continue;
		if ( !primOk( e->prim ) )
			continue;
		GA_Offset pts[2];
		if ( !primOk.twoPoints( e->prim, pts ) )
			continue;
		if ( e->madeRestLength >= 0.0f )
		{
			if ( !restLengthH.isValid() )
			{
				if ( !gdp->findPrimitiveAttribute( kAutoRestLength ) )
					gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, kAutoRestLength, 1, GA_Defaults( -1.0f ) );
				restLengthH = GA_RWHandleF( gdp, GA_ATTRIB_PRIMITIVE, kAutoRestLength );
			}
			if ( restLengthH.isValid() )
			{
				restLengthH.set( e->prim, e->madeRestLength );
				wroteRestLength = true;
			}
			e->madeRestLength = -1.0f;
		}

		if ( e->writeLocal )
		{
			b3dop::JointFrame la, lb;
			if ( jointLocalFramesOf( world, *e, la, lb ) )
			{
				if ( !localPH.isValid() )
				{
					ensurePointFloat( gdp, "local_P", 3, false );
					ensurePointFloat( gdp, "local_orient", 4, true );
					localPH = GA_RWHandleV3( gdp, GA_ATTRIB_POINT, "local_P" );
					localQH = GA_RWHandleQ( gdp, GA_ATTRIB_POINT, "local_orient" );
				}
				if ( localPH.isValid() && localQH.isValid() )
				{
					const b3dop::JointFrame* frames[2] = { &la, &lb };
					const bool agentEnd[2] = { e->agentEndA, e->agentEndB };
					for ( int k = 0; k < 2; ++k )
					{
						// An agent end's local_P / local_orient are its authored place in
						// its rig transform, which the anchor is read from.
						if ( agentEnd[k] )
							continue;
						const b3dop::JointFrame& f = *frames[k];
						localPH.set( pts[k], box3dVec3F( f.pos ) );
						localQH.set( pts[k], UT_QuaternionF( f.rot[0], f.rot[1], f.rot[2], f.rot[3] ) );
					}
					wroteLocal = true;
				}
			}
			e->writeLocal = false;
		}
	}
	if ( wroteRestLength )
		restLengthH.getAttribute()->bumpDataId();
	if ( wroteLocal )
	{
		localPH.getAttribute()->bumpDataId();
		localQH.getAttribute()->bumpDataId();
	}
}

} // namespace

namespace
{

// Joint local frames are read first (a next constraint may start from them),
// then the joint is destroyed and the entry marked broken.
void destroyBrokenJoint( b3dop::Box3DWorld& world, Box3DJointEntry& e )
{
	Box3DJointExtra& x = e.ensureExtra();
	e.brokeLocalKnown = jointLocalFramesOf( world, e, x.brokeLocalA, x.brokeLocalB );
	dropCarried( world, e );
	world.destroyJoint( e.handle );
	e.handle = 0;
	e.broken = true;
}

} // namespace

// The glue group of each node (st.glue.group), if the glue graph changed.
void refreshGlueGroups( Box3DSharedState& st )
{
	if ( st.glue.groupVersion == st.glue.topologyVersion )
		return;
	st.glue.group = b3dop::glueComponents( st.glue.nodes.size(), glueBondList( st, false, true ) ).of;
	st.glue.groupVersion = st.glue.topologyVersion;
}

void collectGlueHits( Box3DSharedState& st, const SIM_Solver* solver )
{
	if ( st.glue.nodes.empty() )
		return;
	b3dop::Box3DWorld& world = st.world;
	thread_local std::vector<int> compoundGroups;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Glue Hits}/{Preparing" );
		refreshGlueGroups( st );
		compoundGroups.resize( st.compound.list.size() );
		st.compound.glueGroup.clear();
		for ( size_t k = 0; k < st.compound.list.size(); ++k )
		{
			const Box3DCompound& c = *st.compound.list[k];
			compoundGroups[k] = compoundGlueGroup( st, c );
			st.compound.glueGroup[c.body] = compoundGroups[k];
		}
	}
	// The impulse each glued body's contacts carried, from the step's impulse
	// events: one pass over the contact points. A contact with a glued
	// neighbour or with the body's own group is left out: pieces of one glued
	// structure press on each other with its weight. Dynamic pieces do not
	// collide (applyGlueNoCollide), but they do with the structure's static and
	// kinematic ones.
	thread_local std::vector<b3dop::ContactImpulseSum> events;
	thread_local std::vector<float> eventHits;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Glue Hits}/{Contact Events" );
		world.getContactImpulseSums( events );
		eventHits.assign( st.glue.nodes.size(), 0.0f );
		for ( const b3dop::ContactImpulseSum& e : events )
		{
			const int na = glueNodeIndex( st, e.a );
			const int nb = glueNodeIndex( st, e.b );
			if ( na < 0 && nb < 0 )
				continue;
			if ( na >= 0 && nb >= 0 )
			{
				// Two glued bodies: no hit between glued neighbours (their partner
				// lists are alike both ways) or between bodies of one group.
				const size_t ia = static_cast<size_t>( na );
				const size_t ib = static_cast<size_t>( nb );
				const Box3DGlueNode& n = st.glue.nodes[ia];
				const auto partners = st.glue.partners.begin() + n.partnerFirst;
				if ( std::find( partners, partners + n.partnerCount, nb ) != partners + n.partnerCount ||
					 st.glue.group[ia] == st.glue.group[ib] )
					continue;
				eventHits[ia] += e.impulse;
				eventHits[ib] += e.impulse;
				continue;
			}
			// One glued body, and what it touches (not a glued body, but maybe the
			// body of a compound of its group).
			const size_t i = static_cast<size_t>( na >= 0 ? na : nb );
			if ( glueIgnoresContact( st, na >= 0 ? e.b : e.a, st.glue.group[i] ) )
				continue;
			eventHits[i] += e.impulse;
		}
	}
	// A piece of a compound takes the hits on its shapes of the compound, walked
	// compound by compound: a sleeping one is passed over whole.
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Glue Hits}/{Compound Pieces" );
		for ( size_t k = 0; k < st.compound.list.size(); ++k )
			addCompoundGlueHits( st, *st.compound.list[k], compoundGroups[k] );
	}
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Glue Hits}/{Loose Pieces" );
		for ( const int node : st.glue.looseNodes )
		{
			const size_t i = static_cast<size_t>( node );
			if ( !( eventHits[i] > 0.0f ) )
				continue;
			// A sleeping dynamic body has none this step. A static or animated piece takes them too: its only hits,
			// since it takes no estimate.
			Box3DGlueNode& n = st.glue.nodes[i];
			if ( world.type( n.body ) != b3dop::BodySettings::Type::Dynamic || world.isAwake( n.body ) )
				n.hits += eventHits[i];
		}
	}
}

std::vector<b3dop::GlueBond> glueBondList( const Box3DSharedState& st, bool withParams, bool blankBroken )
{
	// One bond per iteration, each reading its own entry: the pointer chasing is
	// what takes the time with thousands of bonds.
	constexpr size_t kMinParallelBonds = 2048;
	std::vector<b3dop::GlueBond> bonds( st.glue.bonds.size() );
	box3dParallelFor(
		bonds.size(),
		[&]( size_t i ) {
			const Box3DJointEntry* e = st.glue.bonds[i];
			b3dop::GlueBond& g = bonds[i];
			g.a = st.glue.bondNodes[i].first;
			g.b = st.glue.bondNodes[i].second;
			if ( withParams )
			{
				g.params = e->extra->glueParams;
				g.impact = e->glueImpact;
			}
			if ( blankBroken && e->broken )
				g.a = g.b = -1;
		},
		kMinParallelBonds, 256 );
	return bonds;
}

namespace
{
// The joints of each network, again when the joints changed (syncJoints erases
// and adds entries, so the lists must not be read before this). Entries added
// by appended reads alone are already in them (addNetworkEntries).
void refreshNetworkEntries( Box3DSharedState& st )
{
	if ( !st.joints.networkEntriesDirty )
		return;
	st.joints.networkEntriesDirty = false;
	st.joints.networkEntries.clear();
	st.joints.table.forEach( [&st]( Box3DJointEntry& e ) { st.joints.networkEntries[e.network].push_back( &e ); } );
	// In primitive order: the write-back's threads then each write a run of
	// neighbouring primitives (and the joints were made in that order).
	for ( auto& [key, list] : st.joints.networkEntries )
		std::sort( list.begin(), list.end(),
				   []( const Box3DJointEntry* a, const Box3DJointEntry* b ) { return a->prim < b->prim; } );
}
} // namespace

namespace
{
// Whether any bond carries an impact (or a NaN, which must not hide): stops at
// the first, so a frame that still has some pays little.
bool anyImpact( const std::vector<b3dop::GlueBond>& bonds )
{
	return std::any_of( bonds.begin(), bonds.end(),
						[]( const b3dop::GlueBond& g ) { return g.impact > 0.0f || std::isnan( g.impact ); } );
}
} // namespace

void advanceGlue( Box3DSharedState& st, float dt, bool estimates )
{
	if ( st.glue.bonds.empty() )
		return;
	// The bonds as the spread reads them are copied again only when something
	// changed one (glue.touchBonds): the copy walks every bond's entry.
	if ( st.glue.mirrorEpoch != st.glue.epoch || st.glue.mirror.size() != st.glue.bonds.size() )
	{
		st.glue.mirror = glueBondList( st, true, true );
		st.glue.graph.clear();
		st.glue.mirrorEpoch = st.glue.epoch;
		st.glue.mirrorQuiet = !anyImpact( st.glue.mirror );
	}
	const auto valueOf = [estimates]( const Box3DGlueNode& n ) { return estimates ? n.estimate : n.hits; };
	// Nothing hit and no bond carries any impact: the decay and the spread
	// would change nothing.
	bool idle = st.glue.mirrorQuiet;
	if ( idle )
		for ( const Box3DGlueNode& n : st.glue.nodes )
			if ( valueOf( n ) > 0.0f )
			{
				idle = false;
				break;
			}
	if ( idle )
		return;
	std::vector<float> values( st.glue.nodes.size() );
	for ( size_t i = 0; i < values.size(); ++i )
		values[i] = valueOf( st.glue.nodes[i] );
	std::vector<b3dop::GlueBond>& bonds = st.glue.mirror;
	std::vector<int> broken;
	// The estimates break bonds and add nothing to `impact`; the hits are what
	// it is made of.
	if ( estimates )
	{
		// Sized first: an argument moved from may be built before the others.
		std::vector<float> none( values.size(), 0.0f );
		b3dop::glueAdvance( bonds, std::move( none ), std::move( values ), dt, broken, &st.glue.graph );
	}
	else
		b3dop::glueAdvance( bonds, std::move( values ), std::vector<float>(), dt, broken, &st.glue.graph );
	box3dParallelFor( bonds.size(), [&]( size_t i ) { st.glue.bonds[i]->glueImpact = bonds[i].impact; }, 2048, 256 );
	st.glue.mirrorQuiet = !anyImpact( bonds );
	for ( const int i : broken )
		st.glue.broken.push_back( st.glue.bonds[static_cast<size_t>( i )] );
	for ( Box3DGlueNode& n : st.glue.nodes )
		( estimates ? n.estimate : n.hits ) = 0.0f;
}

namespace
{

using EntriesByNetwork = std::unordered_map<uint64_t, std::vector<Box3DJointEntry*>>;

// Joints over their force / torque threshold: read their local frames (a next
// constraint may start from them), then destroy them. Read the events before
// destroying anything. With Substeps > 1 the force ones were destroyed after
// the step they broke in (breakJointsInStep): only their bookkeeping is left.
int breakJoints( Box3DSharedState& st, EntriesByNetwork& brokeIn )
{
	b3dop::Box3DWorld& world = st.world;
	std::vector<void*> events;
	if ( st.joints.brokenCollected )
		events = st.joints.brokenThisFrame;
	else
		world.brokenJoints( events );
	const size_t destroyedEarlier = st.joints.brokenCollected ? events.size() : 0;
	// Glue bonds over their strength (advanceGlue) not broken before the step.
	events.insert( events.end(), st.glue.broken.begin(), st.glue.broken.end() );
	st.glue.broken.clear();
	if ( !events.empty() )
	{
		st.glue.dirty = true; // the Glue graph loses a bond
		st.glue.touchBonds();
	}
	int broke = 0;
	std::unordered_set<const Box3DJointEntry*> done; // a bond can be in the events twice
	// Bonds broken before the step: destroyed, and out of the glue graph already.
	for ( Box3DJointEntry* e : st.glue.brokenEarly )
		if ( done.insert( e ).second )
		{
			brokeIn[e->network].push_back( e );
			++broke;
		}
	st.glue.brokenEarly.clear();
	for ( size_t i = 0; i < events.size(); ++i )
	{
		Box3DJointEntry* e = static_cast<Box3DJointEntry*>( events[i] );
		if ( !e || !done.insert( e ).second )
			continue;
		if ( e->handle )
			destroyBrokenJoint( world, *e );
		else if ( i >= destroyedEarlier || !e->broken )
			continue; // broken in an earlier frame, or never made
		brokeIn[e->network].push_back( e );
		++broke;
	}
	return broke;
}

} // namespace

void breakGlueBeforeStep( Box3DSharedState& st, const SIM_Solver* solver )
{
	if ( st.glue.broken.empty() )
		return;
	b3dop::Box3DWorld& world = st.world;
	std::unordered_set<const Box3DJointEntry*> done;
	for ( void* p : st.glue.broken )
	{
		Box3DJointEntry* e = static_cast<Box3DJointEntry*>( p );
		if ( !e || !e->handle || !done.insert( e ).second )
			continue;
		destroyBrokenJoint( world, *e );
		st.glue.brokenEarly.push_back( e );
	}
	st.glue.broken.clear();
	if ( st.glue.brokenEarly.empty() )
		return;
	UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Breaking Glue" );
	dropBrokenGlueBonds( st );
	syncCompounds( st, solver );
	driveJointMotors( st ); // a copy made again has no motor yet
	applyGlueNoCollide( st );
}

namespace
{

// Whether a primitive offset still names a primitive of the (written) geometry.
// Both calls read the topology alone: asking a detail for a GA_Primitive makes
// every primitive object it has not made yet (GA_PrimitiveList::get), which a
// network copied for writing has not, and that cost more than the write-back.
struct PrimExists
{
	const GU_Detail* gdp;
	bool operator()( GA_Offset off ) const
	{
		return off >= 0 && off < gdp->getNumPrimitiveOffsets() && gdp->getPrimitiveMap().isOffsetActive( off );
	}
	// The points of a two-vertex primitive (an existing one); false for any other.
	bool twoPoints( GA_Offset prim, GA_Offset pts[2] ) const
	{
		if ( gdp->getPrimitiveVertexCount( prim ) != 2 )
			return false;
		for ( int k = 0; k < 2; ++k )
			pts[k] = gdp->vertexPoint( gdp->getPrimitiveVertexOffset( prim, k ) );
		return true;
	}
};

// A broken joint with a next_constraint_name switches to it: its joint is
// remade as that constraint at the next step, from where the pieces are now,
// and the attribute is cleared. The anchors go where the broken joint's frames
// are now (writeJointResults).
void switchToNextConstraint( const b3dop::Box3DWorld& world, Box3DJointEntry& e, bool p64 )
{
	e.broken = false;
	b3dop::JointFrame fa, fb;
	if ( e.brokeLocalKnown && e.extra && world.localToWorld( e.bodyA, e.extra->brokeLocalA, fa ) &&
		 world.localToWorld( e.bodyB, e.extra->brokeLocalB, fb ) )
	{
		e.wroteA = asStored( anchorFrameOf( fa, e.adjA ), p64 );
		e.wroteB = asStored( anchorFrameOf( fb, e.adjB ), p64 );
		e.wrote = true;
		e.wroteAtPoint = false;
		e.switchFrames = true;
	}
}

// The attributes of a switching constraint's next settings: every primitive
// attribute `next_<setting>` (but next_constraint_name) holds the value the
// primitive's `<setting>` takes when it switches, "not set" (kUnsetFloat for
// numbers, a negative integer for toggles, an empty string) meaning none.
struct NextSettings
{
	std::vector<GA_Attribute*> attribs;

	explicit NextSettings( GU_Detail* gdp )
	{
		constexpr std::string_view kPrefix = "next_";
		const GA_AttributeDict& dict = gdp->getAttributes().getDict( GA_ATTRIB_PRIMITIVE );
		for ( GA_AttributeDict::iterator it = dict.begin( GA_SCOPE_PUBLIC ); !it.atEnd(); ++it )
		{
			GA_Attribute* a = it.attrib();
			const std::string_view name = a->getName().c_str();
			if ( name.substr( 0, kPrefix.size() ) == kPrefix && name != kNextConstraintName )
				attribs.push_back( a );
		}
	}
};

// Moves the primitive's next settings onto its own: each `next_<x>` that is set
// becomes `<x>` (made, with every other primitive "not set", if the geometry
// has none) and is cleared, so it applies once. `next_constraint_type` is
// `constraint_type`. True if any moved.
bool applyNextSettings( GU_Detail* gdp, const NextSettings& next, GA_Offset prim )
{
	bool moved = false;
	for ( GA_Attribute* from : next.attribs )
	{
		const std::string base = std::string( from->getName().c_str() + 5 );
		if ( from->getAIFStringTuple() )
		{
			GA_ROHandleS value( from );
			const UT_StringHolder text = value.isValid() ? value.get( prim ) : UT_StringHolder();
			if ( !text.isstring() || text.length() == 0 )
				continue;
			if ( !gdp->findPrimitiveAttribute( base.c_str() ) )
				gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, base.c_str(), 1 );
			GA_RWHandleS to( gdp, GA_ATTRIB_PRIMITIVE, base.c_str() );
			if ( !to.isValid() )
				continue;
			to.set( prim, text );
			GA_RWHandleS( from ).set( prim, UT_StringHolder() );
			to.getAttribute()->bumpDataId();
			from->bumpDataId();
			moved = true;
			continue;
		}
		const GA_AIFTuple* tuple = from->getAIFTuple();
		if ( !tuple )
			continue;
		const int n = std::min( tuple->getTupleSize( from ), 4 );
		const bool isFloat =
			tuple->getStorage( from ) == GA_STORE_REAL32 || tuple->getStorage( from ) == GA_STORE_REAL64;
		fpreal64 v[4] = { 0, 0, 0, 0 };
		tuple->get( from, prim, v, n );
		// "Not set": a number at kUnsetFloat, a toggle or integer below 0.
		if ( isFloat ? b3dop::isUnsetFloat( static_cast<float>( v[0] ) ) : v[0] < 0 )
			continue;
		GA_Attribute* to = gdp->findPrimitiveAttribute( base.c_str() );
		if ( !to )
		{
			fpreal64 unset[4] = { isFloat ? static_cast<fpreal64>( b3dop::kUnsetFloat ) : -1.0, 0, 0, 0 };
			const GA_Defaults defaults( unset, n );
			to = isFloat ? gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, base.c_str(), n, defaults )
						 : gdp->addIntTuple( GA_ATTRIB_PRIMITIVE, base.c_str(), n, defaults );
		}
		const GA_AIFTuple* target = to ? to->getAIFTuple() : nullptr;
		if ( !target )
			continue;
		target->set( to, prim, v, n );
		fpreal64 clear[4] = { isFloat ? static_cast<fpreal64>( b3dop::kUnsetFloat ) : -1.0, 0, 0, 0 };
		tuple->set( from, prim, clear, n );
		to->bumpDataId();
		from->bumpDataId();
		moved = true;
	}
	return moved;
}

// The joints that broke: a primitive with a next_constraint_name switches to
// it, with its next settings (applyNextSettings); the rest go into the `broken`
// group. True if any switched.
bool writeBrokenJoints( const b3dop::Box3DWorld& world, GU_Detail* gdp, const PrimExists& primOk,
						const std::vector<Box3DJointEntry*>& broken )
{
	GA_RWHandleS conNameH( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	GA_RWHandleS nextH( gdp, GA_ATTRIB_PRIMITIVE, kNextConstraintName );
	GA_PrimitiveGroup* grp = nullptr;
	bool switched = false;
	const NextSettings next( gdp );
	for ( Box3DJointEntry* e : broken )
	{
		if ( !primOk( e->prim ) )
			continue;
		UT_StringHolder nextName;
		if ( nextH.isValid() && conNameH.isValid() )
			nextName = nextH.get( e->prim );
		if ( nextName.isstring() )
		{
			conNameH.set( e->prim, nextName );
			nextH.set( e->prim, UT_StringHolder() );
			applyNextSettings( gdp, next, e->prim );
			switchToNextConstraint( world, *e, box3dP64( gdp ) );
			switched = true;
			continue;
		}
		if ( !grp )
		{
			grp = gdp->findPrimitiveGroup( kBrokenGroup );
			if ( !grp )
				grp = gdp->newPrimitiveGroup( kBrokenGroup );
		}
		if ( grp )
			grp->addOffset( e->prim );
	}
	if ( grp )
		grp->bumpDataId();
	if ( switched )
	{
		conNameH.getAttribute()->bumpDataId();
		nextH.getAttribute()->bumpDataId();
	}
	return switched;
}

// The bodies' relative rotation since rest, in radians (Bullet's `angle`): 0
// while the joint holds them as they started, however they were rotated then.
// Box3D's own reading compares the bodies' absolute rotations instead. `now`
// are the bodies' rotations now.
float angleSinceRest( const Box3DJointEntry& e, const float nowA[4], const float nowB[4] )
{
	float sinceA[4], sinceB[4], rel[4];
	box3dAbsoluteToRest( e.restRotA, nowA, sinceA );
	box3dAbsoluteToRest( e.restRotB, nowB, sinceB );
	box3dAbsoluteToRest( sinceA, sinceB, rel );
	const float w = std::min( 1.0f, std::fabs( rel[3] ) );
	return 2.0f * std::acos( w );
}

// The same, reading the bodies' rotations (identity for the world).
float angleSinceRest( const b3dop::Box3DWorld& world, const Box3DJointEntry& e, float fallback )
{
	float now[2][4] = { { 0, 0, 0, 1 }, { 0, 0, 0, 1 } };
	const b3dop::BodyHandle bodies[2] = { e.bodyA, e.bodyB };
	for ( int i = 0; i < 2; ++i )
	{
		double pos[3];
		if ( bodies[i] && !world.getTransform( bodies[i], pos, now[i] ) )
			return fallback;
	}
	return angleSinceRest( e, now[0], now[1] );
}

// Flags the bodies awake after this frame's steps in st.joints.movedBodies, by
// b3dop::bodySlot: those with a move event that did not fall asleep (Box3D
// sends one for every awake body, kinematic ones too), and the parked pieces of
// a compound whose body is. Once per frame, so the quiet check reads a flag per
// joint end instead of asking Box3D. A body woken after the steps (by a joint
// breaking) has not moved, so what its joints wrote still holds. Also indexes each move
// event by its body's slot (st.joints.movePose), where writeJointResults finds the
// bodies' poses. `moves` holds one event per body (merged over the substeps,
// the parked pieces of moved compounds added), so the pose is the last step's.
void markMovedBodies( Box3DSharedState& st )
{
	std::vector<uint8_t>& moved = st.joints.movedBodies;
	std::vector<uint32_t>& pose = st.joints.movePose;
	// Every parked piece's slot is flagged with its compound's, so the flags reach those too.
	int64_t top = -1;
	for ( const auto& c : st.compound.list )
		for ( const Box3DCompoundMember& m : c->members )
			top = std::max( top, b3dop::bodySlot( m.body ) );
	for ( const b3dop::BodyMove& mv : st.moves )
		top = std::max( top, b3dop::bodySlot( mv.handle ) );
	moved.assign( static_cast<size_t>( top + 1 ), 0 );
	pose.assign( static_cast<size_t>( top + 1 ), Box3DJointState::kNoMove );
	for ( size_t i = 0; i < st.moves.size(); ++i )
	{
		const b3dop::BodyMove& mv = st.moves[i];
		if ( !mv.handle )
			continue;
		const size_t s = static_cast<size_t>( b3dop::bodySlot( mv.handle ) );
		pose[s] = static_cast<uint32_t>( i );
		if ( !mv.fellAsleep )
			moved[s] = 1;
	}
	for ( const auto& c : st.compound.list )
	{
		const int64_t s = b3dop::bodySlot( c->body );
		if ( s < 0 || s >= static_cast<int64_t>( moved.size() ) || !moved[static_cast<size_t>( s )] )
			continue;
		for ( const Box3DCompoundMember& m : c->members )
		{
			const int64_t slot = m.body ? b3dop::bodySlot( m.body ) : -1;
			if ( slot >= 0 && slot < static_cast<int64_t>( moved.size() ) )
				moved[static_cast<size_t>( slot )] = 1;
		}
	}
}

// A body that moved this frame (markMovedBodies; a static body never does, nor
// the world).
bool bodyMoved( const std::vector<uint8_t>& moved, b3dop::BodyHandle h )
{
	const int64_t s = b3dop::bodySlot( h );
	return s >= 0 && s < static_cast<int64_t>( moved.size() ) && moved[static_cast<size_t>( s )];
}

// A body's pose after this frame's steps: its move event's (st.joints.movePose), else
// asked of Box3D (a body at rest, a static one). The world (0) is the identity.
bool bodyPoseNow( const b3dop::Box3DWorld& world, const Box3DSharedState& st, b3dop::BodyHandle h,
				  b3dop::BodyPose& out )
{
	if ( !h )
	{
		out = b3dop::BodyPose();
		return true;
	}
	const int64_t s = b3dop::bodySlot( h );
	if ( s >= 0 && static_cast<size_t>( s ) < st.joints.movePose.size() )
	{
		const uint32_t i = st.joints.movePose[static_cast<size_t>( s )];
		if ( i < st.moves.size() && st.moves[i].handle == h )
		{
			const b3dop::BodyMove& mv = st.moves[i];
			std::copy( std::begin( mv.pos ), std::end( mv.pos ), out.p );
			std::copy( std::begin( mv.rot ), std::end( mv.rot ), out.q );
			return true;
		}
	}
	return world.getTransform( h, out.p, out.q );
}

// A live joint's frames, its bodies' rotations (identity for the world) and,
// with withFeedback, its readings, as Box3D's would be: each end's kept local
// frame (Box3DJointEntry::keptA / keptB, read from Box3D once per joint, every
// time for a re-aimed one, whose frame A moves) placed with its body's pose
// after the steps (bodyPoseNow). So the pass asks Box3D only for the readings,
// and a body's pose is not looked up again for each of its joints. A still
// world end is Box3D's static anchor body, which never moves: its frame is kept
// in world space. False if the joint is gone.
bool liveJointState( const b3dop::Box3DWorld& world, const Box3DSharedState& st, Box3DJointEntry& e, bool withFeedback,
					 b3dop::JointState& out )
{
	if ( !e.handle )
		return false;
	// A moving world anchor's end is held by its kinematic body
	// (followWorldAnchor).
	const b3dop::BodyHandle bodyA = e.anchorBody && e.anchorOnA ? e.anchorBody : e.bodyA;
	const b3dop::BodyHandle bodyB = e.anchorBody && !e.anchorOnA ? e.anchorBody : e.bodyB;
	const bool readFrames = e.keptSerial != 0 || e.keptJoint != e.handle || e.reaim;
	if ( readFrames )
	{
		b3dop::JointFrame la, lb, wa, wb;
		if ( !world.jointLocalFrames( e.handle, la, lb ) || !world.jointWorldFrames( e.handle, wa, wb ) )
			return false;
		e.keptA = bodyA ? la : wa;
		e.keptB = bodyB ? lb : wb;
		e.keptSerial = 0;
		e.keptJoint = e.handle;
	}
	// (jointForces asks too)
	else if ( !withFeedback && !world.isJointValid( e.handle ) )
		return false;
	b3dop::BodyPose pa, pb;
	if ( !bodyPoseNow( world, st, bodyA, pa ) || !bodyPoseNow( world, st, bodyB, pb ) )
		return false;
	out.a = b3dop::placedFrame( pa, e.keptA );
	out.b = b3dop::placedFrame( pb, e.keptB );
	std::copy( std::begin( pa.q ), std::end( pa.q ), out.rotA );
	std::copy( std::begin( pb.q ), std::end( pb.q ), out.rotB );
	out.feedback = b3dop::JointFeedback();
	// Nothing solves it (carriesNothing): its own sleeps with the pieces, holding what it last had.
	if ( !withFeedback || e.carriesNothing )
		return true;
	b3dop::JointFeedback& fb = out.feedback;
	// On a parked piece the copy on the compound (carryCompoundJoints) is what Box3D solves.
	if ( !world.jointForces( activeJoint( e ), e.type, fb ) )
		return false;
	if ( bodyA )
	{
		// As Box3DWorld::jointFeedback: (frame A - A's position) x force.
		const float r[3] = { static_cast<float>( out.a.pos[0] - pa.p[0] ), static_cast<float>( out.a.pos[1] - pa.p[1] ),
							 static_cast<float>( out.a.pos[2] - pa.p[2] ) };
		b3dop::cross3( r, fb.force, fb.forceMoment );
	}
	return true;
}

// The anchors of a bond inside a compound, which joins two parked bodies that
// are not kept where their pieces are: from the compound's pose. Its anchors
// sit still in the compound body's space while the compound and the joint last
// (the pieces' placement, the local frames and the SideFX offsets), so they are
// read in that space once and kept on the bond (Box3DJointEntry::keptA /
// keptB); writeJointResults places them with the compound's pose, once per
// anchor point. A re-aimed joint's frame A changes every frame: read each time.
// False if the bond's two pieces are not in one compound with a known pose, or
// it has no joint.
bool compoundBondReady( const b3dop::Box3DWorld& world, const Box3DSharedState& st, Box3DJointEntry& e )
{
	int memberA = -1, memberB = -1;
	const Box3DCompound* ca = compoundOfPiece( st, e.bodyA, memberA );
	const Box3DCompound* cb = compoundOfPiece( st, e.bodyB, memberB );
	if ( !ca || ca != cb || !ca->livePoseOk || !e.handle )
		return false;
	const Box3DCompound& c = *ca;
	if ( e.keptSerial != c.serial || e.keptJoint != e.handle || e.reaim )
	{
		const Box3DCompoundMember& ma = c.members[static_cast<size_t>( memberA )];
		const Box3DCompoundMember& mb = c.members[static_cast<size_t>( memberB )];
		const double pa[3] = { ma.lp[0], ma.lp[1], ma.lp[2] };
		const double pb[3] = { mb.lp[0], mb.lp[1], mb.lp[2] };
		b3dop::JointFrame fa, fb;
		if ( !world.jointWorldFramesAt( e.handle, pa, ma.lq, pb, mb.lq, fa, fb ) )
			return false;
		e.keptA = anchorFrameOf( fa, e.adjA );
		e.keptB = anchorFrameOf( fb, e.adjB );
		e.keptSerial = c.serial;
		e.keptJoint = e.handle;
	}
	return true;
}

} // namespace

bool compoundAnchorNow( const Box3DSharedState& st, const Box3DJointEntry& e, bool second, bool p64,
						b3dop::JointFrame& out )
{
	int member = -1;
	const Box3DCompound* c = compoundOfPiece( st, second ? e.bodyB : e.bodyA, member );
	if ( !c || !c->livePoseOk || c->serial != e.keptSerial || e.keptJoint != e.handle || !e.handle )
		return false;
	out = asStored( b3dop::placedFrame( c->livePose, second ? e.keptB : e.keptA ), p64 );
	return true;
}

namespace
{

// What markQuietJoints found among a network's joints this step.
struct JointsToWrite
{
	size_t active = 0; // joints not quiet
	// those with a rest length or local frames to write (writeMadeJoints), in
	// primitive order
	std::vector<Box3DJointEntry*> made;
	bool impact = false; // some write a Glue's `impact`
	uint32_t types = 0;	 // a bit per JointType of the live joints with readings
};

// Joints whose bodies are both at rest and were already written that way, and
// joints that broke and had their last values written: their frames and
// feedback cannot have changed, so this step does not write them. Also sums up
// what the others will write.
JointsToWrite markQuietJoints( const Box3DSharedState& st, const std::vector<Box3DJointEntry*>& entries )
{
	const std::vector<uint8_t>& moved = st.joints.movedBodies;
	std::atomic<size_t> active{ 0 };
	std::atomic<uint32_t> types{ 0 };
	std::atomic<bool> impact{ false };
	// New joints are few (sticky lines come a few a frame among thousands), so
	// they are listed here rather than found by a second walk of every entry.
	std::vector<size_t> made;
	std::mutex madeMutex;
	// One entry per iteration: the world is only read and each iteration writes
	// its own entry; the sums are kept per block.
	auto block = [&]( size_t begin, size_t end ) {
		size_t n = 0;
		uint32_t t = 0;
		bool g = false;
		std::vector<size_t> m;
		for ( size_t i = begin; i < end; ++i )
		{
			Box3DJointEntry* e = entries[i];
			// A bond inside a compound joins parked bodies, flagged with their
			// compound's body. A world end that follows its animated anchor is a
			// kinematic body of its own (Box3DJointEntry::anchorBody), not the
			// entry's 0.
			const bool anchorMoves = bodyMoved( moved, e->anchorBody );
			const bool asleep =
				e->handle && !anchorMoves && !bodyMoved( moved, e->bodyA ) && !bodyMoved( moved, e->bodyB );
			const bool impactPending = e->glue && e->extra && e->glueImpact != e->impactWritten;
			const bool madePending = e->writeLocal || e->madeRestLength >= 0.0f;
			// (a Glue's impact decays each step until it reaches zero)
			const bool nothingPending =
				!madePending && !e->switchFrames && ( !e->glue || ( e->extra && !impactPending ) );
			// A joint that broke has no frames or feedback left to write, only a
			// Glue's final impact.
			const bool spent = e->broken && !e->handle && nothingPending;
			e->quiet = spent || ( asleep && e->asleepWritten && e->wrote && nothingPending );
			e->asleepWritten = asleep;
			if ( e->quiet )
				continue;
			++n;
			if ( madePending )
				m.push_back( i );
			if ( e->glue && e->inCompound )
			{
				// Its readings are zeros; only a changed impact is written.
				g = g || impactPending;
				continue;
			}
			g = g || ( e->glue && e->extra );
			if ( e->handle )
				t |= 1u << static_cast<unsigned>( e->type );
		}
		if ( n )
			active.fetch_add( n, std::memory_order_relaxed );
		if ( t )
			types.fetch_or( t, std::memory_order_relaxed );
		if ( !m.empty() )
		{
			const std::lock_guard<std::mutex> lock( madeMutex );
			made.insert( made.end(), m.begin(), m.end() );
		}
		if ( g )
			impact.store( true, std::memory_order_relaxed );
	};
	constexpr size_t kMinParallelQuiet = 512;
	if ( entries.size() < kMinParallelQuiet )
		block( 0, entries.size() );
	else
		UTparallelFor( UT_BlockedRange<size_t>( 0, entries.size(), 256 ),
					   [&]( const UT_BlockedRange<size_t>& r ) { block( r.begin(), r.end() ); } );
	JointsToWrite out;
	out.active = active.load();
	out.types = types.load();
	std::sort( made.begin(), made.end() );
	out.made.reserve( made.size() );
	for ( size_t i : made )
		out.made.push_back( entries[i] );
	out.impact = impact.load();
	return out;
}

// A sub-stage of Live Frames and Feedback, opened only with a solver: the joints
// a threshold switch writes (applyThresholdBreaks) are outside that stage, where a
// nested event would have no parent event (perf-monitor.md).
struct LiveFramesStage
{
	const SIM_Solver* solver;
	std::optional<UT_PerfMonAutoSolveEvent> event;
	// Ends the open sub-stage and opens `name`.
	void start( const char* name )
	{
		event.reset();
		if ( solver )
			event.emplace( solver, name );
	}
	void stop()
	{
		event.reset();
	}
};

// Where a written network's live anchors go: current_P / current_orient on its
// points, made if missing.
struct AnchorHandles
{
	GA_RWHandleV3D pos;
	GA_RWHandleQ orient;

	AnchorHandles( GU_Detail* gdp, bool p64 )
	{
		// A new current_orient is 0,0,0,0 on every point: "not written" for the
		// points of joints that are not live (see NetworkReader::live).
		// World positions: 64-bit beside a 64-bit P.
		ensurePointFloat( gdp, kCurrentP, 3, false, p64 ? GA_STORE_REAL64 : GA_STORE_REAL32 );
		ensurePointFloat( gdp, kCurrentOrient, 4, true );
		pos.bind( gdp, GA_ATTRIB_POINT, kCurrentP );
		orient.bind( gdp, GA_ATTRIB_POINT, kCurrentOrient );
	}
	bool isValid() const
	{
		return pos.isValid() && orient.isValid();
	}
	void hardenPages() const
	{
		pos.getAttribute()->hardenAllPages();
		orient.getAttribute()->hardenAllPages();
	}
	void bumpDataIds() const
	{
		pos.getAttribute()->bumpDataId();
		orient.getAttribute()->bumpDataId();
	}
};

// The primitive attributes the joints' readings go into, made if missing: the
// four every joint has, a Glue's impact, then those of the joint types there are.
// A handle that is null is not written. Made serially, before the parallel pass.
class ReadingHandles
{
public:
	ReadingHandles( GU_Detail* gdp, const JointsToWrite& todo )
	{
		myScalars.reserve( 16 );
		const int forceI = add( gdp, "force" ), distI = add( gdp, "distance" ), torqueI = add( gdp, "torque" ),
				  angleI = add( gdp, "angle" );
		const int impactI = todo.impact ? add( gdp, kImpact ) : -1;
		int extraI[b3dop::kJointTypeCount][b3dop::JointFeedback::kMaxExtra];
		for ( int t = 0; t < b3dop::kJointTypeCount; ++t )
		{
			std::fill( std::begin( extraI[t] ), std::end( extraI[t] ), -1 );
			if ( !( todo.types & ( 1u << static_cast<unsigned>( t ) ) ) )
				continue;
			const char* names[b3dop::JointFeedback::kMaxExtra];
			bool isAngle[b3dop::JointFeedback::kMaxExtra];
			const int n = b3dop::jointFeedbackExtras( static_cast<b3dop::JointType>( t ), names, isAngle );
			for ( int k = 0; k < n; ++k )
				extraI[t][k] = add( gdp, names[k] );
		}
		// Pointers only now: adding one may move the others.
		force = handle( forceI );
		distance = handle( distI );
		torque = handle( torqueI );
		angle = handle( angleI );
		impact = handle( impactI );
		for ( int t = 0; t < b3dop::kJointTypeCount; ++t )
			for ( int k = 0; k < b3dop::JointFeedback::kMaxExtra; ++k )
				extra[t][k] = handle( extraI[t][k] );
	}
	ReadingHandles( const ReadingHandles& ) = delete;
	ReadingHandles& operator=( const ReadingHandles& ) = delete;

	void hardenPages() const
	{
		for ( const auto& [name, h] : myScalars )
			if ( h.isValid() )
				h.getAttribute()->hardenAllPages();
	}
	void bumpDataIds() const
	{
		for ( const auto& [name, h] : myScalars )
			if ( h.isValid() )
				h.getAttribute()->bumpDataId();
	}

	const GA_RWHandleF* force;
	const GA_RWHandleF* distance;
	const GA_RWHandleF* torque;
	const GA_RWHandleF* angle;
	const GA_RWHandleF* impact;
	const GA_RWHandleF* extra[b3dop::kJointTypeCount][b3dop::JointFeedback::kMaxExtra]; // per joint type

private:
	// The index of the attribute's handle (types share some names).
	int add( GU_Detail* gdp, const char* name )
	{
		for ( size_t i = 0; i < myScalars.size(); ++i )
			if ( std::string_view( myScalars[i].first ) == name )
				return static_cast<int>( i );
		if ( !gdp->findPrimitiveAttribute( name ) )
			gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, name, 1 );
		myScalars.emplace_back( name, GA_RWHandleF( gdp, GA_ATTRIB_PRIMITIVE, name ) );
		return static_cast<int>( myScalars.size() - 1 );
	}
	const GA_RWHandleF* handle( int i ) const
	{
		const GA_RWHandleF* h = i >= 0 ? &myScalars[static_cast<size_t>( i )].second : nullptr;
		return h && h->isValid() ? h : nullptr;
	}

	std::vector<std::pair<const char*, GA_RWHandleF>> myScalars;
};

// Joints share anchor points (a fracture's ~15 per piece): each point is
// written once, after the pass, from the lowest entry that writes it (the
// value index * 2 + end), so no two threads write one point and which joint's
// anchor is kept does not depend on timing.
class AnchorWriters
{
public:
	static constexpr uint32_t kNone = UINT32_MAX;

	explicit AnchorWriters( size_t points )
		: myWriters( points )
	{
		for ( auto& w : myWriters )
			w.store( kNone, std::memory_order_relaxed );
	}
	size_t size() const
	{
		return myWriters.size();
	}
	void claim( GA_Offset pt, uint32_t writer )
	{
		std::atomic<uint32_t>& w = myWriters[static_cast<size_t>( pt )];
		uint32_t cur = w.load( std::memory_order_relaxed );
		while ( writer < cur && !w.compare_exchange_weak( cur, writer, std::memory_order_relaxed ) )
		{
		}
	}
	uint32_t of( size_t point ) const
	{
		return myWriters[point].load( std::memory_order_relaxed );
	}

private:
	std::vector<std::atomic<uint32_t>> myWriters;
};

// The parallel pass over a network's joints. Each joint reads the world (read-only
// calls may run in parallel) and writes its own entry and its own primitive; its two
// points are claimed here and written after the pass (writeAnchorPoints).
struct JointWritePass
{
	const b3dop::Box3DWorld& world;
	const Box3DSharedState& st;
	const PrimExists& primOk;
	const ReadingHandles& readings;
	AnchorWriters& writers;
	const bool framesOk; // the anchors can be written
	const bool p64;
	std::atomic<bool> anyAtPoint{ false }; // some bond was placed per point (pointWritten is then needed)

	void writeJoint( Box3DJointEntry& e, size_t index )
	{
		if ( e.quiet || !primOk( e.prim ) )
			return;
		b3dop::JointState js;
		const bool haveState = placeAnchors( e, index, js );
		if ( e.glue && e.inCompound )
			writeCompoundGlue( e );
		else
			writeReadings( e, haveState ? &js : nullptr );
	}

private:
	// The live frames: where the joint's anchors are now, into its entry, and its two
	// points claimed. True if `js` was read from the joint.
	bool placeAnchors( Box3DJointEntry& e, size_t index, b3dop::JointState& js )
	{
		GA_Offset pts[2];
		if ( !framesOk || !primOk.twoPoints( e.prim, pts ) )
			return false;
		// A bond inside a compound: its anchors are placed once per point after
		// the pass, from the bond that writes the point (a fracture's pieces each
		// anchor about 15 bonds, all at that point).
		const bool atPoint = e.inCompound && compoundBondReady( world, st, e );
		const bool compoundGlue = e.glue && e.inCompound;
		const bool haveState = !atPoint && liveJointState( world, st, e, !compoundGlue, js );
		if ( haveState )
		{
			// The anchors, not the frames (SideFX data may offset the frames from
			// them).
			e.wroteA = asStored( anchorFrameOf( js.a, e.adjA ), p64 );
			e.wroteB = asStored( anchorFrameOf( js.b, e.adjB ), p64 );
		}
		if ( atPoint || haveState )
		{
			e.wrote = true;
			e.wroteAtPoint = atPoint;
			if ( atPoint && !anyAtPoint.load( std::memory_order_relaxed ) )
				anyAtPoint.store( true, std::memory_order_relaxed );
		}
		else if ( !e.switchFrames )
			return false;		// broken, or never made
		e.switchFrames = false; // (switched: wroteA / wroteB are set already)
		for ( uint32_t k = 0; k < 2; ++k )
			writers.claim( pts[k], static_cast<uint32_t>( index ) * 2 + k );
		return haveState;
	}

	// A weld inside a compound carries nothing: zeros once, then `impact` when it
	// changed.
	void writeCompoundGlue( Box3DJointEntry& e ) const
	{
		if ( !e.extra )
			return;
		if ( !e.feedbackZeroed )
		{
			for ( const GA_RWHandleF* h : { readings.force, readings.distance, readings.torque, readings.angle } )
				if ( h )
					h->set( e.prim, 0.0f );
			e.feedbackZeroed = true;
		}
		if ( e.glueImpact != e.impactWritten && readings.impact )
		{
			readings.impact->set( e.prim, e.glueImpact );
			e.impactWritten = e.glueImpact;
		}
	}

	// `js`: the joint's state if placeAnchors read it, else its readings are asked of
	// Box3D here.
	void writeReadings( Box3DJointEntry& e, const b3dop::JointState* js ) const
	{
		const GA_Offset prim = e.prim;
		e.feedbackZeroed = false;
		if ( readings.impact && e.glue && e.extra )
		{
			readings.impact->set( prim, e.glueImpact );
			e.impactWritten = e.glueImpact;
		}
		b3dop::JointFeedback rd;
		float angle;
		if ( js )
		{
			rd = js->feedback;
			// A world end is identity, as its rest rotation is, even when the joint
			// has it on a moving anchor's body (followWorldAnchor).
			static const float kIdentity[4] = { 0, 0, 0, 1 };
			angle = angleSinceRest( e, e.bodyA ? js->rotA : kIdentity, e.bodyB ? js->rotB : kIdentity );
		}
		else
		{
			if ( !e.carriesNothing && !world.jointFeedback( activeJoint( e ), e.type, rd ) )
				return;
			angle = angleSinceRest( world, e, rd.angularSeparation );
		}
		if ( readings.force )
			readings.force->set( prim, b3dop::length3( rd.force ) );
		if ( readings.distance )
			readings.distance->set( prim, anchorDistance( e, rd ) );
		if ( readings.torque )
			readings.torque->set( prim, b3dop::length3( rd.forceMoment ) );
		if ( readings.angle )
			readings.angle->set( prim, angle );
		const auto& extra = readings.extra[static_cast<int>( e.type )];
		for ( int k = 0; k < rd.extraCount; ++k )
			if ( extra[k] )
				extra[k]->set( prim, rd.extraIsAngle[k] ? rd.extra[k] * b3dop::kRadToDeg : rd.extra[k] );
	}

	// How far apart the two anchors are now (the ones written to current_P), not
	// how far the joint is from satisfied.
	static float anchorDistance( const Box3DJointEntry& e, const b3dop::JointFeedback& rd )
	{
		if ( !e.wrote )
			return rd.linearSeparation;
		const double d[3] = { e.wroteA.pos[0] - e.wroteB.pos[0], e.wroteA.pos[1] - e.wroteB.pos[1],
							  e.wroteA.pos[2] - e.wroteB.pos[2] };
		return static_cast<float>( b3dop::length3( d ) );
	}
};

// Writes each claimed point's anchor from the joint that took it. `pointWritten` is
// large enough for the points of bonds placed here. True if any point was written.
bool writeAnchorPoints( const Box3DSharedState& st, const std::vector<Box3DJointEntry*>& entries,
						const AnchorWriters& writers, const AnchorHandles& anchors, bool p64, bool parallel,
						std::vector<b3dop::JointFrame>& pointWritten )
{
	std::atomic<bool> wroteFrames{ false };
	const auto writePoint = [&]( size_t p ) {
		const uint32_t v = writers.of( p );
		if ( v == AnchorWriters::kNone )
			return;
		const Box3DJointEntry* e = entries[v / 2];
		const bool second = ( v & 1 ) != 0;
		b3dop::JointFrame placed;
		const b3dop::JointFrame* f = second ? &e->wroteB : &e->wroteA;
		if ( e->wroteAtPoint )
		{
			// (compoundBondReady found its compound this pass)
			if ( !compoundAnchorNow( st, *e, second, p64, placed ) )
				return;
			pointWritten[p] = placed;
			f = &placed;
		}
		const GA_Offset pt = static_cast<GA_Offset>( p );
		anchors.pos.set( pt, box3dVec3D( f->pos ) );
		anchors.orient.set( pt, UT_QuaternionF( f->rot[0], f->rot[1], f->rot[2], f->rot[3] ) );
		if ( !wroteFrames.load( std::memory_order_relaxed ) ) // (one store, not one per point)
			wroteFrames.store( true, std::memory_order_relaxed );
	};
	box3dParallelFor( writers.size(), writePoint, parallel ? 0 : writers.size() + 1, 256 );
	return wroteFrames.load();
}

// After the step, for a written network, every joint that is not quiet in one
// parallel pass: the live frames, its anchors' current_P / current_orient set
// to where the joint's frames are now (P / orient stay as authored), and the
// readings on its primitive, under the Constraint Network DOP's names: force /
// distance for the linear part, torque / angle (radians) for the angular part,
// a Glue's impact, plus the per-type readings. Every attribute is made before the
// pass, and the pages it writes are hardened.
void writeJointResults( const b3dop::Box3DWorld& world, const Box3DSharedState& st, GU_Detail* gdp,
						const std::vector<Box3DJointEntry*>& entries, const PrimExists& primOk,
						const JointsToWrite& todo, std::vector<b3dop::JointFrame>& pointWritten,
						const SIM_Solver* solver )
{
	if ( todo.active == 0 )
		return;
	LiveFramesStage stage{ solver, {} };
	stage.start(
		"Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback}/{Making Attributes" );
	const bool p64 = box3dP64( gdp );
	const AnchorHandles anchors( gdp, p64 );
	const bool framesOk = anchors.isValid();
	const ReadingHandles readings( gdp, todo );

	constexpr size_t kMinParallelJoints = 256;
	const bool parallel = todo.active >= kMinParallelJoints;
	if ( parallel )
	{
		stage.start(
			"Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback}/{Hardening Pages" );
		if ( framesOk )
			anchors.hardenPages();
		readings.hardenPages();
	}

	stage.start(
		"Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback}/{Placing Joints" );
	AnchorWriters writers( framesOk ? static_cast<size_t>( gdp->getNumPointOffsets() ) : 0 );
	JointWritePass pass{ world, st, primOk, readings, writers, framesOk, p64 };
	box3dParallelFor(
		entries.size(), [&]( size_t i ) { pass.writeJoint( *entries[i], i ); }, parallel ? 0 : entries.size() + 1, 64 );

	stage.start(
		"Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback}/{Writing Anchors" );
	// Only a bond placed per point reads pointWritten back (an upstream edit is told
	// from it, Box3DJointSync's liveEdited), so the other joints' anchors are not
	// copied there: on a network of unshared points that was a write per point. A
	// point a bond no longer writes keeps its old value, which liveEdited checks
	// against the bond's own anchor anyway.
	if ( pass.anyAtPoint.load() && pointWritten.size() < writers.size() )
		pointWritten.resize( writers.size() );
	const bool wroteFrames = writeAnchorPoints( st, entries, writers, anchors, p64, parallel, pointWritten );
	stage.stop();

	// Only what was written changes its data id (anything watching these
	// attributes sees a change only when there is one).
	if ( wroteFrames )
		anchors.bumpDataIds();
	readings.bumpDataIds();
}

// Break Thresholds: the primitives findThresholdBreaks took. A primitive's joint,
// if it has one, breaks as one over its Breakable force does; then the
// primitive switches to its next_constraint_name with its next settings, or
// goes into the `broken` group (Delete Constraints: the Solver SOP's Constraint
// Geometry output removes that group unless Export Broken Constraints is on).
// A switched joint's anchors are written where its frames were. Returns the
// joints broken; sets `switched` if a constraint_name switched.
int applyThresholdBreaks( Box3DSharedState& st, GU_Detail* gdp, const std::vector<Box3DJointEntry*>& entries,
						  const std::vector<ThresholdHit>& hits, bool& switched,
						  std::vector<b3dop::JointFrame>& pointWritten )
{
	b3dop::Box3DWorld& world = st.world;
	const PrimExists primOk{ gdp };
	GA_RWHandleS conNameH( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	GA_RWHandleS nextH( gdp, GA_ATTRIB_PRIMITIVE, kNextConstraintName );
	const NextSettings next( gdp );
	const bool p64 = box3dP64( gdp );
	GA_PrimitiveGroup* grp = nullptr;
	std::vector<Box3DJointEntry*> moved; // switched joints whose anchors are written
	int broke = 0;
	bool renamed = false;
	for ( const ThresholdHit& hit : hits )
	{
		// (the entries are in primitive order: refreshNetworkEntries)
		const auto it = std::lower_bound( entries.begin(), entries.end(), hit.prim,
										  []( const Box3DJointEntry* e, GA_Offset p ) { return e->prim < p; } );
		Box3DJointEntry* e = it != entries.end() && ( *it )->prim == hit.prim ? *it : nullptr;
		if ( e && e->handle )
		{
			destroyBrokenJoint( world, *e );
			++broke;
		}
		else if ( e )
			e->broken = true; // never made: not made now either
		if ( hit.switchToNext && conNameH.isValid() && nextH.isValid() )
		{
			conNameH.set( hit.prim, nextH.get( hit.prim ) );
			nextH.set( hit.prim, UT_StringHolder() );
			applyNextSettings( gdp, next, hit.prim );
			renamed = true;
			if ( e )
			{
				switchToNextConstraint( world, *e, p64 );
				if ( e->switchFrames && !hit.thenBreak )
					moved.push_back( e );
			}
			if ( !hit.thenBreak )
				continue;
		}
		if ( !grp )
		{
			grp = gdp->findPrimitiveGroup( kBrokenGroup );
			if ( !grp )
				grp = gdp->newPrimitiveGroup( kBrokenGroup );
		}
		if ( grp )
			grp->addOffset( hit.prim );
	}
	if ( broke > 0 )
	{
		st.glue.dirty = true; // the Glue graph loses a bond
		st.glue.touchBonds();
	}
	if ( grp )
		grp->bumpDataId();
	if ( renamed )
	{
		conNameH.getAttribute()->bumpDataId();
		nextH.getAttribute()->bumpDataId();
		switched = true;
	}
	if ( !moved.empty() )
	{
		JointsToWrite todo;
		todo.active = moved.size();
		for ( Box3DJointEntry* e : moved )
			e->quiet = false;
		writeJointResults( world, st, gdp, moved, primOk, todo, pointWritten, nullptr );
	}
	return broke;
}

// Enable Aging: every constraint primitive's `age` (made if missing) grows by
// the time step.
void ageConstraints( GU_Detail* gdp, float dt )
{
	if ( !gdp->findPrimitiveAttribute( "age" ) )
		gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, "age", 1 );
	GA_RWHandleF age( gdp, GA_ATTRIB_PRIMITIVE, "age" );
	if ( !age.isValid() )
		return;
	for ( GA_Iterator it( gdp->getPrimitiveRange() ); !it.atEnd(); ++it )
		age.set( *it, age.get( *it ) + dt );
	age.getAttribute()->bumpDataId();
}

// One network's results into its (locked, writable) geometry. True if a
// constraint_name switched.
bool writeNetworkResults( const b3dop::Box3DWorld& world, const Box3DSharedState& st, GU_Detail* gdp,
						  const std::vector<Box3DJointEntry*>& entries, const std::vector<Box3DJointEntry*>* broken,
						  const JointsToWrite& todo, float ageDt, std::vector<b3dop::JointFrame>& pointWritten,
						  const SIM_Solver* solver )
{
	const PrimExists primOk{ gdp };
	const bool switched = broken && writeBrokenJoints( world, gdp, primOk, *broken );
	{
		UT_PerfMonAutoSolveEvent perf(
			solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback" );
		if ( !todo.made.empty() )
		{
			LiveFramesStage made{ solver, {} };
			made.start( "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Live Frames and Feedback}/{Saving "
						"Local Frames" );
			writeMadeJoints( world, gdp, todo.made, primOk );
		}
		writeJointResults( world, st, gdp, entries, primOk, todo, pointWritten, solver );
	}
	if ( ageDt > 0.0f )
		ageConstraints( gdp, ageDt );
	return switched;
}

} // namespace

void breakJointsInStep( Box3DSharedState& st )
{
	b3dop::Box3DWorld& world = st.world;
	std::vector<void*>& events = st.joints.stepBroken;
	world.brokenJoints( events );
	for ( void* p : events )
	{
		Box3DJointEntry* e = static_cast<Box3DJointEntry*>( p );
		if ( !e || !e->handle )
			continue; // already broken this frame
		destroyBrokenJoint( world, *e );
		st.joints.brokenThisFrame.push_back( e );
	}
}

int jointsAfterStep( Box3DSharedState& st, SIM_ObjectArray& objects, const SIM_Solver* solver )
{
	b3dop::Box3DWorld& world = st.world;

	EntriesByNetwork brokeIn; // network -> joints that broke
	int broke = breakJoints( st, brokeIn );
	refreshLivePoses( st );
	if ( !st.joints.networks.empty() )
	{
		UT_PerfMonAutoSolveEvent perf(
			solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Checking Quiet Joints" );
		markMovedBodies( st );
	}
	if ( st.joints.networkEntriesDirty && !st.joints.networks.empty() )
	{
		UT_PerfMonAutoSolveEvent perf( solver,
									   "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Listing Joints" );
		refreshNetworkEntries( st );
	}
	std::vector<ThresholdHit> hits;

	// ---- write-back: broken group / next_constraint_name, live frames, feedback
	// ----
	EntriesByNetwork& entriesOf = st.joints.networkEntries;
	for ( auto& [key, net] : st.joints.networks )
	{
		const auto broken = brokeIn.find( key );
		const bool anyBroken = broken != brokeIn.end();
		if ( net.visited != st.syncStamp )
			continue;
		// Break Thresholds; testAll: every constraint is tested, written or not.
		{
			UT_PerfMonAutoSolveEvent perf(
				solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Break Thresholds" );
			refreshNetworkBreaks( st.options.breakClock, net );
		}
		const bool thresholds = !net.breaks.rules.empty();
		const bool testAll = thresholds && net.breaks.testAll;
		const auto ents = entriesOf.find( key );
		if ( ents == entriesOf.end() && !anyBroken && !testAll )
			continue; // no joints to keep live, nothing broke
		static const std::vector<Box3DJointEntry*> kNone;
		const std::vector<Box3DJointEntry*>& entries = ents != entriesOf.end() ? ents->second : kNone;
		// Nothing broke, no age to add and every joint is as it was last written
		// (both bodies at rest): the geometry is left alone, with no write lock,
		// no new data ids and no fingerprint to take again.
		JointsToWrite todo;
		{
			UT_PerfMonAutoSolveEvent perf(
				solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Checking Quiet Joints" );
			todo = markQuietJoints( st, entries );
		}
		const bool needWrite = anyBroken || st.options.constraintAgeDt > 0.0f || todo.active > 0;
		if ( !needWrite && !testAll )
			continue;
		// Nothing else to write: the thresholds are tested on the geometry as it is
		// first, so a network they take nothing from is not copied for writing.
		if ( !needWrite )
		{
			UT_PerfMonAutoSolveEvent perf(
				solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Break Thresholds" );
			hits.clear();
			if ( const SIM_Geometry* rgeo = networkGeometry( objects, net ) )
			{
				SIM_GeometryAutoReadLock rlock( rgeo );
				if ( const GU_Detail* rgdp = rlock.getGdp() )
					findThresholdBreaks( net.breaks, st.options.breakClock, rgdp, nullptr, hits );
			}
			if ( hits.empty() )
				continue;
		}
		SIM_GeometryCopy* geo = nullptr;
		{
			UT_PerfMonAutoSolveEvent perf(
				solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Copying Geometry" );
			geo = writableNetworkGeometry( objects, net );
		}
		net.writable = geo != nullptr;
		if ( !geo )
			continue;
		bool switched = false;
		{
			SIM_GeometryAutoWriteLock lock( geo );
			GU_Detail* gdp = &lock.getGdp();
			switched = writeNetworkResults( world, st, gdp, entries, anyBroken ? &broken->second : nullptr, todo,
											st.options.constraintAgeDt, net.pointWritten, solver );
			if ( thresholds )
			{
				UT_PerfMonAutoSolveEvent perf(
					solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Break Thresholds" );
				// After the readings are written: the thresholds read them. Only the
				// joints whose readings changed can newly pass one, unless every
				// constraint is tested (Box3DNetworkBreaks::testAll).
				findThresholdBreaks( net.breaks, st.options.breakClock, gdp, testAll ? nullptr : &entries, hits );
				if ( !hits.empty() )
					broke += applyThresholdBreaks( st, gdp, entries, hits, switched, net.pointWritten );
			}
		}
		// A switched constraint_name is our write too, but one to read: the next
		// sync makes its joint.
		if ( switched )
			rereadNetwork( net );
		else
			keepNetworkRead( objects, net, solver );
	}
	return broke;
}
