// Box3DPointShapes.h
//
// A point's shape plan, and what one syncObject() scan shares (Box3DPointShapes.cpp).
#pragma once

#include "solver/Box3DAgent.h"
#include "solver/Box3DPointBody.h"
#include "solver/Box3DShapeBuild.h"
#include "solver/Box3DSolverInternal.h"
#include "solver/Box3DSourceSync.h"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <unordered_map>

namespace box3dsolver
{

struct SyncCounts;

// A point's `bullet_georep` via the shared-string handle (an int read), each
// distinct handle parsed once per scan (handles are per attribute table, so the
// map is per scan). Without the shared-string interface the string is parsed
// directly.
struct GeorepLookup
{
	const GA_Attribute* attr = nullptr;
	const GA_AIFSharedStringTuple* aif = nullptr;
	struct Parsed
	{
		bool ok = false;
		b3dop::ShapeType type = b3dop::ShapeType::Box;
	};
	std::shared_mutex mutex; // get() runs in the parallel shape pre-pass
	std::unordered_map<int64_t, Parsed> byHandle;
	uint64_t generation = 0; // which scan's handles the thread memos hold

	void bind( const PointAttrs& a )
	{
		attr = a.georep.isValid() ? a.georep.getAttribute() : nullptr;
		aif = attr ? attr->getAIFSharedStringTuple() : nullptr;
		static std::atomic<uint64_t> next{ 1 };
		generation = next.fetch_add( 1 );
	}

	// False (out untouched) when missing, empty or unknown.
	bool get( const PointAttrs& a, GA_Offset off, b3dop::ShapeType& out )
	{
		if ( !attr )
			return false;
		if ( !aif )
			return b3dop::parseShapeType( a.georep.get( off ), out );
		const GA_StringIndexType handle = aif->getHandle( attr, off, 0 );
		if ( handle == GA_INVALID_STRING_INDEX )
			return false;
		const int64_t key = static_cast<int64_t>( handle );
		// The thread's last answer first: the points of a scan mostly share one
		// handle, and a shared lock taken by every thread for every point is a
		// contended cache line.
		struct Memo
		{
			uint64_t generation = 0;
			int64_t key = 0;
			Parsed parsed;
		};
		thread_local Memo memo;
		if ( memo.generation == generation && memo.key == key )
		{
			if ( memo.parsed.ok )
				out = memo.parsed.type;
			return memo.parsed.ok;
		}
		{
			// Nearly every call finds its handle: read under a shared lock.
			std::shared_lock<std::shared_mutex> lock( mutex );
			const auto it = byHandle.find( key );
			if ( it != byHandle.end() )
			{
				memo = { generation, key, it->second };
				if ( it->second.ok )
					out = it->second.type;
				return it->second.ok;
			}
		}
		Parsed p;
		p.ok = b3dop::parseShapeType( aif->getTableString( attr, handle ), p.type );
		{
			std::unique_lock<std::shared_mutex> lock( mutex );
			byHandle.emplace( key, p ); // another thread may have added it: same value
		}
		memo = { generation, key, p };
		if ( p.ok )
			out = p.type;
		return p.ok;
	}
};

// What every point of one syncObject() scan shares.
struct ScanContext
{
	Box3DSharedState& st;
	b3dop::Box3DWorld& world;
	const GU_Detail* gdp;
	const PointAttrs& a;
	const b3dop::BodySettings& node;
	const bool anyPrims; // else no packed points
	// Crowd agent primitives in the geometry (isAgentPrim is checked only then),
	// and the points' `active_agent` array: an agent with elements is a ragdoll.
	bool anyAgentPrims = false;
	GA_ROHandleIA activeAgent;
	// The slots' cached rest rotations describe the current `restxform`.
	bool restReuse = false;
	// The slots' `bid` came from resolveAutoIds (an `id` made by the solver), not from the attribute alone.
	bool idsResolved = false;
	// P is 64-bit: a rest position comes from `pivot` (P at rest) rather than
	// from the float `restxform` (computeRestInit).
	const bool p64;
	// `pivot`: P at rest, and where a new rest undoes `orient` about.
	GA_ROHandleV3D restPivot;
	GA_ROHandleI wasAnimated;  // kWasAnimatedName
	GA_ROHandleV3 anchorScale; // kAnchorScaleName
	GA_ROHandleI sourceState;  // kSourceStateName
	ShapeSources sources;
	GeorepLookup georep;

	ScanContext( Box3DSharedState& state, const GU_Detail* g, const PointAttrs& attrs, const b3dop::BodySettings& n )
		: st( state )
		, world( state.world )
		, gdp( g )
		, a( attrs )
		, node( n )
		, anyPrims( g->getNumPrimitives() > 0 )
		, p64( box3dP64( g ) )
	{
		restPivot = GA_ROHandleV3D( g, GA_ATTRIB_POINT, "pivot" );
		wasAnimated = GA_ROHandleI( g, GA_ATTRIB_POINT, kWasAnimatedName );
		anchorScale = GA_ROHandleV3( g, GA_ATTRIB_POINT, kAnchorScaleName );
		sourceState = GA_ROHandleI( g, GA_ATTRIB_POINT, kSourceStateName );
		georep.bind( a );
		anyAgentPrims = hasAgentPrims( g );
		activeAgent = GA_ROHandleIA( g->findIntArray( GA_ATTRIB_POINT, "active_agent" ) );
	}

	// The point's packed primitive with its pivot (what building shapes needs).
	PackedInfo packedInfo( GA_Offset off ) const
	{
		PackedInfo pk = anyPrims ? getPackedInfo( gdp, off ) : PackedInfo();
		readPackedPivot( pk );
		return pk;
	}

	// The point's changeable settings.
	b3dop::BodyProps props( GA_Offset off ) const
	{
		return readDynamicProps( node, a, off );
	}
};

// A point's shapes, plus their signature and scale key.
struct ShapePlan
{
	b3dop::ShapeType type = b3dop::ShapeType::Box;
	// Bodies planned from one source (an instance run) share it: a copy is a
	// reference count, not a heap allocation of its own.
	std::shared_ptr<const BuiltShapes> built;
	// No pieces for `none` (or before it is set).
	const BuiltShapes& shapes() const
	{
		static const BuiltShapes kNone;
		return built ? *built : kNone;
	}
	bool plannedStatic = false; // planned for a static body (concave: a mesh)
	uint64_t sig = 0;
	bool autoScale = false;
	double sizeKey[3] = { 1, 1, 1 };
};

// Point attributes that replace a Box3D Data value the user changed, on an
// object with a Box3D Data node. RBD Packed Object writes several of them onto
// every point from its own parameters (mass, density, computemass, friction,
// bounce in Houdini 22.0), so a Box3D Data value set for those does nothing;
// this makes that visible. A value left at its default is not reported: then
// the attribute is the only setting (the Box3D Packed Object writes the
// settings that differ from the defaults as attributes, and its Box3D Data
// keeps them all at the defaults). Reported once per object: on its first full
// scan, and again only if the set changes. (`active` is left out: it only takes
// over Body Type when 0.)
void noteOverriddenData( const GU_Detail* gdp, Box3DObjectSync& os, SyncCounts& c, const b3dop::BodySettings& node );

// A point's shapes from its current attributes and packed geometry. Only the
// hull cache is touched, no body.
ShapePlan planShapes( ScanContext& ctx, GA_Offset off, int64_t bodyId, const PackedInfo& pk, bool staticBody );

} // namespace box3dsolver
