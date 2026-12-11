// Box3DShapeBuild.h
//
// Packed primitives, collision source geometry and building shapes
// (Box3DShapeBuild.cpp).
#pragma once

#include "core/Box3DShapes.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DHoudiniUtil.h"

#include <GA/GA_Iterator.h>
#include <GA/GA_Types.h>
#include <GU/GU_Detail.h>
#include <GU/GU_DetailHandle.h>
#include <GU/GU_PackedFragment.h>
#include <GU/GU_PrimPacked.h>
#include <UT/UT_Matrix4.h>
#include <cstdint>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

struct Box3DWiringHash;

namespace box3dsolver
{

// ---- packed primitives (Box3DShapeBuild.cpp) ----

struct PackedInfo
{
	const GU_PrimPacked* prim = nullptr; // null: a plain point
	GA_Offset primOff = GA_INVALID_OFFSET;
	double P[3] = { 0, 0, 0 };	   // the pivot in world space
	double pivot[3] = { 0, 0, 0 }; // in the packed geometry's space; filled by readPackedPivot only
	double m4[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	double m3[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 }; // m4's upper 3x3
	float rot[4] = { 0, 0, 0, 1 };				  // rotation split out of m4's 3x3
	double scale[3] = { 1, 1, 1 };
};

bool splitPackedMatrix( const double m3[9], float q[4], double scale[3] );
void composePackedMatrix( const float q[4], const double sc[3], double out[9] );
// Packed points' Bullet convention (docs/agents/bodies.md, "Rest
// transform"): `orient` is the rotation since `restxform`
// (box3dRestToAbsolute).
bool restRotation( const UT_Matrix4F& m, float q[4] );
void fetchFull4( const GU_PrimPacked& p, double out[16] );
void setLocal3( GU_PrimPacked& p, const double m[9] );
PackedInfo getPackedInfo( const GU_Detail* gdp, GA_Offset ptoff );
void readPackedPivot( PackedInfo& pk );

// ---- collision source geometry and shapes (Box3DShapeBuild.cpp) ----

// A piece's own settings, from primitive attributes inside packed geometry
// (kPieceSourceAttribs): the shape it is fitted as (Convex: a hull, as a piece
// without one is) and its density scale, surface and filter.
struct PieceSettings
{
	b3dop::ShapeType shape = b3dop::ShapeType::Convex;
	b3dop::ShapeOverrides own;

	bool operator==( const PieceSettings& o ) const
	{
		return shape == o.shape && own == o.own;
	}
};

// One piece's points in their own space, as xyz relative to `origin` (so a
// 64-bit P far from the origin keeps its precision in float).
struct NamedPiece
{
	std::string name;
	double origin[3] = { 0, 0, 0 }; // box3dPieceOrigin: zero unless P is 64-bit
	bool originSet = false;
	std::vector<GA_Offset> points; // while collecting (finishPieces reads and drops them)
	std::vector<float> samples;	   // quadric primitives' surface points
								   // (Box3DQuadrics.h), added to xyz
	// The piece is one Sphere primitive of uniform scale (sphereValid, after
	// finishPieces): its centre and radius in the source's space, built as a
	// Box3D sphere instead of a hull.
	int primCount = 0;
	bool sphereValid = false;
	// The piece's own settings (kPieceSourceAttribs); `ownSettings` once its
	// first primitive with any of them was read.
	PieceSettings settings;
	bool ownSettings = false;
	bool unknownShape = false; // kPieceShapeAttrib named no shape: a hull, with a warning
	double sphereCentre[3] = { 0, 0, 0 };
	double sphereRadius = 0;
	std::vector<float> xyz;
	uint64_t hash = 0; // of xyz and origin

	// The origin from `pt` (of `gdp`), once: before the piece's first point or
	// sample is added.
	void setOrigin( const GU_Detail* gdp, GA_Offset pt )
	{
		if ( !originSet )
			box3dPieceOrigin( gdp, pt, origin );
		originSet = true;
	}

	// Point k (xyz index / 3) in the source's space.
	void point( size_t k, double out[3] ) const
	{
		for ( size_t c = 0; c < 3; ++c )
			out[c] = static_cast<double>( xyz[3 * k + c] ) + origin[c];
	}
};

struct PieceGroup
{
	std::vector<NamedPiece> pieces;
	std::unordered_map<std::string, size_t> byName;
	uint64_t hash = 0; // of all pieces: the merged hull's key

	NamedPiece& piece( const std::string& name )
	{
		auto it = byName.find( name );
		if ( it == byName.end() )
		{
			it = byName.emplace( name, pieces.size() ).first;
			pieces.emplace_back();
			pieces.back().name = name;
		}
		return pieces[it->second];
	}
};

// Some piece has points (a group whose first piece is empty is still usable).
inline bool anyPieceNonEmpty( const PieceGroup& g )
{
	for ( const NamedPiece& np : g.pieces )
		if ( !np.xyz.empty() )
			return true;
	return false;
}

void collectPieces( const GU_Detail* gdp, PieceGroup& out );
void collectConnectedPieces( const GU_Detail* gdp, const GA_Range& prims, PieceGroup& out );

// A triangle mesh: xyz per vertex, three vertex indices per triangle. In a
// ShapeSources entry the source's own space and Houdini's winding; in a Piece
// body-local with Box3D's (counter-clockwise front faces).
struct MeshPiece
{
	double origin[3] = { 0, 0, 0 }; // a source's xyz is relative to it (box3dTriangulate)
	std::vector<float> xyz;
	std::vector<int32_t> tris;
	// The pieces' own settings (PieceSettings) per triangle, empty when none
	// has any. slot[t]: triangle t's material (b3dop::MeshMaterials), 0 the
	// body's and k > 0 slots[k - 1], the friction, bounce and tangent velocity a
	// piece sets. group[t]: its filter, filters[group[t]] (filters[0] the
	// body's), as a filter cannot be per triangle: one mesh shape per group.
	std::vector<uint8_t> slot;
	std::vector<b3dop::ShapeOverrides> slots;
	std::vector<uint32_t> group;
	std::vector<b3dop::ShapeOverrides> filters;
	bool slotsCapped = false; // more distinct materials than kMaxMeshMaterialSlots: the rest the body's
};

struct SourceSummary;

// A map whose values are built once, outside the map lock. get() returns the
// value for a key, inserting a default one if missing (shared lock for a hit,
// exclusive only to insert); the caller then builds it with std::call_once on
// a once_flag in V, so different keys build in parallel and the same key
// builds once. Values never move (unordered_map nodes), so references stay
// valid while others insert.
template <class K, class V, class Hash> class OnceCache
{
public:
	V& get( const K& key )
	{
		{
			std::shared_lock<std::shared_mutex> lock( myMutex );
			const auto it = myMap.find( key );
			if ( it != myMap.end() )
				return it->second;
		}
		std::unique_lock<std::shared_mutex> lock( myMutex );
		return myMap.try_emplace( key ).first->second;
	}

private:
	std::shared_mutex myMutex;
	std::unordered_map<K, V, Hash> myMap;
};

struct SourceKeyHash
{
	size_t operator()( const std::pair<const GU_Detail*, GA_Offset>& k ) const
	{
		return static_cast<size_t>( b3dop::mixHash( reinterpret_cast<uintptr_t>( k.first ),
													static_cast<uint64_t>( static_cast<int64_t>( k.second ) ) ) );
	}
	size_t operator()( const GU_Detail* k ) const
	{
		return static_cast<size_t>( b3dop::mixHash( reinterpret_cast<uintptr_t>( k ), 0 ) );
	}
};

// Collision source geometry (what is packed in each point's primitive), cached
// for one syncObject() call. Thread-safe: the shape pre-pass plans points in
// parallel.
struct ShapeSources
{
	// Per distinct source detail; the handle keeps the detail (the key) alive.
	struct InnerEntry
	{
		GU_ConstDetailHandle handle;
		PieceGroup pieces;			  // grouped by the `name` attribute
		PieceGroup connected;		  // one piece per set of connected primitives
		std::once_flag piecesOnce;	  // guards handle + pieces
		std::once_flag connectedOnce; // guards connected
	};
	using SourceKey = std::pair<const GU_Detail*, GA_Offset>;
	OnceCache<const GU_Detail*, InnerEntry, SourceKeyHash> inner;
	// Fragments: (shared source detail, first primitive offset) -> that
	// fragment's piece.
	OnceCache<SourceKey, InnerEntry, SourceKeyHash> fragments;

	// The primitive's source detail. A packed fragment shares the WHOLE source
	// detail (detailPtr) with every fragment of it and stands for its own
	// primitives in it. Not getPackedDetail(): for a fragment that is a different
	// detail from the one getPrimitiveRange() indexes, so the range's offsets
	// picked the wrong primitives or none (none: the pscale * scale box).
	static GU_ConstDetailHandle sourceHandle( const GU_PrimPacked& prim, const GU_PackedFragment* frag )
	{
		return frag ? frag->detailPtr() : prim.getPackedDetail();
	}
	// GU_PackedFragment does not expose its attribute value; its primitive range
	// does identify it (no two fragments of one source share a primitive).
	// GA_INVALID_OFFSET for a non-fragment.
	static GA_Offset fragmentFirst( const GU_PackedFragment* frag )
	{
		if ( !frag )
			return GA_INVALID_OFFSET;
		const GA_Iterator first( frag->getPrimitiveRange() );
		return first.atEnd() ? GA_INVALID_OFFSET : *first;
	}

	// The source's summary, if one was recorded for it (no geometry is read).
	static std::shared_ptr<const SourceSummary> summary( const GU_PrimPacked& prim, bool connected );

	// The primitive's pieces (by `name`, or connected sets), or null. Records the
	// summary.
	const PieceGroup* innerPieces( const GU_PrimPacked& prim, bool connected );

	// The primitive's polygons as triangles (fan-triangulated, source space,
	// Houdini winding), or null if it has none. Per source detail / fragment.
	struct TriEntry
	{
		GU_ConstDetailHandle handle;
		std::shared_ptr<const MeshPiece> mesh;
		std::once_flag once;
	};
	OnceCache<SourceKey, TriEntry, SourceKeyHash> triangles;
	std::shared_ptr<const MeshPiece> innerTriangles( const GU_PrimPacked& prim );
};

// A value that changes with the points packed in `prim`, how its primitives join them, and its packed pivot.
// `wiring` keeps the primitives' walk between calls.
uint64_t packedShapeSignature( const GU_PrimPacked& prim, ShapeSources& sources, Box3DWiringHash& wiring );

// One collision piece: a hull, a box / sphere / capsule, or (a static `concave`
// point) a triangle mesh.
struct Piece
{
	bool isHull = false;
	b3dop::HullId hull = 0;
	b3dop::ShapeSpec spec;
	std::shared_ptr<const MeshPiece> mesh; // set: a mesh (static bodies only)
	float volume = 0.0f;
	// The piece's own density scale, surface and filter (PieceSettings), never
	// a merged hull's. A mesh's holds only its filter (its surface is in its
	// MeshPiece's slots).
	b3dop::ShapeOverrides own;
};

struct BuiltShapes
{
	std::vector<Piece> pieces;
	// The pieces' volumes, each times its density scale: the body's mass is its
	// density times this, so a set mass gives every piece its share.
	float totalVolume = 0.0f;
	const char* note = nullptr; // set when something fell back
	bool mesh = false;			// static-only pieces: one triangle mesh, a ground or a compound
	bool compound = false; // the pieces (hulls and primitives) are the children of one baked compound; mesh is set too
};

// staticMesh: the body will be static, so `concave` becomes a triangle mesh of
// the packed polygons (Houdini's clockwise front faces). No polygons: hulls as
// usual.
BuiltShapes buildShapes( b3dop::Box3DWorld& world, ShapeSources& src, b3dop::ShapeType type, bool hullPerConnected,
						 float pscale, const float scale[3], const PackedInfo& pk, bool autofit,
						 const b3dop::PrimOverrides& ov, bool staticMesh = false,
						 const b3dop::GroundSize& ground = b3dop::GroundSize() );
BuiltShapes buildWholeObjectShapes( b3dop::Box3DWorld& world, const GU_Detail* gdp, const double m[16],
									const double pivot[3], b3dop::ShapeType type, bool hullPerConnected,
									bool staticMesh = false );

} // namespace box3dsolver
