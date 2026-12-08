// Box3DWorldInternal.h
//
// What the Box3DWorld*.cpp files share: the world's private state and a few
// Box3D conversions. It includes Box3D headers, so only those files include it.
#pragma once

#include "Box3DDebug.h"
#include "Box3DWorld.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <box3d/box3d.h>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace b3dop
{

struct SharedHull
{
	b3HullData* hull = nullptr;
	float volume = 0.0f;
	size_t bytes = 0;
	~SharedHull()
	{
		if ( hull )
			b3DestroyHull( hull );
	}
};
using HullRef = std::shared_ptr<const SharedHull>;

struct MeshTopologyFree
{
	void operator()( b3MeshTopology* topology ) const
	{
		b3DestroyMeshTopology( topology );
	}
};

// A mesh shape's user data when it has overrides or material slots
// (createMeshShape): the mesh's own overrides and each slot's (slots[k - 1] is
// slot k's), interned. Owned with the body's geometry.
struct MeshTag
{
	const ShapeOverrides* own = nullptr;
	std::vector<const ShapeOverrides*> slots;
};

// A body's number in setNoCollideGroups, and its place in Impl::noCollideBodies.
struct NoCollideEntry
{
	BodyHandle body = 0;
	int group = 0;
	size_t listed = 0;
};

// A body's number in the no-collide table (Impl::noCollide), 0 for none.
inline int noCollideGroupOf( const std::vector<NoCollideEntry>& table, BodyHandle h )
{
	const size_t i = static_cast<size_t>( b3LoadBodyId( h ).index1 );
	return i < table.size() && table[i].body == h ? table[i].group : 0;
}

struct Box3DWorld::Impl
{
	b3WorldId worldId = b3_nullWorldId;
	WorldSettings settings;
	std::shared_ptr<TaskRunner> tasks; // host threads (null: Box3D's own pool); outlives worldId
	int liveBodies = 0;				   // every live body
	// speedSetSinceStep: the fastest point speed given since the last step. Target
	// transforms of distinct bodies may be set from several threads at once.
	std::atomic<float> speedSet{ 0.0f };
	bool trackSpeeds = true; // setTrackSetSpeeds
	void noteSpeed( float speed )
	{
		float was = speedSet.load( std::memory_order_relaxed );
		while ( speed > was && !speedSet.compare_exchange_weak( was, speed, std::memory_order_relaxed ) )
		{
		}
	}
	std::vector<std::pair<BodyHandle, BodyHandle>>
		hitPairs; // updateHitEvents(): (lower, higher) handle, sorted, unique

	// Shared hulls this world found or built since the last pruneHulls()
	// (findHull may run on several threads, hence the lock; most calls only
	// read).
	std::shared_mutex held_mutex;
	std::unordered_map<HullId, HullRef> held;

	HullRef heldHull( HullId id )
	{
		std::shared_lock<std::shared_mutex> lock( held_mutex );
		auto it = held.find( id );
		return it == held.end() ? nullptr : it->second;
	}
	void hold( HullId id, const HullRef& ref )
	{
		std::unique_lock<std::shared_mutex> lock( held_mutex );
		held.emplace( id, ref );
	}

	// Bodies whose transform is brought up to date only when read
	// (Box3DWorld::setLazyPose): the epoch each was last made current at. The map
	// changes only in serial code, the values in reads from any thread.
	std::unordered_map<BodyHandle, std::atomic<uint64_t>> lazyPose;
	std::atomic<uint64_t> lazyEpoch{ 1 };
	std::atomic<size_t> lazyCount{ 0 };
	std::mutex lazyMutex; // refreshes one at a time
	std::function<void( BodyHandle )> poseRefresher;

	// The world end of joints with a null BodyHandle: shapeless static bodies made on
	// first use and not counted in liveBodies, one per cell of kAnchorCell (the cell
	// holding the origin is at the origin). A joint's world end sits on the body of
	// the cell its frame is in, so the frame is a small float offset from it and
	// the joint solves the same far from the origin. anchorCells: cell -> body;
	// anchorIds: the same bodies by stored id, for isAnchor.
	static constexpr double kAnchorCell = 256.0;
	std::map<std::array<int64_t, 3>, b3BodyId> anchorCells;
	std::unordered_set<uint64_t> anchorIds;

	bool isAnchor( b3BodyId id ) const
	{
		return !anchorIds.empty() && anchorIds.count( b3StoreBodyId( id ) ) != 0;
	}

	// The anchor body for a frame at world position `pos`, made when there is none yet.
	b3BodyId anchorAt( const double pos[3] );

	// Triangle meshes and height fields for static colliders. Box3D keeps a
	// pointer to the b3MeshData / b3HeightFieldData (it does not clone them), so
	// we own them: freed after their body is destroyed, or after the world.
	// Meshes are shared by content (createMeshShape): one b3MeshData per
	// distinct mesh, with a count of the bodies using it; a shape's scale is
	// its own.
	struct SharedMesh
	{
		b3MeshData* data = nullptr;
		int users = 0;
		// What it was built from, to tell a hash collision from the same mesh.
		std::vector<float> xyz;
		std::vector<int32_t> tris;
		std::vector<uint8_t> slots; // per-triangle material slots (empty: all 0)
		float weld = 0.0f;
		uint64_t topologyKey = 0;	  // hash of tris and slots
		std::vector<int32_t> skipped; // three indices per degenerate triangle, which the mesh does not hold
		float treeCost = 0.0f;		  // the lowest b3GetMeshTreeCost since its tree was built (0: not refitted yet)
		// The triangles' adjacency, found on the first refit that works and handed along the refits after it. A
		// mesh that stops changing keeps it (about the size of its triangles twice over) until it is freed.
		std::unique_ptr<b3MeshTopology, MeshTopologyFree> topology;
	};
	std::unordered_map<uint64_t, SharedMesh> sharedMeshes; // by content hash
	bool meshesChange = false;							   // setMeshesChange
	// Meshes whose last body went while meshesChange is on, which the next ones
	// with the same triangles are refitted from, by topologyKey and first in first
	// out, so pieces made again in the same order each get their own tree. Freed
	// when it is set again.
	std::unordered_map<uint64_t, std::deque<SharedMesh>> retiredMeshes;
	int meshRefits = 0; // meshRefitCount
	// Sets made.data to `verts` on the tree of a retired mesh with made's triangles,
	// which is used up, and made's treeCost and skipped with it; false if there is
	// none or its tree does not suit the new shape.
	bool refitRetiredMesh( const std::vector<b3Vec3>& verts, SharedMesh& made );
	// Sets made.data (and skipped) to a mesh built from scratch from made's triangles,
	// slots and weld; false if Box3D refuses it.
	bool buildMesh( std::vector<b3Vec3>& verts, SharedMesh& made ) const;
	void freeRetiredMeshes()
	{
		for ( const auto& kv : retiredMeshes )
			for ( const SharedMesh& m : kv.second )
				b3DestroyMesh( m.data );
		retiredMeshes.clear();
	}
	struct OwnedGeometry
	{
		std::vector<uint64_t> meshKeys; // one per mesh shape, into sharedMeshes
		std::vector<b3HeightFieldData*> heightFields;
		std::vector<b3CompoundData*> compounds;			// baked compounds (createCompoundShape), freed with it
		std::vector<std::unique_ptr<MeshTag>> meshTags; // the user data of its mesh shapes that have one
	};

	// The shared mesh for this content (made and registered with no user yet if
	// new), and its key; null if it cannot be built. Call useMesh when a shape or
	// a compound holds it, dropUnusedMesh if the caller ends up not using it.
	SharedMesh* acquireMesh( const float* xyz, int vertexCount, const int32_t* triangles, int triangleCount,
							 float weldTolerance, const uint8_t* slotIndices, uint64_t& key );
	void dropUnusedMesh( uint64_t key );
	std::unordered_map<BodyHandle, OwnedGeometry> bodyGeometry;

	// setNoCollideGroups: each body's number, by body index (the handle tells a
	// reused index from the body it was set for), which Box3D's custom filter
	// reads from its worker threads; and the bodies with one.
	std::vector<NoCollideEntry> noCollide;
	std::vector<BodyHandle> noCollideBodies;

	// The ShapeOverrides shapes point at through their user data (null: none),
	// one per distinct set, by hashShapeOverrides, with a count of the shapes
	// and mesh slots using it (shapes copied by copyShapesByHandle share it);
	// the last user frees it. Only changed while shapes are made or destroyed,
	// which Box3D allows on one thread at a time.
	struct PooledOverrides : ShapeOverrides
	{
		uint64_t key = 0;
		int users = 0;
	};
	std::unordered_multimap<uint64_t, std::unique_ptr<PooledOverrides>> shapeTags;
	// The pooled copy of `in` cleaned, with one user more; null for none.
	const ShapeOverrides* internOverrides( const ShapeOverrides* in );
	// One user more or fewer of a pooled override (null: nothing).
	void retainOverrides( const ShapeOverrides* o );
	void releaseOverrides( const ShapeOverrides* o );
	// A destroyed mesh's overrides and slots, or a non-mesh shape's (call
	// before destroying it; a mesh's go with its MeshTag).
	void releaseTag( const MeshTag& tag );
	void releaseShapeOverrides( b3ShapeId s );
	// `made` if it is a shape, else null with its overrides released.
	bool keptIfMade( b3ShapeId made, const ShapeOverrides* o );

	void releaseOwned( OwnedGeometry& g )
	{
		// Compounds point at their meshes (not at the hulls: those are cloned).
		for ( b3CompoundData* c : g.compounds )
			b3DestroyCompound( c );
		g.compounds.clear();
		for ( const uint64_t key : g.meshKeys )
		{
			const auto it = sharedMeshes.find( key );
			if ( it != sharedMeshes.end() && --it->second.users <= 0 )
			{
				if ( meshesChange && it->second.weld == 0.0f )
					retiredMeshes[it->second.topologyKey].push_back( std::move( it->second ) );
				else
					b3DestroyMesh( it->second.data );
				sharedMeshes.erase( it );
			}
		}
		for ( b3HeightFieldData* hf : g.heightFields )
			b3DestroyHeightField( hf );
		for ( const std::unique_ptr<MeshTag>& tag : g.meshTags )
			releaseTag( *tag );
		g.meshKeys.clear();
		g.heightFields.clear();
		g.meshTags.clear();
	}

	// The meshes and height fields a body's shapes used. Call after the body or
	// its shapes are destroyed.
	void releaseBodyResources( BodyHandle body )
	{
		auto it = bodyGeometry.find( body );
		if ( it == bodyGeometry.end() )
			return;
		releaseOwned( it->second );
		bodyGeometry.erase( it );
	}
	void destroyAllMeshes()
	{
		for ( auto& kv : bodyGeometry )
			releaseOwned( kv.second );
		bodyGeometry.clear();
		B3D_DEBUG_LOG_IF( !sharedMeshes.empty(), "%zu shared mesh(es) still held at teardown (user count off)",
						  sharedMeshes.size() );
		for ( auto& kv : sharedMeshes )
			b3DestroyMesh( kv.second.data );
		sharedMeshes.clear();
		freeRetiredMeshes();
	}
};

// Non-finite components become 0 (Box3D asserts on them, and a NaN velocity
// spreads to the body's position and its broad-phase bounds).
inline b3Vec3 finiteVec3( const float v[3] )
{
	b3Vec3 out;
	out.x = std::isfinite( v[0] ) ? v[0] : 0.0f;
	out.y = std::isfinite( v[1] ) ? v[1] : 0.0f;
	out.z = std::isfinite( v[2] ) ? v[2] : 0.0f;
	return out;
}

inline b3Quat makeQuat( const float q[4] ) // x, y, z, w
{
	b3Quat r;
	r.v.x = q[0];
	r.v.y = q[1];
	r.v.z = q[2];
	r.s = q[3];
	return r;
}

inline void storeQuat( const b3Quat& q, float out[4] )
{
	out[0] = q.v.x;
	out[1] = q.v.y;
	out[2] = q.v.z;
	out[3] = q.s;
}

inline void storeVec3( const b3Vec3& v, float out[3] )
{
	out[0] = v.x;
	out[1] = v.y;
	out[2] = v.z;
}

// ---- conversions and helpers every Box3DWorld*.cpp uses
// ---------------------------

// Every shape of a body (newest first), into a reused scratch vector.
inline int bodyShapes( b3BodyId id, std::vector<b3ShapeId>& out )
{
	const int n = b3Body_GetShapeCount( id );
	out.resize( static_cast<size_t>( n > 0 ? n : 0 ) );
	return n > 0 ? b3Body_GetShapes( id, out.data(), n ) : 0;
}

// b3Pos is float, or double with BOX3D_DOUBLE_PRECISION; these work either way.
inline b3Pos makePos( const double p[3] )
{
	b3Pos r;
	r.x = static_cast<decltype( r.x )>( p[0] );
	r.y = static_cast<decltype( r.y )>( p[1] );
	r.z = static_cast<decltype( r.z )>( p[2] );
	return r;
}

inline b3BodyId Box3DWorld::Impl::anchorAt( const double pos[3] )
{
	std::array<int64_t, 3> cell{ 0, 0, 0 };
	double at[3] = { 0.0, 0.0, 0.0 };
	for ( int i = 0; i < 3; ++i )
	{
		const double c = std::round( pos[i] / kAnchorCell );
		if ( std::fabs( c ) < 1.0e15 )
		{
			cell[static_cast<size_t>( i )] = static_cast<int64_t>( c );
			at[i] = c * kAnchorCell;
		}
	}
	const auto found = anchorCells.find( cell );
	if ( found != anchorCells.end() )
		return found->second;
	b3BodyDef def = b3DefaultBodyDef();
	def.type = b3_staticBody;
	def.position = makePos( at );
	const b3BodyId id = b3CreateBody( worldId, &def );
	anchorCells.emplace( cell, id );
	anchorIds.insert( b3StoreBodyId( id ) );
	return id;
}

inline b3Vec3 makeVec3( const float* v ) // null -> origin
{
	b3Vec3 r;
	r.x = v ? v[0] : 0.0f;
	r.y = v ? v[1] : 0.0f;
	r.z = v ? v[2] : 0.0f;
	return r;
}

// A unit quaternion from any input (zero, non-finite or off-unit values become
// a valid rotation): Box3D asserts on anything else.
inline b3Quat cleanQuat( const float q[4] )
{
	float c[4] = { q[0], q[1], q[2], q[3] };
	sanitizeQuat( c );
	return makeQuat( c );
}

inline void storePos( const b3Pos& p, double out[3] )
{
	out[0] = static_cast<double>( p.x );
	out[1] = static_cast<double>( p.y );
	out[2] = static_cast<double>( p.z );
}

// Box3D asserts on a negative or non-finite rolling resistance and tangent
// velocity: clean them (the rolling resistance with nonNegOr).
inline void cleanTangent( const float in[3], float out[3] )
{
	const bool ok = finite3( in );
	for ( int i = 0; i < 3; ++i )
		out[i] = ok ? in[i] : 0.0f;
}

// A shape's user data is its ShapeOverrides (Impl::internOverrides), or for a
// mesh its MeshTag; nothing else uses it. Null is none.
inline const MeshTag* meshTag( b3ShapeId s )
{
	void* ud = b3Shape_GetUserData( s );
	return ud && b3Shape_GetType( s ) == b3_meshShape ? static_cast<const MeshTag*>( ud ) : nullptr;
}

inline const ShapeOverrides* shapeOverrides( b3ShapeId s )
{
	void* ud = b3Shape_GetUserData( s );
	if ( !ud )
		return nullptr;
	if ( b3Shape_GetType( s ) == b3_meshShape )
		return static_cast<const MeshTag*>( ud )->own;
	return static_cast<const ShapeOverrides*>( ud );
}

// A surface material with the fields `o` sets in place (null: unchanged).
inline void applySurface( const ShapeOverrides* o, b3SurfaceMaterial& m )
{
	if ( !o )
		return;
	if ( o->has( ShapeOverrides::Friction ) )
		m.friction = o->friction;
	if ( o->has( ShapeOverrides::Restitution ) )
		m.restitution = o->restitution;
	if ( o->has( ShapeOverrides::RollingResistance ) )
		m.rollingResistance = o->rollingResistance;
	if ( o->has( ShapeOverrides::TangentVelocity ) )
		m.tangentVelocity = makeVec3( o->tangentVelocity );
}

// edit(material, keep) on each of a shape's materials (a mesh's slots, else
// its one), keep(field) true where the shape or the slot overrides the field;
// what changed is set again. True if anything did.
template <class Edit> bool editShapeMaterials( b3ShapeId s, const Edit& edit )
{
	const ShapeOverrides* o = shapeOverrides( s );
	const MeshTag* tag = meshTag( s );
	const int slots = tag ? static_cast<int>( tag->slots.size() ) : 0;
	bool changed = false;
	for ( int k = 0; k <= slots; ++k )
	{
		const ShapeOverrides* slot = k > 0 ? tag->slots[static_cast<size_t>( k - 1 )] : nullptr;
		const auto keep = [&]( ShapeOverrides::Field f ) { return ( o && o->has( f ) ) || ( slot && slot->has( f ) ); };
		const b3SurfaceMaterial old = slots ? b3Shape_GetMeshSurfaceMaterial( s, k ) : b3Shape_GetSurfaceMaterial( s );
		b3SurfaceMaterial m = old;
		edit( m, keep );
		if ( m.friction == old.friction && m.restitution == old.restitution &&
			 m.rollingResistance == old.rollingResistance && m.tangentVelocity.x == old.tangentVelocity.x &&
			 m.tangentVelocity.y == old.tangentVelocity.y && m.tangentVelocity.z == old.tangentVelocity.z )
			continue;
		// A set drops the shape's recycled contacts, so only what changes is set.
		if ( slots )
			b3Shape_SetMeshMaterial( s, m, k );
		else
			b3Shape_SetSurfaceMaterial( s, m );
		changed = true;
	}
	return changed;
}

inline float shapeDensityScale( b3ShapeId s )
{
	const ShapeOverrides* o = shapeOverrides( s );
	return o ? o->densityScale : 1.0f;
}

} // namespace b3dop
