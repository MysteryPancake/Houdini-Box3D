// Box3DBodyState.h
//
// The solver's per-body state: the body mirror (what a point's body was last
// given), the per-object sync records and fingerprint, point slots and queued
// writes, and affector bodies.
#pragma once

#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DMotionMath.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DAttribNames.h"
#include "solver/Box3DSparsePoints.h"

#include <GA/GA_Types.h>
#include <GU/GU_AgentLayer.h>
#include <GU/GU_AgentShapeLib.h>
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// One body's pose and velocity as last given to / read from Box3D (DOP terms).
// Compared with the point to detect edits by other nodes.
struct Box3DBodyPose
{
	double pos[3] = { 0, 0, 0 };
	float rot[4] = { 0, 0, 0, 1 }; // x, y, z, w
	float lin[3] = { 0, 0, 0 };
	float ang[3] = { 0, 0, 0 }; // radians per second
};

struct Box3DObjectSync;

// What a body stands for, set when it is made.
enum class Box3DBodyKind : uint8_t
{
	Piece, // a point of the object's geometry
	// A whole DOP object as one body (RBD Object etc., syncWholeObject): no
	// point; its pose lives in the object's Position data, about `pivot`.
	WholeObject,
	// One rig transform of a crowd agent ragdoll (Box3DAgent.cpp): no point of
	// its own (pointOff is -1); the agent's point is `pointId` / 4096.
	AgentTransform,
};

// What an inactive piece follows, as a kinematic body.
enum class Box3DFollows : uint8_t
{
	Nothing,
	Point, // its point (`animated`)
	// Its source SOP, as a `deforming` piece the source moved (kSourceDeformMoved): its point is not marked
	// kWasAnimatedName, so given `animated` it still counts as joining the followers.
	Source,
};

// The shapes a body has, and what they were built from: read when a scan
// compares them with the point.
struct Box3DShapeRecord
{
	uint64_t sig = 0;							   // a rebuild giving the same signature is a no-op
	float volume = 0.0f;						   // total shape volume
	b3dop::ShapeType type = b3dop::ShapeType::Box; // as planned; an RBD Object's or an agent's is not kept
	b3dop::ShapeForm form = b3dop::ShapeForm::Movable;
	// `none`, or a rebuild left no shape: always static. Apart from `form`, which
	// is still the plan's after a rebuild that failed.
	bool missing = false;
	bool forStatic = false;			 // the body type they were planned for (dependsOnStatic)
	bool followScale = false;		 // convex / concave: rebuilt when the scale changes
	double sizeKey[3] = { 1, 1, 1 }; // the scale they were built at

	bool staticOnly() const
	{
		return form != b3dop::ShapeForm::Movable;
	}
	bool bakedCompound() const
	{
		return form == b3dop::ShapeForm::BakedCompound;
	}
	// Other shapes on a static body than on a moving one (a mesh or baked
	// compound for hulls, a ground for a box): rebuilt when that changes.
	bool dependsOnStatic() const
	{
		return type == b3dop::ShapeType::Concave || type == b3dop::ShapeType::Compound ||
			   type == b3dop::ShapeType::Plane;
	}
};

// A piece's part in a compound body (Box3DCompoundSync.cpp).
struct Box3DGluedPiece
{
	enum class State : uint8_t
	{
		Free,
		Parked, // its own body is disabled and the compound moves it
		Edited, // parked, and another node changed the point's pose: the compound is dissolved before the next step
	};
	State state = State::Free;
	bool idListed = false; // in Box3DCompoundState::idKeys
	int idShown = -2;	   // the `compound_id` last queued for the point (-1 shown, -2 never queued)
	// This step's velocity of the piece, from its compound (the write-back reads
	// it in place of its own, parked body's).
	float lin[3] = { 0, 0, 0 };
	float ang[3] = { 0, 0, 0 };
};

// What a whole object's last scan worked out from its geometry, reused while the
// key it was made for holds (0: not worked out).
struct Box3DWholeObjectCache
{
	uint64_t pivotKey = 0;	// Box3DBodyMirror::pivot
	uint64_t boundsKey = 0; // the bounding box sizes bounding-box inertia uses
	float boundsExtents[3] = { 0, 0, 0 };
};

struct Box3DBodyMirror : Box3DBodyPose
{
	// Overwrites the pose part only (position, orientation, velocities), leaving
	// the rest as is.
	void setPose( const Box3DBodyPose& pose )
	{
		static_cast<Box3DBodyPose&>( *this ) = pose;
	}

	// The fields are in the order the per-step passes touch them: the pose and
	// the hot fields first (the write-back, forces, Impacts and the sync's quiet
	// check read these for every moved body, in Box3D's order rather than the
	// slab's), the settings the body was built from last. Keep new per-step
	// fields in the first part.

	// ---- hot: read or written every step ----

	// The body's handle and the type the solver last set.
	b3dop::BodyHandle handle = 0;
	b3dop::BodySettings::Type type = b3dop::BodySettings::Type::Dynamic;
	Box3DBodyKind kind = Box3DBodyKind::Piece;
	Box3DFollows follows = Box3DFollows::Nothing;
	int objectId = 0;
	uint64_t stamp = 0; // syncStamp of the last sync that saw it
	// Where this frame's merged move event of the body is in
	// Box3DSharedState::moves, valid when moveStamp is the frame's syncStamp
	// (merging the events of a frame's steps).
	uint64_t moveStamp = 0;
	size_t moveSlot = 0;
	// Its object's record (stable: objectSync is node-based).
	Box3DObjectSync* sync = nullptr;

	// The body's point, refreshed by every sync, so the write-back needs no
	// lookup. Box3D's body user data points at this entry, so entries never move
	// (Box3DMirrorMap keeps them in a deque) and are only erased with their
	// body.
	int64_t pointOff = -1;	 // GA_Offset of the point in the object's geometry
	int64_t pointId = 0;	 // the `id` attribute, else the point number
	int64_t pointIndex = -1; // point number at the last scan (Impacts data)
	int64_t primOff = -1;	 // GA_Offset of the point's packed primitive

	bool awake = true; // the value of `awake` as last read from or written to the point
	// A point `force` / `torque` was applied to it in the last step that visited
	// it (Box3DForces.cpp: the body is woken once when it ends).
	bool pointForced = false;
	bool driven = false; // given a target last step (velocity to clear)
	bool packed = false;
	// The point has a rest: restRot, restPos and anchorScale are its. An agent's
	// bodies have restRot alone, and leave this false.
	bool hasRest = false;
	// Whether the packed primitive's 3x3 mirrors (its determinant is negative):
	// composing a new one keeps it. The write-back never changes it, and every
	// scan sets it again.
	bool mirrored = false;
	// The sync that made this agent body fresh (from the pose, not restored from
	// the arrays): its joints wait a step, as Bullet's (0: none).
	uint64_t agentFreshStamp = 0;
	Box3DGluedPiece glued;

	// Packed: the rotation of the point's `restxform` (read when the body was
	// made, or the rotation it was made with when the solver sets restxform), so
	// the write-back can write `orient` as the rotation since rest.
	float restRot[4] = { 0, 0, 0, 1 };
	// The point's packed primitive's 3x3 as the last sync read it (reused by the
	// write-back), with the 3x3's per-row scale, which the write-back keeps.
	double rowScale[3] = { 1, 1, 1 };

	// ---- cold: what the body was built from, read when a scan compares ----

	// The settings the body was built with or last given (attribute, else the
	// Box3D Data value), so a scan calls only the setters for what differs.
	b3dop::BodyProps props;
	Box3DShapeRecord shapes;

	// A whole object's or an agent transform's centre, which its pose is about
	// (object space).
	double pivot[3] = { 0, 0, 0 };
	Box3DWholeObjectCache wholeCache;

	// restPos: the body's origin at rest (the packed pivot through restxform).
	double restPos[3] = { 0, 0, 0 };
	// The `pscale` times `scale` baked into the piece as the body was made, else
	// 1: joint anchors on a packed piece are scaled by it about restPos
	// (scaledToPiece).
	float anchorScale[3] = { 1, 1, 1 };

	bool dynamic() const
	{
		return type == b3dop::BodySettings::Type::Dynamic;
	} // written back
	bool wholeObject() const
	{
		return kind == Box3DBodyKind::WholeObject;
	}
	bool agentTransform() const
	{
		return kind == Box3DBodyKind::AgentTransform;
	}
	bool animated() const
	{
		return follows != Box3DFollows::Nothing;
	}
	bool inCompound() const
	{
		return glued.state != Box3DGluedPiece::State::Free;
	}
	// The point is still packed and has a rest to measure from.
	bool packedRest() const
	{
		return packed && hasRest;
	}
};

// The body mirror: entries in a slab of fixed-size chunks (entries never move,
// which the cached Box3DPointSlot::entry pointers and Box3D's body user data
// rely on; a std::deque would put each of these large entries in a block of its
// own) with a free list, so live entries stay together in memory and iteration
// walks the slab. A key -> slot index table (open addressing, linear probing,
// no allocation per entry) serves the lookups that miss the cache. An entry
// lives until erase(); its slot is then reset and reused.
class Box3DMirrorMap
{
public:
	struct Ref
	{
		Box3DBodyMirror* entry = nullptr;
		uint32_t index = 0;	   // for erase()
		bool inserted = false; // new, default-constructed
	};

	Box3DMirrorMap() = default;
	Box3DMirrorMap( const Box3DMirrorMap& ) = delete;
	Box3DMirrorMap& operator=( const Box3DMirrorMap& ) = delete;
	~Box3DMirrorMap()
	{
		for ( size_t i = 0; i < used_; ++i )
			at( i ).~Slot();
		for ( Slot* chunk : chunks_ )
			std::allocator<Slot>().deallocate( chunk, kChunk );
	}

	size_t size() const
	{
		return count_;
	}

	// A rough heap size: the entries, the free list and the key table.
	size_t bytes() const
	{
		return chunks_.size() * kChunk * sizeof( Slot ) + free_.capacity() * sizeof( uint32_t ) +
			   table_.capacity() * sizeof( Bucket );
	}

	// Room for `n` entries without growing the table or the slab. A big slab is
	// memory nothing has touched yet, so `parallel(count, f)`, which runs f(i)
	// for every i < count (on several threads if it likes), allocates its chunks
	// and touches their pages: the first touch is then not one thread's. The
	// entries are made when they are handed out, so they are in the cache then.
	template <class P> void reserve( size_t n, const P& parallel )
	{
		growFor( n );
		const size_t want = ( n + kChunk - 1 ) / kChunk;
		if ( want <= chunks_.size() )
			return;
		const size_t first = chunks_.size();
		chunks_.resize( want, nullptr );
		parallel( want - first, [&]( size_t i ) {
			Slot* chunk = std::allocator<Slot>().allocate( kChunk );
			char* bytes = reinterpret_cast<char*>( chunk );
			for ( size_t off = 0; off < kChunk * sizeof( Slot ); off += 4096 )
				bytes[off] = 0;
			chunks_[first + i] = chunk;
		} );
	}
	void reserve( size_t n )
	{
		reserve( n, []( size_t count, const auto& f ) {
			for ( size_t i = 0; i < count; ++i )
				f( i );
		} );
	}

	Box3DBodyMirror* find( uint64_t key )
	{
		const uint32_t s = lookup( key );
		return s == kEmpty ? nullptr : &at( s ).entry;
	}
	const Box3DBodyMirror* find( uint64_t key ) const
	{
		const uint32_t s = lookup( key );
		return s == kEmpty ? nullptr : &at( s ).entry;
	}

	// The entry for `key`, inserted (default-constructed) if missing.
	Ref tryEmplace( uint64_t key )
	{
		growFor( count_ + 1 );
		const size_t mask = table_.size() - 1;
		size_t b = hashOf( key ) & mask;
		Ref r;
		while ( table_[b].slot != kEmpty )
		{
			if ( table_[b].key == key )
			{
				r.index = table_[b].slot;
				r.entry = &at( r.index ).entry;
				return r;
			}
			b = ( b + 1 ) & mask;
		}
		if ( !free_.empty() )
		{
			r.index = free_.back();
			free_.pop_back();
		}
		else
		{
			r.index = static_cast<uint32_t>( used_ );
			if ( used_ == chunks_.size() * kChunk )
				chunks_.push_back( std::allocator<Slot>().allocate( kChunk ) );
			new ( &chunks_[used_ / kChunk][used_ % kChunk] ) Slot();
			++used_;
		}
		table_[b] = { key, r.index };
		++count_;
		Slot& s = at( r.index );
		s.key = key;
		s.live = true;
		r.entry = &s.entry;
		r.inserted = true;
		return r;
	}

	void erase( uint32_t index )
	{
		Slot& s = at( index );
		removeKey( s.key );
		s.entry = Box3DBodyMirror(); // so a reused slot starts clean
		s.live = false;
		free_.push_back( index );
	}

	// Erases every entry for which f(entry) is true; returns how many.
	template <class F> size_t eraseIf( F&& f )
	{
		size_t n = 0;
		for ( size_t i = 0; i < used_; ++i )
			if ( at( i ).live && f( at( i ).entry ) )
			{
				erase( static_cast<uint32_t>( i ) );
				++n;
			}
		return n;
	}

private:
	struct Slot
	{
		Box3DBodyMirror entry;
		uint64_t key = 0;
		bool live = false;
	};
	static constexpr size_t kChunk = 1024;	// entries per chunk
	static constexpr uint32_t kEmpty = ~0u; // an unused bucket
	struct Bucket
	{
		uint64_t key = 0;
		uint32_t slot = kEmpty;
	};

	static size_t hashOf( uint64_t key )
	{
		return static_cast<size_t>( b3dop::mixHash( b3dop::kHashSeed, key ) );
	}

	uint32_t lookup( uint64_t key ) const
	{
		if ( table_.empty() )
			return kEmpty;
		const size_t mask = table_.size() - 1;
		for ( size_t b = hashOf( key ) & mask; table_[b].slot != kEmpty; b = ( b + 1 ) & mask )
			if ( table_[b].key == key )
				return table_[b].slot;
		return kEmpty;
	}

	// The table holds at most 70% full buckets: grown (to a power of two) when
	// `n` entries would pass that.
	void growFor( size_t n )
	{
		if ( !table_.empty() && n * 10 <= table_.size() * 7 )
			return;
		size_t cap = 16;
		while ( n * 10 > cap * 7 )
			cap *= 2;
		if ( cap <= table_.size() )
			return;
		std::vector<Bucket> old;
		old.swap( table_ );
		table_.assign( cap, Bucket() );
		const size_t mask = cap - 1;
		for ( const Bucket& o : old )
		{
			if ( o.slot == kEmpty )
				continue;
			size_t b = hashOf( o.key ) & mask;
			while ( table_[b].slot != kEmpty )
				b = ( b + 1 ) & mask;
			table_[b] = o;
		}
	}

	// Takes `key` out and shifts the entries after it back, so no probe run is
	// broken and no tombstone is left.
	void removeKey( uint64_t key )
	{
		if ( table_.empty() )
			return;
		const size_t mask = table_.size() - 1;
		size_t i = hashOf( key ) & mask;
		while ( table_[i].slot != kEmpty && table_[i].key != key )
			i = ( i + 1 ) & mask;
		if ( table_[i].slot == kEmpty )
			return;
		for ( size_t j = i;; )
		{
			j = ( j + 1 ) & mask;
			if ( table_[j].slot == kEmpty )
				break;
			const size_t home = hashOf( table_[j].key ) & mask;
			// An entry whose home lies cyclically in (i, j] stays where it is.
			const bool stays = i <= j ? ( i < home && home <= j ) : ( i < home || home <= j );
			if ( stays )
				continue;
			table_[i] = table_[j];
			i = j;
		}
		table_[i] = Bucket();
		--count_;
	}

	Slot& at( size_t i )
	{
		return chunks_[i / kChunk][i % kChunk];
	}
	const Slot& at( size_t i ) const
	{
		return chunks_[i / kChunk][i % kChunk];
	}

	std::vector<Slot*> chunks_; // raw storage; the first used_ slots are made
	size_t used_ = 0;			// slots handed out (live or on the free list)
	std::vector<uint32_t> free_;
	std::vector<Bucket> table_;
	size_t count_ = 0;
};

// A point's `restxform` split into its rotation (restRotation), kept on its
// slot while the attribute's data id is unchanged. `ok` false: the matrix was
// unset or degenerate.
struct Box3DRestCache
{
	bool known = false;
	bool ok = false;
	float rot[4] = { 0, 0, 0, 1 };
};

// What a point belongs to.
enum class Box3DPointKind : uint8_t
{
	Loose,	// no primitive
	Packed, // a packed primitive
	// A primitive that is not packed (a polygon's point): no body
	// (docs/agents/bodies.md, "Unpacked geometry").
	UnpackedPrim,
	Agent, // a crowd agent: no body
	// A crowd agent whose `active_agent` has elements: no body of its own either,
	// but one per rig transform with a collision shape (syncAgentBodies).
	AgentRagdoll,
};

// What the parallel pass did for a point (stampQuietSlots).
enum class Box3DSlotDone : uint8_t
{
	Nothing, // left to the apply pass
	Settled, // nothing to apply, its entry is stamped: the apply pass only lists it
	Driven,	 // the same for an animated body whose target it set (driveSlot): an edit, and the body is driven
};

// One point as syncObject() reads it. Kept between steps; `entry` caches the
// mirror entry while the point's offset and key are unchanged (all slots are
// dropped when an entry is erased).
struct Box3DPointSlot
{
	GA_Offset off = GA_INVALID_OFFSET;
	int64_t bid = 0;
	uint64_t key = 0;
	Box3DBodyMirror* entry = nullptr;
	Box3DBodyPose cur;
	Box3DRestCache rest;
	bool ok = false;		  // readPointState succeeded (P is finite)
	bool badVelocity = false; // v or w was not finite (read as zero)
	bool active = true;
	Box3DFollows follows = Box3DFollows::Nothing;
	Box3DPointKind kind = Box3DPointKind::Loose;
	Box3DSlotDone done = Box3DSlotDone::Nothing;
	int64_t index = 0; // point number
	int64_t primOff = -1;
	double m3[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	double rowScale[3] = { 1, 1, 1 }; // m3's per-row scale
	// This scan's shape decisions (pass 1) and pre-built shape plan (-1: none).
	bool deforming = false;	  // `deforming`
	bool refitWanted = false; // bullet_autofit_valid == 0
	bool rebuild = false;	  // an existing body whose shapes are rebuilt
	bool staticBody = false;  // the body wanted is static (concave: a mesh)
	bool dead = false;		  // `dead` != 0, read once in pass 1 (pass 1b and pass 2 reuse it)
	// Index into this scan's shape plans and their packed primitives
	// (SlotPlans in Box3DPointSync.cpp).
	int32_t plan = -1;
	// Index into this scan's settings read in the parallel pass
	// (SlotPlans::props), -1: not read.
	int32_t props = -1;

	// An agent's primitive is a packed one too.
	bool packed() const
	{
		return kind == Box3DPointKind::Packed || agent();
	}
	bool agent() const
	{
		return kind == Box3DPointKind::Agent || kind == Box3DPointKind::AgentRagdoll;
	}
	// Points that get no body of their own.
	bool bodiless() const
	{
		return kind == Box3DPointKind::UnpackedPrim || agent();
	}

	bool animated() const
	{
		return follows != Box3DFollows::Nothing;
	}
};

// One awake body's result on its way to the geometry. Its pose is the move
// event (Box3DSharedState::moves[move]).
struct Box3DWriteItem
{
	GA_Offset off = GA_INVALID_OFFSET;
	Box3DBodyMirror* entry = nullptr;
	int move = 0;				// index into Box3DSharedState::moves
	float lin[3] = { 0, 0, 0 }; // velocities (not in move events)
	float ang[3] = { 0, 0, 0 };
	int objectId = 0;
	int8_t awakeState = -1; // `awake` to write: -1 none, 0 asleep, 1 awake
	// An animated body: only `v` and `w` are written, its point holds the pose.
	bool velocityOnly = false;
};

// A point attribute written after the step, for any body (not only awake ones).
struct Box3DPointWrite
{
	enum : unsigned
	{
		kAutofitValid = 1,
		kMass = 2,
		kRest = 4,
		kCompound = 8,
		kStill = 16,	   // `v` and `w` to zero
		kWasAnimated = 32, // kWasAnimatedName to 1 if the entry follows its point, else 0
		kAnchorScale = 64  // kAnchorScaleName to the entry's `anchorScale`
	};
	GA_Offset off = GA_INVALID_OFFSET;
	Box3DBodyMirror* entry = nullptr;
	int objectId = 0;
	unsigned flags = 0;
	float mass = 0.0f;	 // kMass: computed mass (computemass)
	int compoundId = -1; // kCompound: the piece's `compound_id`
	// kRest: a new packed body's `restxform` (its packed transform when it was
	// made, row-major) and `pivot` (its P then).
	float restxform[16] = {};
	double pivot[3] = {};
};

// A `dead` point to delete after the step (its body is already gone).
struct Box3DDeletion
{
	int objectId = 0;
	GA_Offset off = GA_INVALID_OFFSET;
	int64_t pointId = 0;
};

// Change markers of an object's geometry when the solver last finished with it
// (attribute data ids, counts, node values). An identical fingerprint next step
// means the scan can be skipped.
struct Box3DSyncFingerprint
{
	static constexpr GA_DataId kNoId = static_cast<GA_DataId>( -1 ); // attribute absent

	// Prop markers (kPropAttribNames in Box3DAttribNames.h, primsId, nodeProps,
	// addImpact): when any changed, the scan also compares every body's settings.
	// The count comes from that table.
	static constexpr int kNumPropIds = static_cast<int>( std::size( box3dsolver::kPropAttribNames ) );
	using PropIds = std::array<GA_DataId, kNumPropIds>;

	int64_t numPoints = -1; // -1 with primitives: packed topology is assumed fixed
	int64_t numOffsets = -1;
	GA_DataId pId = kNoId, orientId = kNoId, vId = kNoId, wId = kNoId;
	GA_DataId idId = kNoId, activeId = kNoId;
	int nodeType = -1; // Box3D Data body type
	PropIds propIds = filledPropIds();
	GA_DataId primsId = kNoId;	// primitive list (packed transforms)
	b3dop::BodyProps nodeProps; // Box3D Data values that change existing bodies
	bool addImpact = false;		// Box3D Data "Add Impact Data"

	static PropIds filledPropIds()
	{
		PropIds ids;
		ids.fill( kNoId );
		return ids;
	}
	bool samePropMarkers( const Box3DSyncFingerprint& o ) const
	{
		return propIds == o.propIds && primsId == o.primsId && nodeProps == o.nodeProps && addImpact == o.addImpact;
	}
	bool operator==( const Box3DSyncFingerprint& o ) const
	{
		return numPoints == o.numPoints && numOffsets == o.numOffsets && pId == o.pId && orientId == o.orientId &&
			   vId == o.vId && wId == o.wId && idId == o.idId && activeId == o.activeId && nodeType == o.nodeType &&
			   samePropMarkers( o );
	}
};

// One point's drag and speed limits (Box3DMotion.cpp), kept for the points that
// have any.
struct Box3DMotionEntry
{
	GA_Offset off = 0;
	b3dop::MotionParams params;
};

// One point's sticky collision settings (Box3DSticky.cpp), kept for the points that ask for them
// (`minstickycollisionimpulse` of 0 or more).
struct Box3DStickyEntry
{
	GA_Offset off = 0;
	float minImpulse = 0.0f; // the least impulse of a contact point that makes it stick
	int maxObjects = 0;		 // the most other pieces it sticks to, 0 or less for any number
	int maxPoints = 1;		 // the most constraints between it and one other piece
	std::string ignore;		 // `stickycollisionignore`: object names it never sticks to
};

// One point's `__pin` (Box3DPins.cpp), kept for the points where it is above 0.
struct Box3DPinEntry
{
	GA_Offset off = 0;
	int pin = 0; // 1 Glue, 2 Hard, 3 Soft (others pin nothing, as in Bullet)
};

// A body with accelmax / angaccelmax (Box3DMotion.cpp), for one frame: its
// limits, and for the Box3D step being taken its velocity before it and the
// forces and torques put on it (about its centre of mass), which the clamp
// takes out of the change.
struct Box3DAccelSlot
{
	b3dop::BodyHandle body = 0;
	float maxAccel = -1.0f, maxAngAccel = -1.0f;
	float gravityScale = 1.0f;
	float linearDamping = 0.0f, angularDamping = 0.0f;
	float lin0[3] = { 0, 0, 0 }, ang0[3] = { 0, 0, 0 };
	float force[3] = { 0, 0, 0 }, torque[3] = { 0, 0, 0 };
};

// The frame of an anchor on a rig transform: the transform's rotation at rest,
// as splitPackedMatrix splits it. A mirrored transform (a mirrored rig's left
// side) is that rotation with its z row negated, so a direction in the
// transform's own space has its z negated before the rotation turns it.
struct Box3DAgentFrame
{
	std::array<float, 4> rot = { 0, 0, 0, 1 };
	bool mirrored = false;
};

// An agent's rig at rest (Box3DAgent.cpp, restOfAgent): every transform's world
// matrix in the simulation's space (row-major, row vectors), which the bodies'
// motion since moves to give the agent its pose, and each transform's anchor
// frame. Made once per agent, from the pose when its first bodies are made or
// from its point's arrays.
struct Box3DAgentRest
{
	std::vector<std::array<double, 16>> world;
	std::vector<Box3DAgentFrame> frames;
	// Per transform with a shape: the shape's point in the transform's own
	// space, the body's centre (hasPivot 0: none).
	std::vector<std::array<double, 3>> pivots;
	std::vector<char> hasPivot;
	std::string name; // what constraints call the agent
	// Kept between scans so that a step in which nothing changed does no per-transform
	// work (Box3DAgent.cpp, syncAgentBodies): each transform's parent, the transforms
	// that have a shape in the collision layer the agent had when they were read
	// (`layerHold`, `libHold`: the layer and the shape library, held so their addresses
	// are not reused), and the
	// names this agent holds in Box3DObjectSync::agentByName / agentRest /
	// agentWithoutBody ("<agent name>/<rig transform>", `registered` per transform,
	// `owners` the body each maps to, null for agentWithoutBody).
	std::vector<int> parents;
	std::vector<int> shapeTransforms;
	GU_AgentLayerConstPtr layerHold;
	GU_AgentShapeLibConstPtr libHold;
	std::string namesOf; // the agent name `names` were made for
	std::vector<std::string> names;
	std::vector<char> registered;
	std::vector<Box3DBodyMirror*> owners;
	uint64_t seenStamp = 0; // the scan that last found the agent a ragdoll
	uint64_t nameStamp = 0; // the scan that last updated its names
};

// A constraint anchor's rig transform: its agent's rest and its index there.
struct Box3DAgentAnchor
{
	const Box3DAgentRest* rest = nullptr;
	size_t transform = 0;
};

// One ragdoll agent of an object (Box3DAgent.cpp): its point and, per rig
// transform, the body (null: the transform has no shape).
struct Box3DAgentRecord
{
	int64_t pointOff = -1;
	int64_t primOff = -1;
	int64_t agentId = 0; // the point's body id: the key of agentRestWorld
	std::vector<Box3DBodyMirror*> bodies;
};

// Per object. A skipped sync leaves its entries untouched, so "current" is the
// object's liveStamp rather than the step's stamp.
struct Box3DObjectSync
{
	uint64_t liveStamp = 0;				  // stamp the object's current entries carry
	uint64_t visited = 0;				  // last sync that saw the object
	size_t entryCount = 0;				  // entries stamped by the last full scan
	bool canSkip = false;				  // fp describes a clean, fully scanned object
	bool propsKnown = false;			  // fp's prop markers are recorded
	bool wholeObject = false;			  // the object is one body (syncWholeObject), not one per point
	bool anyAgents = false;				  // ragdoll agents: never skip (poses and flags change)
	std::vector<Box3DAgentRecord> agents; // the object's ragdoll agents
	// A whole object's skip markers (syncWholeObject): what its last scan read
	// (wholeObjectMarks), and the Position data the mirror agrees with, read by
	// that scan or written since by the write-back (dataMark).
	uint64_t wholeMarks = 0;
	uint64_t positionMark = 0;
	// "<agent name>/<rig transform name>" -> its body (an anchor's name). Kept
	// between scans: an agent's names are updated when a transform's body
	// changes (Box3DAgentRest::names).
	std::unordered_map<std::string, Box3DBodyMirror*> agentByName;
	// "<agent name>/<rig transform name>" -> that transform at rest, where a
	// constraint's anchor on it is (kept between scans).
	std::unordered_map<std::string, Box3DAgentAnchor> agentRest;
	// Such names of transforms with no body on or above them (kept between
	// scans), and the names of the object's agents that are not ragdolls: a
	// constraint naming one makes no joint (the second is rebuilt each scan). Of
	// those agents, the ones that left the ragdoll state (their arrays still
	// list bodies): their constraints are dropped without a warning, as is
	// expected there.
	std::unordered_set<std::string> agentWithoutBody;
	std::unordered_set<std::string> agentsNotRagdoll;
	std::unordered_set<std::string> agentsLeftRagdoll;
	// Names of ragdoll agents that left the crowd on this scan (their point
	// went): a constraint network that drops a constraint naming one notes it
	// (Box3DJointNetwork::agentsGone) and drops the rest without a warning
	// (rebuilt each scan).
	std::unordered_set<std::string> agentsGone;
	// Per agent point (by its body id): its rig at rest. Kept between scans while
	// the agent is a ragdoll.
	std::unordered_map<int64_t, Box3DAgentRest> agentRestWorld;
	// Pieces without an `id` get one made here: the point number, in an attribute whose default is -1. A point
	// of such an object still at -1, or repeating an id, is new and takes `nextAutoId` (resolveAutoIds). The
	// writes wait for the end of the step (writeAutoIds), before points are deleted.
	bool idsCreate = false;								 // the geometry has no `id` yet: make it from the point numbers
	int64_t nextAutoId = 0;								 // never an id the object has used
	std::vector<std::pair<GA_Offset, int64_t>> idWrites; // new ids for points of an object with its own
	bool anyDeforming = false;							 // deforming bodies: never skip
	bool anyDriven = false;								 // a moved animated body (velocity to clear): never skip
	bool addImpact = false;								 // Box3D Data "Add Impact Data"
	bool touchEvents = false;							 // Box3D Data "Add Touch Data" (Box3DTouches.cpp)
	// The point attributes last reported as overriding this object's Box3D Data
	// (noteOverriddenData): reported again only when the set changes.
	std::string overridesReported;
	std::vector<Box3DBodyMirror*> bodies; // every body of the object (rebuilt by each full scan)
	// `force` / `torque` data ids right after the solver last zeroed them (or
	// found them all zero): unchanged ids mean nothing new to apply.
	// `restxform` data id the slots' rest rotations were split at (kNoId: none).
	GA_DataId restCacheId = static_cast<GA_DataId>( -1 );
	GA_DataId forceId = static_cast<GA_DataId>( -1 );
	GA_DataId torqueId = static_cast<GA_DataId>( -1 );
	// Some body has `pointForced`: the object is visited for forces even when it
	// has none this step.
	bool pointForcedAny = false;
	// The points with a drag or a speed limit (airresist ... speedmax).
	Box3DSparsePoints<Box3DMotionEntry> motion;
	// Some point has a non-zero airresist, spinresist, targetv or targetw: they
	// are inputs for one step, zeroed after it.
	bool motionInputs = false;
	// Some point has accelmax or angaccelmax (refreshAccelLimits looks at it).
	bool motionAccel = false;
	// Some point has a speed or spin limit (applySpeedLimits looks at it): an
	// object with only drag or wind skips the clamp.
	bool motionLimits = false;
	// The points that ask for sticky collisions.
	Box3DSparsePoints<Box3DStickyEntry> sticky;
	// The points with a `__pin` above 0.
	Box3DSparsePoints<Box3DPinEntry> pins;

	// Bodies by their point's `name` (first point wins), for joint anchors.
	// Rebuilt by each full scan while some object has a joint network
	// (Box3DSharedState::wantNames).
	std::unordered_map<std::string, Box3DBodyMirror*> byName;
	bool namesKnown = false; // byName describes the current entries
	// Order-sensitive hash of the (name, entry) pairs byName was built from; 0:
	// byName is not built. A scan that hashes the same leaves byName untouched.
	uint64_t nameSig = 0;
	// byName reversed, for sticky lines and pins (pieceName): a body's name if it is the first with it, made again when
	// nameSig differs from pieceNamesSig (byName changed). Names by value: byName may be made again from the same
	// pairs, which hash the same.
	std::unordered_map<const Box3DBodyMirror*, std::string> pieceNames;
	uint64_t pieceNamesSig = 0;
	// Scratch of the scan in progress: its named points (sorted by finish).
	std::vector<std::pair<GA_Offset, Box3DBodyMirror*>> namedPoints;
	Box3DSyncFingerprint fp;
};

// How a collider's body moves.
enum class Box3DColliderMotion : uint8_t
{
	Static,
	Kinematic, // retyped by its first move, still now
	Driven,	   // kinematic and given a target last step (velocity to clear)
};

// One particle of a point affector (Box3DPointAffectors.cpp): a sphere at its
// position, static while it is still and kinematic while it moves.
struct Box3DPointSphere
{
	b3dop::BodyHandle handle = 0;
	uint64_t stamp = 0;			 // Box3DAffectorBody::sphereStamp that last saw the point
	double pos[3] = { 0, 0, 0 }; // as last given to Box3D
	float radius = 0.0f;
	Box3DColliderMotion motion = Box3DColliderMotion::Static; // static again once it has stayed put
};

// A static collider made from an affector object (an object that is not solved
// by us but affects our objects through a collision relationship, e.g. a Static
// Object DOP). One body, one triangle mesh.
struct Box3DAffectorBody
{
	b3dop::BodyHandle handle = 0; // 0: the last build failed (not retried until the signature changes)
	uint64_t stamp = 0;			  // syncStamp that last saw the object as an affector
	uint64_t signature = 0;		  // geometry + material + baked transform the shape was built from
	uint64_t meshSignature = 0;	  // `signature` without the material
	std::string name;			  // the affector object's name (joint anchors can name it)
	double pos[3] = { 0, 0, 0 };  // the body's pose as last given to Box3D
	float rot[4] = { 0, 0, 0, 1 };
	// A mesh's vertices are relative to this point (object space): the body sits
	// where the object's transform puts it.
	double meshOrigin[3] = { 0, 0, 0 };
	float scale[3] = { 1, 1, 1 };	// the mesh shape's scale as last given to Box3D
	float rolling = 0.0f;			// rolling resistance / conveyor velocity as last given to Box3D
	float tangent[3] = { 0, 0, 0 }; // (not in the signature: animating them must not rebuild the mesh)
	bool poseKnown = false;
	// A mesh body follows a moved pose as a kinematic body, so it pushes what it
	// touches: retyped on its first move. Height fields and grounds are
	// teleported.
	bool movable = false;
	Box3DColliderMotion motion = Box3DColliderMotion::Static;
	// A mesh whose points changed once (a Deforming collider): its points as
	// built, relative to meshOrigin in point order, and what a later change of P
	// alone is checked against (followRigidMove). Empty for a mesh that never
	// changed.
	std::vector<float> builtPoints;
	size_t builtAnchors[3] = { 0, 0, 0 }; // pickRigidAnchors of builtPoints
	double builtSize = 0.0;				  // the first two anchors' distance
	uint64_t builtTopology = 0;			  // the geometry's identity without P
	// How the points moved since the build (row-vector, object space), put before
	// the object's transform while `meshMoved`.
	double meshMove[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	bool meshMoved = false;
	// A mesh built again because its points changed: its triangles and the point
	// of each vertex, and the meshTopology they were made for. While that holds,
	// a new P is read from these points instead of triangulating again. Empty for
	// a mesh that never changed; kept by one that stopped changing until it is
	// built again for something else.
	std::vector<int32_t> triangulation;
	std::vector<GA_Offset> triangulationPoints;
	uint64_t triangulationTopology = 0;
	// Height fields: the heights' hash, and the geometry identity it was taken
	// from (the heights are read again only when that changes).
	uint64_t heightSource = 0;
	uint64_t heightHash = 0;
	bool heightsKnown = false;
	// A point-only affector (particles): a sphere per point, by `id` (else the
	// point number).
	std::unordered_map<int64_t, Box3DPointSphere> spheres;
	uint64_t sphereStamp = 0;
};
