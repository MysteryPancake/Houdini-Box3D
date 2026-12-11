// Box3DSourceState.h
//
// The state of the animated pieces that follow their source SOPs (Box3DSourceSync.cpp), Box3DSharedState::sources.
#pragma once

#include "solver/Box3DMemory.h"

#include <GA/GA_Types.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_StringMap.h>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

// A piece's pose in its source SOP, as last seen.
struct Box3DSourcePose
{
	double pos[3] = { 0, 0, 0 };
	float rot[4] = { 0, 0, 0, 1 };
	double scale[3] = { 1, 1, 1 }; // the packed transform's row lengths
	uint64_t shape = 0;			   // a deforming piece: packedShapeSignature, else 0
};

// What followSourceSops keeps per object. Pieces are matched by name once, then by number: a
// point's name is looked up again only when it differs from the one the point had before.

// packedShapeSignature's last walk of a source's primitives, and the markers of the geometry it read.
struct Box3DWiringHash
{
	uint64_t key = 0;
	uint64_t hash = 0;
};

// A piece that follows, or has followed, its source SOP, or is `deforming`. Its number is its place in
// Box3DSourceCache::pieces, kept for as long as the object is.
struct Box3DSourcePiece
{
	// The pose it had in the source when last read (`known`). The piece is moved only when this changes (and on its
	// object's first step), so other edits (a SOP Solver) stand.
	Box3DSourcePose pose;
	bool known = false;
	GA_Offset point = GA_INVALID_OFFSET; // its point in the source SOP, the last one of its name
	bool follows = false;				 // a follower's, and in Box3DSourceCache::following
	bool deforms = false;				 // a `deforming` point's (its shape is read), and in `following` too
	bool sourceShared = false;			 // the source has more than one point of its name
	// This step: never read before it, in the source now, its pose changed, and the scale in it did.
	bool fresh = false, read = false, moved = false, scaled = false;
	bool reshaped = false;	// this step: a deforming piece's geometry or packed pivot changed
	bool refused = false;	// this step: a deforming point of it did not take the source's change
	Box3DSourcePose before; // the pose it had when read before this step's
	Box3DWiringHash wiring; // a deforming piece's
};

// A piece read for the first time this step that was already moving: where it was a step earlier.
struct Box3DSourceStart
{
	int objectId = 0;
	GA_Offset off = GA_INVALID_OFFSET;
	Box3DSourcePose before;
	bool resumed = false; // not on the object's first step: a state rebuilt later reads its pieces anew
};

// A point's name and the number of the piece it names (-1: none, or not looked up).
struct Box3DSourceName
{
	UT_StringHolder name;
	int piece = -1;
};

// A point of the object that follows, or a `deforming` one that does not.
struct Box3DSourceFollower
{
	GA_Offset off = GA_INVALID_OFFSET;
	int piece = -1;
	float rest[4] = { 0, 0, 0, 1 };	   // the rotation of its restxform
	double restScale[3] = { 1, 1, 1 }; // the row lengths of its restxform
	// Not marked kWasAnimatedName as the followers were found: it had just become `animated`.
	bool joined = false;
	bool deforms = false;
	// Follows and is `deforming`: takes its source's geometry as it follows (writeFollowerShapes).
	bool takesShape = false;
	// `deforming` only, and marked kSourceRefusedName: tried again every step.
	bool refused = false;
	// `deforming` and still marked kSourceFollowed or kSourceReleased: it has stopped following, and is to be written.
	bool released = false;
	// `deforming` only: where its origin is at rest, and whether another point of the object has its name.
	double restPos[3] = { 0, 0, 0 };
	bool shared = false;
};

struct Box3DSourceCache
{
	std::vector<Box3DSourcePiece> pieces;
	UT_StringMap<int> numbers;	// piece name -> its number
	std::vector<int> following; // the pieces of `followers` and `deforming`, each once
	// The points that follow, and the markers of the geometry they were read
	// from (not P or orient: the solver writes those every step).
	bool followersKnown = false;
	uint64_t followersKey = 0;
	// The point count and offset range the followers were found over: a step's own writes renew the key's data ids
	// (followersKey is recorded again after them), but deleted points must still make the followers be found again.
	size_t followersPoints = 0, followersOffsets = 0;
	std::vector<Box3DSourceFollower> followers;
	std::vector<Box3DSourceFollower> deforming; // static and dynamic `deforming` points
	std::vector<Box3DSourceName> names;			// per point of the object
	// The source's names, per point, the markers they were read from and how many pieces there were then.
	bool sourceKnown = false;
	uint64_t sourceKey = 0;
	size_t sourcePieces = 0;
	std::vector<Box3DSourceName> sourceNames;
};

struct Box3DSourceState
{
	std::unordered_map<int, Box3DSourceCache> caches; // per object: what its animated pieces follow
	std::vector<Box3DSourceStart> starts;			  // this step's, for startSourceVelocities

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		size_t n = box3dsolver::hashBytes( caches ) + bufferBytes( starts );
		for ( const auto& [id, c] : caches )
		{
			n += bufferBytes( c.pieces ) + bufferBytes( c.following ) + bufferBytes( c.followers ) +
				 bufferBytes( c.deforming ) + bufferBytes( c.names ) + bufferBytes( c.sourceNames ) +
				 static_cast<size_t>( c.numbers.size() ) * ( sizeof( UT_StringHolder ) + sizeof( int ) );
		}
		return n;
	}
};
