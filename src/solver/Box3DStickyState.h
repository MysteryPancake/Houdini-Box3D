// Box3DStickyState.h
//
// The state of sticky collisions (Box3DSticky.cpp), Box3DSharedState::sticky.
#pragma once

#include "core/Box3DShapes.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DBodyState.h"
#include "solver/Box3DMemory.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// One contact point that may stick two pieces together, found after a Box3D step.
struct Box3DStickyHit
{
	uint64_t keyA = 0, keyB = 0;		// who it is between: a piece's makeBodyKey, or a collider's / the ground's
	const Box3DBodyMirror* a = nullptr; // the piece that asked for it (always a piece)
	const Box3DBodyMirror* b = nullptr; // the other side if it is a piece, else null
	const std::string* colliderName = nullptr; // the other side if it is a static collider object
	b3dop::BodyHandle other = 0;			   // the other side's body (a static one for a collider or the ground)
	b3dop::BodyHandle body = 0;				   // a's side of the contact: its own body, or the compound it is in
	uint64_t otherShape = 0;				   // the point's shape on `other`: which piece of a compound it is
	double pos[3] = { 0, 0, 0 };
	float normal[3] = { 0, 1, 0 }; // from a into the other side
	float depth = 0.0f;			   // how far the point is inside, 0 or more
	float impulse = 0.0f;
};

// A hit that makes a sticky line: the anchors' names (B's is empty for the world), the network
// it goes in, and the weld made for it between the frame's steps (0: none, the hit was in the frame's last step).
struct Box3DStickyLine
{
	Box3DStickyHit hit;
	std::string nameA, nameB;
	uint64_t network = 0;
	b3dop::JointHandle weld = 0;
};

// What the networks' sticky lines say, per pair of parties (key: pairKey) and per party: how many lines, and how many
// others it is stuck to.
struct Box3DStickyCounts
{
	std::unordered_map<uint64_t, int> lines;
	std::unordered_map<uint64_t, int> stuck;

	static uint64_t pairKey( uint64_t a, uint64_t b )
	{
		if ( a > b )
			std::swap( a, b );
		return b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, a ), b );
	}

	// A line between a and b (the stuck counts once per pair).
	void add( uint64_t a, uint64_t b )
	{
		if ( ++lines[pairKey( a, b )] == 1 )
		{
			++stuck[a];
			++stuck[b];
		}
	}
};

struct Box3DStickyState
{
	// Some solved object has a point that asks for sticky collisions (set by refreshSticky).
	bool any = false;
	std::vector<Box3DStickyHit> hits; // one step's contact points (scratch)
	std::vector<Box3DStickyLine> lines;
	// The frame's object names (by object id), made on the frame's first hit: no sync runs between its steps.
	std::unordered_map<int, std::string> objectNames;
	// The contact points already decided this frame (by contact, point and asking piece): a later step's reading of
	// one makes no second line.
	std::unordered_set<uint64_t> slots;
	// The welds made between last frame's steps, which hold until this frame's joint sync has made their lines'
	// joints (dropStickyWelds).
	std::vector<b3dop::JointHandle> welds;
	// The networks' lines as counted (with the lines decided since added), and the key of the networks' sticky state
	// they hold for: compared at the start of each frame (beginSticky), taken again after the solver's own writes at
	// its end (writeSticky), and dropped when a joint breaks.
	Box3DStickyCounts counts;
	uint64_t countsKey = 0;
	bool countsKnown = false;
	// The networks that hold a `newstickycollisions` group, which the next frame clears.
	std::unordered_set<uint64_t> newNets;

	// Drops the last frame's hits and lines.
	void beginFrame()
	{
		hits.clear();
		slots.clear();
		lines.clear();
		objectNames.clear();
	}

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		using box3dsolver::hashBytes;
		return bufferBytes( hits ) + bufferBytes( lines ) + hashBytes( objectNames ) + hashBytes( slots ) +
			   bufferBytes( welds ) + hashBytes( counts.lines ) + hashBytes( counts.stuck ) + hashBytes( newNets );
	}
};
