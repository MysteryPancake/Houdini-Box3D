// Box3DImpactState.h
//
// The state of the Impacts data (Box3DImpacts.cpp), Box3DSharedState::impacts.
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DBodyState.h"
#include "solver/Box3DMemory.h"

#include <cstddef>
#include <cstdint>
#include <vector>

// One contact recorded for the Impacts data. `fromOther`: cp was read from the
// other body's side.
struct Box3DImpactHit
{
	const Box3DBodyMirror *self, *other;
	b3dop::ContactPoint cp;
	bool fromOther;
	uint64_t key; // impactKey, set only while the frame's steps are merged
};

// One slot of the table collectImpacts uses to find, in a later substep, the
// hit an earlier one already made for the same contact (open addressing; key 0
// is an empty slot).
struct Box3DImpactSlot
{
	uint64_t key = 0;
	uint32_t group = 0, hit = 0;
};

// The impact hits of one object this step (see recordImpacts).
struct Box3DImpactGroup
{
	int objectId = 0;
	std::vector<Box3DImpactHit> hits;
};

struct Box3DImpactState
{
	std::vector<b3dop::ContactImpulse> impulseEvents; // this step's
	// recordImpacts scratch: the first `groupCount` entries are in use this
	// step. Entries (and their hit vectors) are kept so capacity is reused.
	std::vector<Box3DImpactGroup> groups;
	size_t groupCount = 0;
	std::vector<Box3DImpactSlot> slots; // see Box3DImpactSlot
	std::vector<int> objects;			// objects with Impacts data from last step (sorted)
	// Hit events (Impact Min Speed): hitPairs already holds every Box3D step of this frame, so recordImpacts must not
	// refill it from the last.
	bool hitsCollected = false;
	// The frame's impact hits were collected after each Box3D step already
	// (Substeps > 1; collectImpacts): the impulses of every step add up, where
	// reading the contacts after the last alone found a resting body's.
	bool collected = false;
	// The frame has more than one Box3D step: the hits carry their `key`, so a
	// later step can find them.
	bool keys = false;

	void beginFrame( bool wantHits, bool substepped )
	{
		hitsCollected = wantHits;
		collected = false;
		keys = substepped;
	}

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		size_t n = bufferBytes( impulseEvents ) + bufferBytes( groups ) + bufferBytes( slots ) + bufferBytes( objects );
		for ( const Box3DImpactGroup& g : groups )
			n += bufferBytes( g.hits );
		return n;
	}
};
