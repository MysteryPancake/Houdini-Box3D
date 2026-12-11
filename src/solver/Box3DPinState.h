// Box3DPinState.h
//
// The state of pins (Box3DPins.cpp), Box3DSharedState::pins.
#pragma once

#include "solver/Box3DBodyState.h"
#include "solver/Box3DMemory.h"

#include <cstddef>
#include <cstdint>
#include <vector>

struct Box3DPinState
{
	// Some solved object has a point with `__pin` above 0 (refreshPins).
	bool any = false;
	// The last plan found or added pin lines, so a frame with no pinned point still releases them.
	bool lines = false;
	// The pinned pieces the lines hold, whose velocity is zeroed every frame, and those it left alone for not being
	// dynamic.
	std::vector<Box3DBodyMirror*> held;
	std::vector<Box3DBodyMirror*> idle;
	// The key of the pins and networks that plan holds for (pinStateKey), taken after its writes. A different key
	// plans again.
	uint64_t key = 0;
	bool known = false;
	int noName = 0, noNetwork = 0; // the pins that plan could not make, warned about every frame

	size_t bytes() const
	{
		return box3dsolver::bufferBytes( held ) + box3dsolver::bufferBytes( idle );
	}
};
