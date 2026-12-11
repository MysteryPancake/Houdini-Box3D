// Box3DTouchState.h
//
// The state of Add Touch Data (Box3DTouches.cpp), Box3DSharedState::touch.
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DMemory.h"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

// What Add Touch Data last wrote for one piece.
struct Box3DPieceTouches
{
	std::vector<int> now;	// the `id`s it touched at the end of the last frame (-1: not a piece), sorted
	bool fresh = true;		// not written yet: what it touched before is read from its point
	bool transient = false; // touchbegan or touchended is not empty, so the next frame clears them
};

struct Box3DTouchState
{
	std::vector<b3dop::TouchEvent> events; // the frame's, appended after every Box3D step
	// What each piece touched (key: makeBodyKey); the pieces not written yet and those with a began / ended list to
	// clear; the objects that asked, and the body version that was last looked at.
	std::unordered_map<uint64_t, Box3DPieceTouches> states;
	std::vector<uint64_t> fresh, transient;
	std::vector<int> tracked;
	uint64_t bodyVersion = ~static_cast<uint64_t>( 0 );

	void beginFrame()
	{
		events.clear();
	}

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		size_t n = bufferBytes( events ) + box3dsolver::hashBytes( states ) + bufferBytes( fresh ) +
				   bufferBytes( transient ) + bufferBytes( tracked );
		for ( const auto& [key, piece] : states )
			n += bufferBytes( piece.now );
		return n;
	}
};
