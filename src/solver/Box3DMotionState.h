// Box3DMotionState.h
//
// The state of the drag, speed and acceleration limits (Box3DMotion.cpp), Box3DSharedState::motion.
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DBodyState.h"
#include "solver/Box3DMemory.h"

#include <cstddef>
#include <unordered_map>
#include <vector>

struct Box3DMotionState
{
	// Some object has a point with a drag or a speed limit: the step's speed clamp looks at its moved bodies.
	bool any = false;
	// The bodies with accelmax / angaccelmax this frame (refreshAccelLimits), and
	// each one's slot by body.
	std::vector<Box3DAccelSlot> accelSlots;
	std::unordered_map<b3dop::BodyHandle, size_t> accelSlotOf;

	size_t bytes() const
	{
		return box3dsolver::bufferBytes( accelSlots ) + box3dsolver::hashBytes( accelSlotOf );
	}
};
