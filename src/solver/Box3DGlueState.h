// Box3DGlueState.h
//
// The state of SideFX Glue's bond graph, estimates and breaks, Box3DSharedState::glue.
#pragma once

#include "core/Box3DGlue.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DMemory.h"
#include "solver/joints/Box3DJointState.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

// Used by syncJoints, estimateGlueBreaks, collectGlueHits and advanceGlue: the live bonds and their bodies this
// frame, and the bonds that went over their strength.
//
// The graph is made again (buildGlueGraph) when a network was read again or went away, lines were appended, or a
// joint broke (dirty).
struct Box3DGlueState
{
	std::vector<Box3DGlueNode> nodes;
	std::vector<int> nodeBySlot; // each body's node by b3dop::bodySlot (glueNodeIndex checks it)
	std::vector<int> partners;	 // Box3DGlueNode::partnerFirst
	std::vector<Box3DJointEntry*> bonds;
	std::vector<std::pair<int, int>> bondNodes; // each bond's two node indices, parallel to `bonds`
	bool dirty = true;
	// Bumped each time the graph is made, and when the groups have to be worked
	// out again for another reason (a retype, a joint no compound can carry):
	// what is worked out from the graph keeps the version it was made for.
	uint64_t topologyVersion = 0;
	// The glue group (the pieces joined by bonds) of each node, which
	// estimateGlueBreaks and collectGlueHits keep contacts inside from counting
	// as hits (refreshGlueGroups; a bond broken in the middle of a frame splits
	// its group from the next frame).
	std::vector<int> group;
	uint64_t groupVersion = ~static_cast<uint64_t>( 0 );
	// estimateGlueBreaks: whether a bond can still break, for the bonds as of
	// `epoch` canBreakEpoch.
	uint64_t canBreakEpoch = ~static_cast<uint64_t>( 0 );
	bool canBreak = false;
	// applyGlueNoCollide: the graph it last ran for, how many bodies it gave a
	// number (another count in the world: it was made again), and the last number
	// used.
	uint64_t noCollideVersion = ~static_cast<uint64_t>( 0 );
	size_t noCollideBodies = 0;
	int noCollideLast = 0;
	// advanceGlue's copy of the glue bonds (their nodes, strength settings and
	// impact), kept between frames so the frame does not walk every bond's entry
	// to make it. It stays good while `epoch` is the one it was made at: every
	// place that adds, removes, breaks or remakes a bond, or sets its settings or
	// impact, calls touchBonds. mirrorQuiet: no bond has an impact (or
	// a NaN) after the last advance, so with no hits either the frame is idle.
	// graph: the mirror's bonds around each node, cleared with it.
	std::vector<b3dop::GlueBond> mirror;
	b3dop::GlueGraph graph;
	uint64_t epoch = 0;
	uint64_t mirrorEpoch = ~static_cast<uint64_t>( 0 );
	bool mirrorQuiet = false;
	// The bonds that went over their strength (joint user data, broken by breakGlueBeforeStep before the steps or by
	// jointsAfterStep after them).
	std::vector<void*> broken;
	// Bonds broken before the frame's steps (breakGlueBeforeStep): their joints
	// are gone and they left the glue graph; jointsAfterStep only writes them.
	std::vector<Box3DJointEntry*> brokenEarly;
	// The glue nodes that are not pieces of a compound, in order (indexGlueNodes):
	// collectGlueHits walks these and the compounds.
	std::vector<int> looseNodes;
	// The bodies marked for Box3DWorld::collideMarked (setGlueMarks), sorted.
	std::vector<b3dop::BodyHandle> marked;

	void touchBonds()
	{
		++epoch;
	}

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		return bufferBytes( nodes ) + bufferBytes( nodeBySlot ) + bufferBytes( partners ) + bufferBytes( bonds ) +
			   bufferBytes( bondNodes ) + bufferBytes( group ) + bufferBytes( mirror ) + bufferBytes( graph.weight ) +
			   bufferBytes( graph.first ) + bufferBytes( graph.around ) + bufferBytes( broken ) +
			   bufferBytes( brokenEarly ) + bufferBytes( looseNodes ) + bufferBytes( marked );
	}
};
