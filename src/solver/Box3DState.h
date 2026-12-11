// Box3DState.h
//
// The solver's state, shared between timestep copies of SIM_Box3DWorld: the
// world, body mirror, per-object sync records, affector bodies, each feature's
// state and the per-step scratch arrays. Everything here is a rebuildable cache of what the
// DOP objects hold; nothing in it is a SIM_Data (the DOP class that owns it is
// dop/SIM_Box3DWorld.h). The state's stamp (sim time of the last step) lives
// here, not in the copies, so an older timestep cannot claim the world is
// current.
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DBodyState.h"
#include "solver/Box3DDiagnostics.h"
#include "solver/Box3DGlueState.h"
#include "solver/Box3DImpactState.h"
#include "solver/Box3DMemory.h"
#include "solver/Box3DMotionState.h"
#include "solver/Box3DPinState.h"
#include "solver/Box3DShapeExportState.h"
#include "solver/Box3DSourceState.h"
#include "solver/Box3DStepOptions.h"
#include "solver/Box3DStickyState.h"
#include "solver/Box3DTouchState.h"
#include "solver/compound/Box3DCompoundState.h"
#include "solver/joints/Box3DJointState.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <vector>

// Everything shared between timestep copies.
struct Box3DSharedState
{
	b3dop::Box3DWorld world;
	Box3DMirrorMap mirror;				  // key: makeBodyKey(object id, point id)
	box3dsolver::Diagnostics diagnostics; // this step's warnings
	Box3DStepOptions options;			  // this step's parameters, set by the solver

	// Each feature's own state (its header says what it keeps).
	Box3DJointState joints;
	Box3DGlueState glue;
	Box3DCompoundState compound;
	Box3DStickyState sticky;
	Box3DPinState pins;
	Box3DTouchState touch;
	Box3DImpactState impacts;
	Box3DMotionState motion;
	Box3DSourceState sources;
	Box3DShapeExportState shapeExport;

	// Bumped once per sync; stampedCount current entries (equal to mirror.size():
	// nothing to remove).
	uint64_t syncStamp = 0;
	size_t stampedCount = 0;

	std::unordered_map<int, Box3DObjectSync> objectSync;  // per object seen by the last sync
	std::unordered_map<int, Box3DAffectorBody> affectors; // key: object id of the affector

	// some object has a constraint network: keep Box3DObjectSync::byName
	bool wantNames = false;
	uint64_t bodyVersion = 0; // bumped whenever bodies are added or removed
	// Objects the sync scanned in full this step (an object whose markers are
	// unchanged is skipped, and none of its bodies can differ from the mirror).
	uint32_t fullScans = 0;
	// This sync's changes of the body set, for the constraint networks: handles
	// of the bodies removed, whether any was added, whether an affector came or
	// went (every network is read again), and a counter of renamed pieces.
	std::vector<b3dop::BodyHandle> removedBodies;
	bool bodiesAdded = false;
	bool allNetworksDirty = false;
	uint64_t nameVersion = 0;

	// Scratch reused every step.
	std::unordered_map<int, std::vector<Box3DPointSlot>> slots; // key: object id
	std::vector<Box3DWriteItem> writeItems;
	std::vector<b3dop::BodyMove> moves; // this step's move events (read once after the step)
	// Substeps: one step's events, and each body's slot in `moves` while the
	// frame's steps are merged. Kept so nothing is allocated per frame.
	std::vector<b3dop::BodyMove> stepEvents;
	std::unordered_map<b3dop::BodyHandle, size_t> moveSlots;
	// The frame's moves came from one step's events as they are (mergeMoveEvents)
	// and their bodies have not noted their slot yet.
	bool moveSlotsPending = false;
	// Filled by the sync (in object order), used after the step:
	std::vector<Box3DPointWrite> pointWrites;
	std::vector<Box3DDeletion> deletions;
	// Objects whose Geometry this step's own writes touched (noteOwnWrite).
	std::vector<int> writtenObjects;

	double stampTime = 0.0; // SIM_Engine::getSimulationTime() at the last solve
	bool stamped = false;

	// The size reported to the cache (SIM_Box3DWorld::getMemorySizeSubclass),
	// set after each solve: the timestep copies share this state, so only the
	// one that stepped it last (memoryOwner) reports it.
	std::atomic<size_t> memoryBytes{ 0 };
	std::atomic<const void*> memoryOwner{ nullptr };
	// The estimate visits every hull in Box3D's database, so it is kept for kMemoryEvery solves, or until the number of
	// affectors changes, or that of bodies, meshes or joints by more than an eighth (refreshMemoryEstimate). memoryAge
	// counts the solves since it was taken, memoryCounts holds the numbers there were then.
	static constexpr int kMemoryEvery = 24;
	int memoryAge = kMemoryEvery;
	std::array<size_t, 4> memoryCounts{}; // affectors, bodies, meshes, joints

	void refreshMemoryEstimate()
	{
		const std::array<size_t, 4> counts = { affectors.size(), mirror.size(),
											   static_cast<size_t>( world.meshCount() ), joints.table.size() };
		bool changed = counts[0] != memoryCounts[0];
		for ( size_t i = 1; i < counts.size(); ++i )
		{
			const size_t now = counts[i], was = memoryCounts[i];
			changed = changed || ( now > was ? now - was : was - now ) > was / 8;
		}
		if ( ++memoryAge < kMemoryEvery && !changed )
			return;
		memoryAge = 0;
		memoryCounts = counts;
		memoryBytes.store( estimatedBytes() );
	}

	// A rough size of everything this state holds: Box3D's world, the per-body and per-object records, each
	// feature's state and the scratch kept between steps.
	size_t estimatedBytes() const
	{
		using box3dsolver::bufferBytes;
		using box3dsolver::hashBytes;
		size_t n = world.estimatedBytes() + mirror.bytes() + hashBytes( objectSync ) + hashBytes( affectors ) +
				   hashBytes( slots );
		for ( const auto& [id, os] : objectSync )
		{
			n += bufferBytes( os.bodies ) + hashBytes( os.byName ) + hashBytes( os.pieceNames ) +
				 os.overridesReported.capacity();
		}
		for ( const auto& [id, list] : slots )
			n += bufferBytes( list );
		n += joints.bytes() + glue.bytes() + compound.bytes() + sticky.bytes() + pins.bytes() + touch.bytes() +
			 impacts.bytes() + motion.bytes() + sources.bytes() + shapeExport.bytes();
		return n + bufferBytes( writeItems ) + bufferBytes( moves ) + bufferBytes( stepEvents ) +
			   hashBytes( moveSlots ) + bufferBytes( removedBodies ) + bufferBytes( pointWrites ) +
			   bufferBytes( deletions ) + bufferBytes( writtenObjects );
	}

	std::mutex mutex;

	// Current: its object was visited by the latest sync and it carries the
	// object's liveStamp. (m.sync is valid here: records are only erased after
	// their unvisited bodies are removed.)
	bool isLive( const Box3DBodyMirror& m ) const
	{
		return m.sync && m.sync->visited == syncStamp && m.stamp == m.sync->liveStamp;
	}

	// Last stepped exactly one timestep before `now` (as a difference, so it does
	// not matter whether the engine reports the start or end of the step).
	bool canContinue( double now, double timestep ) const
	{
		if ( !stamped )
			return false;
		const double tol = 1e-3 * ( timestep > 0.0 ? timestep : 1.0 );
		const double d = ( now - stampTime ) - timestep;
		return ( d < 0 ? -d : d ) <= tol;
	}
};
