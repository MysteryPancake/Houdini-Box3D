// Box3DJointState.h
//
// The solver's joint state: one entry per joint made from a constraint network
// primitive, the Glue nodes and kinds, and the networks. Box3DSharedState holds
// them as `joints` (Box3DJointState; the Glue nodes are in Box3DGlueState).
#pragma once

#include "core/Box3DBreakRules.h"
#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DAttribNames.h"
#include "solver/Box3DMemory.h"

#include <GA/GA_Types.h>
#include <GU/GU_DetailHandle.h>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// The parts of a joint entry that few joints use (Box3DJointEntry::extra).
struct Box3DJointExtra
{
	// A moving world anchor (Box3DJointEntry::anchorBody): where its body goes
	// this frame (driveWorldAnchors).
	b3dop::JointFrame anchorTarget;
	// SideFX Glue: the bond's options.
	b3dop::GlueParams glueParams;
	// A point / vertex anchor (anchor_id) on a whole object or packed piece:
	// where that point was the first time this joint saw it, so the body moving
	// is not an edit. pin*Id is the id it was taken for (-1: none), pin*Vertex
	// whether a vertex.
	b3dop::JointFrame pinA, pinB;
	int pinIdA = -1, pinIdB = -1;
	bool pinVertexA = false, pinVertexB = false;
	// SideFX Spring: the masses its Hz and damping ratio were converted with.
	b3dop::SideFXBody massA, massB;
	// A joint that broke: its local frames at the break, so a next constraint can
	// start from them (switchFrames).
	b3dop::JointFrame brokeLocalA, brokeLocalB;
	// SideFX Cone Twist with a motor: its settings as read this step
	// (readJointMotors), and whether driveJointMotors turned the joint's motor
	// on.
	b3dop::ConeTwistMotor motor;
	bool motorDriven = false;
	// Its ends on mirrored rig transforms (AnchorBody::mirrored), for its targets.
	bool motorMirroredA = false, motorMirroredB = false;
	// Its ends swapped (SideFXContext::swapEnds): the targets are inverted.
	bool motorSwapped = false;
	// Box3DJointEntry::carried: the joint it copies and the bodies it is on (a compound's body for a parked end).
	b3dop::JointHandle carriedFrom = 0;
	b3dop::BodyHandle carriedA = 0, carriedB = 0;
};

// One joint made from a primitive of a constraint network (Box3DJointSync.cpp).
//
// The fields are in the order the per-step passes touch them: a fracture has
// tens of thousands of joints, so what markQuietJoints reads for every joint
// fills the first cache line (the entry is aligned to one), what
// writeJointResults reads and writes comes next, and what the joint was made
// from comes last. Box3DJointTable keeps the entries of a network read one after
// another, so the passes walk memory in order. Keep new per-step fields in the
// first part, and in the entry rather than in `extra`.
struct alignas( 64 ) Box3DJointEntry
{
	// ---- hot: read for every joint every step (markQuietJoints)

	b3dop::JointHandle handle = 0; // 0: none (broken, or its anchors did not resolve)
	b3dop::BodyHandle bodyA = 0;   // 0: the world
	b3dop::BodyHandle bodyB = 0;
	// A world end whose authored anchor moves (animated constraint geometry): the
	// shapeless kinematic body the joint holds instead of the world (its target is
	// in `extra`). 0: none. anchorOnA: which end it is.
	b3dop::BodyHandle anchorBody = 0;
	// What only some joints keep, made on first use so the others do not carry
	// it.
	std::unique_ptr<Box3DJointExtra> extra;
	b3dop::JointType type = b3dop::JointType::Weld;
	// distance made with restlength < 0: written to `auto_restlength` once
	float madeRestLength = -1.0f;
	// SideFX Glue: its accumulated `impact` (the attribute of the same name),
	// kept from step to step; its options are in `extra` (glueParams).
	float glueImpact = 0.0f;
	// What a Glue bond last wrote of `impact` (inCompound: only that is written).
	float impactWritten = -1.0f;
	bool broken = false; // broke (force / torque threshold): never remade
	// Live frames written (wroteA / wroteB below hold them, or the points'
	// frames when wroteAtPoint).
	bool wrote = false;
	// Both bodies asleep (or fixed) when the write-back last visited the joint,
	// and then already written: its live frames and feedback are not written
	// again until a body wakes. `quiet` is this step's decision.
	bool asleepWritten = false;
	bool quiet = false;
	// made from P / orient: write local_P / local_orient after the step
	bool writeLocal = false;
	// next_constraint_name: put the anchors where the broken joint's frames were
	// (brokeLocalKnown below).
	bool switchFrames = false;
	// SideFX Glue: breaks on the impulse of the hits its bodies take, not on a
	// load (core/Box3DGlue.h, docs/agents/joints-sidefx.md); its bond is in
	// `extra`.
	bool glue = false;
	// A Glue bond between two pieces of one compound (Box3DCompoundSync.cpp):
	// the weld carries nothing, so its force, torque, distance and angle are
	// written as zero once and only `impact` after that. feedbackZeroed /
	// impactWritten say what was written.
	bool inCompound = false;

	// ---- read or written when the joint is written (writeJointResults)

	GA_Offset prim = GA_INVALID_OFFSET;
	// What writeJointResults places with a pose each frame, read from Box3D once
	// per joint (keptJoint: the joint they were read for). A bond inside a
	// compound (inCompound) keeps its two anchors in the compound body's space,
	// which hold while the compound lasts (keptSerial: its Box3DCompound::serial).
	// Any other joint (keptSerial 0) keeps its local frames, each in the space of
	// the body at that end (a moving world anchor's body too), or a still world
	// end's frame in world space.
	uint64_t keptSerial = 0;
	b3dop::JointHandle keptJoint = 0;
	b3dop::JointFrame keptA, keptB;
	// Live frames: after each step the anchors' current_P / current_orient are
	// set to where the joint's frames are (written networks only). What was
	// written, to tell our writes from edits upstream. A bond inside a compound
	// leaves them as they were: its anchors are placed once per point, and what
	// was written is the network's pointWritten (wroteAtPoint).
	b3dop::JointFrame wroteA, wroteB;
	bool wroteAtPoint = false;
	bool feedbackZeroed = false;
	bool anchorOnA = false;
	// A joint that is not a bond, with an end on a piece parked in a compound (Box3DCompoundJoints.cpp): the joint
	// itself sleeps with the piece, so a copy of it on the compound's body (`carried`, its frames moved by the piece's
	// place in the compound) acts instead, and gives the readings and the breaks (activeJoint). 0: none.
	// carriesNothing: parked with no copy to make (both ends in one compound, or neither end moves), so its readings
	// are zero.
	b3dop::JointHandle carried = 0;
	bool carriesNothing = false;
	// SideFX data only: the joint's frames relative to its anchors
	// (b3dop::sideFXFrameOffsets), so the anchors written back are the anchors,
	// not the frames. Identity for Box3D nodes.
	b3dop::JointFrame adjA, adjB;
	// Each body's rotation at rest (its restxform's, else its rotation when the
	// joint was made; identity for the world), for the `angle` reading: the
	// bodies' relative rotation since rest, as Bullet.
	float restRotA[4] = { 0, 0, 0, 1 };
	float restRotB[4] = { 0, 0, 0, 1 };

	// ---- cold: what the joint was made from, read when a network changes

	uint64_t sig = 0;			   // type, bodies, frames: a change recreates the joint
	b3dop::JointSettings settings; // as last given to Box3D
	// The rest length a distance joint measured when it was made, -1 for none: madeRestLength is only until written.
	float autoRestLength = -1.0f;
	uint64_t network = 0; // key of its Box3DJointNetwork
	uint64_t stamp = 0;	  // its network's liveStamp when last seen
	// The authored anchors (P / orient, as stored) the joint was made from: an
	// upstream edit of them remakes the joint.
	b3dop::JointFrame authA, authB;
	bool made = false;
	// An end on a crowd agent's rig transform: its local_P / local_orient are
	// the anchor's place in that transform (authored, read, never written).
	bool agentEndA = false, agentEndB = false;

	// next_constraint_name: the broken joint's local frames, so the anchors can
	// be put where its frames were at the break (switchFrames) and the next
	// constraint made exactly from there.
	// (the frames themselves are in `extra`)
	bool brokeLocalKnown = false;

	// SideFXJoint::reaim: adjA's position is aimed again every frame
	// (reaimJoints) along the anchors' current line, `reaimRest` long.
	bool reaim = false;
	bool reaimListed = false; // in Box3DJointState::reaimEntries
	float reaimRest = 0.0f;

	// SideFX Spring: its Hz and damping ratio come from the bodies' masses
	// (Hooke's constant and absolute damping converted, b3dop::mapSideFX), so the
	// masses they were made from are kept (in `extra`) and the joint is remade
	// when they change.
	bool massDependent = false;

	// Its key (network key + primitive offset) and place in Box3DJointTable.
	uint64_t key = 0;
	uint32_t slot = 0;

	Box3DJointExtra& ensureExtra()
	{
		if ( !extra )
			extra = std::make_unique<Box3DJointExtra>();
		return *extra;
	}
};

// The joint entries (Box3DJointState::table), found by key. They live in
// blocks: an entry never moves while it exists (it is its Box3D joint's user
// data, and the Glue lists, the networks' lists and the motor, re-aim and anchor
// lists point at it), and a network read makes its joints one after another in
// primitive order, so they sit together in memory as the per-step passes walk
// them. Freed slots are used again, lowest first, by the next entries made.
class Box3DJointTable
{
public:
	Box3DJointEntry* find( uint64_t key )
	{
		const auto it = myIndex.find( key );
		return it != myIndex.end() ? &at( it->second ) : nullptr;
	}
	const Box3DJointEntry* find( uint64_t key ) const
	{
		const auto it = myIndex.find( key );
		return it != myIndex.end() ? &at( it->second ) : nullptr;
	}

	// The entry for `key`, made (default) if there was none; true if made.
	std::pair<Box3DJointEntry*, bool> emplace( uint64_t key )
	{
		const auto [it, inserted] = myIndex.try_emplace( key, 0u );
		if ( !inserted )
			return { &at( it->second ), false };
		uint32_t slot;
		if ( !myFree.empty() )
		{
			// The lowest free slot: a network made again fills its slots in order.
			std::pop_heap( myFree.begin(), myFree.end(), std::greater<uint32_t>() );
			slot = myFree.back();
			myFree.pop_back();
		}
		else
		{
			slot = myEnd++;
			if ( ( slot >> kBlockShift ) >= myBlocks.size() )
				myBlocks.push_back( std::make_unique<Box3DJointEntry[]>( kBlockSize ) );
			myLive.push_back( 0 );
		}
		it->second = slot;
		myLive[slot] = 1;
		Box3DJointEntry& e = at( slot );
		e.key = key;
		e.slot = slot;
		return { &e, true };
	}

	// Drops the entry (its pointer is then stale; its slot is reset for reuse).
	void erase( Box3DJointEntry& e )
	{
		const uint32_t slot = e.slot;
		myIndex.erase( e.key );
		e = Box3DJointEntry();
		myLive[slot] = 0;
		myFree.push_back( slot );
		std::push_heap( myFree.begin(), myFree.end(), std::greater<uint32_t>() );
	}

	// Calls f( entry ) for every entry, in slot order. f may erase the entry it
	// is given.
	template <typename F> void forEach( F&& f )
	{
		for ( uint32_t s = 0; s < myEnd; ++s )
			if ( myLive[s] )
				f( at( s ) );
	}
	template <typename F> void forEach( F&& f ) const
	{
		for ( uint32_t s = 0; s < myEnd; ++s )
			if ( myLive[s] )
				f( static_cast<const Box3DJointEntry&>( at( s ) ) );
	}

	size_t size() const
	{
		return myIndex.size();
	}
	void reserve( size_t n )
	{
		myIndex.reserve( n );
	}

	// A rough size, for the memory estimate.
	size_t bytes() const
	{
		return myBlocks.size() * kBlockSize * sizeof( Box3DJointEntry ) + myLive.capacity() +
			   myFree.capacity() * sizeof( uint32_t ) +
			   myIndex.size() * ( sizeof( std::pair<const uint64_t, uint32_t> ) + 2 * sizeof( void* ) ) +
			   myIndex.bucket_count() * sizeof( void* );
	}

private:
	static constexpr uint32_t kBlockShift = 10;
	static constexpr uint32_t kBlockSize = 1u << kBlockShift;

	Box3DJointEntry& at( uint32_t slot ) const
	{
		return myBlocks[slot >> kBlockShift][slot & ( kBlockSize - 1 )];
	}

	std::vector<std::unique_ptr<Box3DJointEntry[]>> myBlocks;
	std::vector<uint8_t> myLive;  // per slot below myEnd: holds an entry
	std::vector<uint32_t> myFree; // a min-heap
	uint32_t myEnd = 0;			  // slots used so far
	std::unordered_map<uint64_t, uint32_t> myIndex;
};

// Whether the joint is an edge of the glue graph (the groups that run as one
// body, the contacts inside a group that are no hits): a SideFX Glue bond.
inline bool inGlueGraph( const Box3DJointEntry& e )
{
	return e.glue;
}

// The joint Box3D solves for the entry: its copy on a compound (Box3DJointEntry::carried) while it has one.
inline b3dop::JointHandle activeJoint( const Box3DJointEntry& e )
{
	return e.carried ? e.carried : e.handle;
}

// Whether the joint can move onto the compound its piece is parked in. A SideFX Spring's Hz come from its pieces'
// masses, and a re-aimed joint's frame A moves every frame: their pieces stay out of compounds.
inline bool carriable( const Box3DJointEntry& e )
{
	return !e.massDependent && !e.reaim;
}

// Whether the joint stops its two bodies colliding. A copy on a compound would do that for every piece of it, so across
// two glue groups such a joint keeps its pieces out of compounds. A world end has no shapes.
inline bool filtersBodies( const Box3DJointEntry& e )
{
	return ( !e.settings.collideConnected || e.type == b3dop::JointType::Filter ) && e.bodyA && e.bodyB;
}

// A Glue bond between two bodies (Glue to the world is not one): joins a glue group, and is never carried.
inline bool twoBodyBond( const Box3DJointEntry& e )
{
	return e.glue && e.bodyA && e.bodyB;
}

// Destroys the entry's copy on a compound, before its own joint goes.
inline void dropCarried( b3dop::Box3DWorld& world, Box3DJointEntry& e )
{
	if ( e.carried )
		world.destroyJoint( e.carried );
	e.carried = 0;
	e.carriesNothing = false;
}

// A body in a Glue network this frame: the impulse its contacts put on it over
// the frame's Box3D steps (collectGlueHits), which builds the bonds' `impact`,
// and the estimate of it as the frame begins (estimateGlueBreaks), which breaks
// them before the steps.
struct Box3DGlueNode
{
	b3dop::BodyHandle body = 0;
	float hits = 0.0f;
	float estimate = 0.0f;
	// The nodes it is glued to are Box3DGlueState::partners [partnerFirst, +partnerCount).
	int partnerFirst = 0;
	int partnerCount = 0;
};

// The constraint data a `constraint_name` refers to (a Box3D constraint
// relationship node, or SideFX constraint data mapped onto a Box3D joint per
// primitive), as last used.
struct Box3DJointKind
{
	b3dop::JointType type = b3dop::JointType::Weld;
	b3dop::JointSettings settings;
	// Attributes Replace Values on the node: float primitive attributes are the
	// value instead of a factor (b3dop::applyFloatAttribute).
	bool attributesReplace = false;
	bool sideFX = false; // SideFX data: type / settings come from mapSideFX per primitive
	b3dop::SideFXType sideFXType = b3dop::SideFXType::Glue;
	b3dop::SideFXSettings sideFXSettings;
};

// A network's Break Thresholds (Box3DJointThresholds.cpp): the entries its live
// constraints SOP gives (kBreakEntries) and a hash of them, whether every
// constraint is tested this step (At Frame or From Frame comes up, the entries
// or the network's geometry changed, or one reads the live input; otherwise
// only those whose readings were written), and that SOP's geometry while an
// entry reads it (Update from Input). `present` and `edited` are set by the
// sync: the network's own geometry has kBreakEntries (else its SOP is not
// looked at), and it changed since it was last read.
struct Box3DNetworkBreaks
{
	std::vector<b3dop::BreakRule> rules;
	uint64_t hash = 0;
	bool testAll = false;
	bool present = false, edited = false;
	GU_DetailHandle live;
};

// A constraint network: the two-point primitives of a Constraint Network DOP's
// relationship (or an object's ConstraintGeometry, with Attach Internal
// Constraints to Object).
struct Box3DJointNetwork
{
	uint64_t fingerprint = 0; // geometry identity + data ids of everything read
	// The values behind the fingerprint (networkValueHash), as last read or
	// written. Kept from the first fingerprint change between two steps on (an
	// edit upstream, or a SOP Solver after the solver, whose copy gives every
	// attribute a new data id), so that a new fingerprint over the same values
	// is not read again, and for one step after the network's first read (the
	// first SOP Solver copy); valueKnown is false after a write that must be
	// read. Dropped after kValueQuietSteps steps with no change from outside
	// (quietSteps counts them).
	bool trackValues = false;
	bool valueKnown = false;
	uint64_t valueHash = 0;
	int quietSteps = 0;
	// Box3DSharedState::nameVersion when last processed
	uint64_t nameVersion = 0;
	// Some primitive's anchors did not resolve (or resolve by an object's name):
	// bodies coming or going can change what it makes. Else only the removal of
	// a body one of its joints is on, or a rename, can.
	bool needsBodies = false;
	uint64_t liveStamp = 0; // stamp its current entries carry
	uint64_t visited = 0;	// last sync that saw it
	int objectId = -1;		// an object it was found on (and is written back through)
	// the relationship's name; empty: the object's ConstraintGeometry
	std::string relName;
	bool inGroup = true;  // found among the object's group (not affector) relationships
	bool writable = true; // the last write-back reached the geometry
	std::unordered_map<std::string, Box3DJointKind> kinds; // by data name, as last used
	bool kindsKnown = false;
	// Ragdoll agents its constraints name that left the crowd
	// (Box3DObjectSync::agentsGone): their constraints are dropped without a
	// warning. Bounded by the agents its geometry names.
	std::unordered_set<std::string> agentsGone;
	// Some constraint waits for the next step (a ragdoll made fresh this step):
	// read the network again then.
	bool retryNextStep = false;
	// The primitives the solver added after its last read (writeSticky's lines) with nothing else changed, its
	// fingerprint taken after: the next sync reads only these, unless something calls for a full read.
	std::vector<GA_Offset> appended;
	// Its live joints with a motor driven every step (SideFX Cone Twist with
	// motor_enabled), listed by each full read of the network: entries are only
	// erased when a read did not stamp them, so the pointers hold.
	std::vector<Box3DJointEntry*> motorEntries;
	// The node that made its geometry (SIM_Data::getCreatorId, -1: none): a
	// Constraint Network DOP's SOP import, whose SOP has the Break Thresholds.
	int creatorId = -1;
	Box3DNetworkBreaks breaks;
	// The current_P / current_orient last written to each point (by point
	// offset) by a joint with Box3DJointEntry::wroteAtPoint, what it compares
	// its anchors with to tell an edit upstream. Only those joints write it.
	std::vector<b3dop::JointFrame> pointWritten;
};

// The joints of the constraint networks, Box3DSharedState::joints (Box3DJointSync.cpp and its neighbours).
struct Box3DJointState
{
	// Entries are joint user data, so they must not move (Box3DJointTable keeps them in place).
	Box3DJointTable table;									  // key: network key + primitive offset
	std::unordered_map<uint64_t, Box3DJointNetwork> networks; // key: relationship name (or object id)
	// The joints re-aimed each frame (Box3DJointEntry::reaim), for reaimJoints;
	// entries stay in place in `table`, so the pointers hold until an entry is
	// erased (it leaves the list then).
	std::vector<Box3DJointEntry*> reaimEntries;
	// The joints on a moving world anchor's body (Box3DJointEntry::anchorBody),
	// for driveWorldAnchors.
	std::vector<Box3DJointEntry*> anchorEntries;
	// Live SideFX Spring joints last step: syncJoints looks for changed masses
	// only while there are any.
	size_t springEntries = 0;
	// The joints a sync made from a network's appended primitives alone (Box3DJointNetwork::appended): any means
	// the glue graph is made again.
	std::vector<Box3DJointEntry*> appended;
	// The joint entries of each network (key: network key) for jointsAfterStep, in primitive order, rebuilt only
	// after syncJoints erased joints or read a network whole (networkEntriesDirty). The entries a sync added from
	// appended primitives alone (entriesAppended, made or not) are merged into them in place instead.
	std::unordered_map<uint64_t, std::vector<Box3DJointEntry*>> networkEntries;
	bool networkEntriesDirty = true;
	std::vector<Box3DJointEntry*> entriesAppended;
	// Joints that went over their threshold in any of this frame's Box3D steps
	// (Substeps > 1), each destroyed right after the step it broke in
	// (breakJointsInStep) and listed once, for jointsAfterStep to mark broken.
	// Used only when brokenCollected is set.
	std::vector<void*> brokenThisFrame;
	bool brokenCollected = false;
	std::vector<void*> stepBroken; // one step's broken joints
	// The bodies awake after this frame's steps, a flag per b3dop::bodySlot
	// (markMovedBodies): the joint write-back's quiet check reads it in place of
	// asking Box3D per joint.
	std::vector<uint8_t> movedBodies;
	// Each body's move event in Box3DSharedState::moves this frame, by b3dop::bodySlot
	// (markMovedBodies; kNoMove: none): the joint write-back places its joints'
	// frames with the pose the event holds instead of asking Box3D per joint end.
	static constexpr uint32_t kNoMove = UINT32_MAX;
	std::vector<uint32_t> movePose;

	void beginFrame( bool substepped )
	{
		brokenCollected = substepped;
		brokenThisFrame.clear();
	}

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		size_t n = table.bytes() + box3dsolver::hashBytes( networks ) + bufferBytes( reaimEntries ) +
				   bufferBytes( anchorEntries ) + bufferBytes( appended ) + box3dsolver::hashBytes( networkEntries ) +
				   bufferBytes( entriesAppended ) + bufferBytes( brokenThisFrame ) + bufferBytes( stepBroken ) +
				   bufferBytes( movedBodies ) + bufferBytes( movePose );
		for ( const auto& [key, entries] : networkEntries )
			n += bufferBytes( entries );
		for ( const auto& [key, net] : networks )
			n += bufferBytes( net.appended ) + bufferBytes( net.motorEntries ) + bufferBytes( net.pointWritten );
		return n;
	}
};
