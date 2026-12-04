// Box3DJointState.h
//
// The solver's joint state: one entry per joint made from a constraint network
// primitive, the Glue nodes and kinds, and the networks. Box3DSharedState holds
// them (Box3DState.h).
#pragma once

#include "core/Box3DBreakRules.h"
#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "sync/Box3DAttribNames.h"

#include <GA/GA_Types.h>
#include <GU/GU_DetailHandle.h>
#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// The parts of a joint entry that few joints use (Box3DJointEntry::extra).
struct Box3DJointExtra
{
	// ---- read every step for each joint that has an extra (markQuietJoints,
	// writeJointResults): first, so they share a cache line.

	// SideFX Glue: its accumulated `impact` (the attribute of the same name),
	// kept from step to step; its options are glueParams.
	float glueImpact = 0.0f;
	// A world end whose authored anchor moves (animated constraint geometry): the
	// shapeless kinematic body the joint holds instead of the world, which end it
	// is, and where the body goes this frame (driveWorldAnchors). 0: none.
	bool anchorOnA = false;
	b3dop::BodyHandle anchorBody = 0;
	// A bond inside a compound (Box3DJointEntry::inCompound): its two anchors in
	// the compound body's space, which hold while the compound and the joint last,
	// and the compound (Box3DCompound::serial, 0: none) and joint they were read
	// for. writeJointResults places them with the compound's pose each frame.
	uint64_t compoundSerial = 0;
	b3dop::JointHandle compoundJoint = 0;
	b3dop::JointFrame compoundA, compoundB;

	// ---- the rest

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
};

// One joint made from a primitive of a constraint network (Box3DJointSync.cpp).
//
// The fields are in the order the per-step passes touch them: a fracture has
// tens of thousands of joints, each entry a node of its own, so what
// markQuietJoints and writeJointResults read for every joint comes first, to
// cost a cache line or two rather than one per field. Keep new per-step fields
// in the first part.
struct Box3DJointEntry
{
	// ---- hot: read for every joint every step

	b3dop::JointHandle handle = 0; // 0: none (broken, or its anchors did not resolve)
	b3dop::BodyHandle bodyA = 0;   // 0: the world
	b3dop::BodyHandle bodyB = 0;
	// What only some joints keep, made on first use so the others do not carry
	// it (about a quarter of an entry).
	std::unique_ptr<Box3DJointExtra> extra;
	GA_Offset prim = GA_INVALID_OFFSET;
	b3dop::JointType type = b3dop::JointType::Weld;
	// distance made with restlength < 0: written to `auto_restlength` once
	float madeRestLength = -1.0f;
	// What a bond inside a compound last wrote of `impact` (inCompound).
	float impactWritten = -1.0f;
	bool broken = false; // broke (force / torque threshold): never remade
	// Live frames written (wroteA / wroteB below hold them).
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
	// load (core/Box3DGlue.h, docs/agents/joints-sidefx.md); its bond and
	// `impact` are in `extra`.
	bool glue = false;
	// A Glue bond between two pieces of one compound (Box3DCompoundSync.cpp):
	// the weld carries nothing, so its force, torque, distance and angle are
	// written as zero once and only `impact` after that. feedbackZeroed /
	// impactWritten say what was written.
	bool inCompound = false;
	bool feedbackZeroed = false;

	// ---- read or written when the joint is written

	// Live frames: after each step the anchors' current_P / current_orient are
	// set to where the joint's frames are (written networks only). What was
	// written, to tell our writes from edits upstream.
	b3dop::JointFrame wroteA, wroteB;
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
	uint64_t network = 0;		   // key of its Box3DJointNetwork
	uint64_t stamp = 0;			   // its network's liveStamp when last seen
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
	bool reaimListed = false; // in Box3DSharedState::reaimEntries
	float reaimRest = 0.0f;

	// Its place in Box3DSharedState::glueBonds, -1 when it is not a live bond.
	int glueIndex = -1;
	// SideFX Spring: its Hz and damping ratio come from the bodies' masses
	// (Hooke's constant and absolute damping converted, b3dop::mapSideFX), so the
	// masses they were made from are kept (in `extra`) and the joint is remade
	// when they change.
	bool massDependent = false;

	Box3DJointExtra& ensureExtra()
	{
		if ( !extra )
			extra = std::make_unique<Box3DJointExtra>();
		return *extra;
	}
};

// Whether the joint is an edge of the glue graph (the groups that run as one
// body, the contacts inside a group that are no hits): a SideFX Glue bond.
inline bool inGlueGraph( const Box3DJointEntry& e )
{
	return e.glue;
}

// A body in a Glue network this frame and the impulse its contacts put on it
// over the frame's Box3D steps.
struct Box3DGlueNode
{
	b3dop::BodyHandle body = 0;
	float hits = 0.0f;
	// The impulse estimate of the frame's contacts (estimateGlueHits): its
	// group's first step that has one (`estimateStep` is the step being worked
	// out).
	float estimate = 0.0f;
	float estimateStep = 0.0f;
	std::vector<b3dop::BodyHandle> partners; // bodies it is glued to
	std::vector<Box3DJointEntry*> bonds;	 // the live bonds it is in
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
	// is not read again; valueKnown is false after a write that must be read.
	// Dropped after kValueQuietSteps steps with no change from outside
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
	// Its live joints with a motor driven every step (SideFX Cone Twist with
	// motor_enabled), listed by each full read of the network: entries are only
	// erased when a read did not stamp them, so the pointers hold.
	std::vector<Box3DJointEntry*> motorEntries;
	// The node that made its geometry (SIM_Data::getCreatorId, -1: none): a
	// Constraint Network DOP's SOP import, whose SOP has the Break Thresholds.
	int creatorId = -1;
	Box3DNetworkBreaks breaks;
};

// What one bond adds to the signature of the bond list (kGlueCountSalt for the
// bond itself): the same whichever way round its two bodies are.
constexpr uint64_t kGlueCountSalt = 0x9E3779B97F4A7C15ull;

inline uint64_t glueBondHash( b3dop::BodyHandle bodyA, b3dop::BodyHandle bodyB )
{
	uint64_t a = static_cast<uint64_t>( bodyA ), b = static_cast<uint64_t>( bodyB );
	if ( a > b )
		std::swap( a, b );
	return b3dop::mixHash( b3dop::mixHash( 0x5bd1e995ull, a ), b );
}
