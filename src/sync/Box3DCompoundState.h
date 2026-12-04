// Box3DCompoundState.h
//
// The solver's compound state: glued groups run as one body, and their members.
#pragma once

#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DMotion.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "sync/Box3DAttribNames.h"
#include "sync/Box3DBodyState.h"

#include <GA/GA_Types.h>
#include <cstdint>
#include <utility>
#include <vector>

// The point attribute of a glued piece: its compound (Write Compound IDs).
inline constexpr const char* kCompoundIdName = "compound_id";

// One piece of a compound: its own body (disabled while merged) and where it
// sits in the compound body's space. `entry` is refreshed by every
// syncCompounds before use; key / body / props / shapeSig are what the piece
// was merged with, so a change is seen.
struct Box3DCompoundMember
{
	uint64_t key = 0; // makeBodyKey of the entry
	b3dop::BodyHandle body = 0;
	Box3DBodyMirror* entry = nullptr;
	float lp[3] = { 0, 0, 0 };	   // position in the compound body's space
	float lq[4] = { 0, 0, 0, 1 };  // rotation in the compound body's space
	float centre[3] = { 0, 0, 0 }; // the piece's centre of mass, in its own space
	float mass = 0.0f;			   // the piece's own mass
	int shapeFirst = 0;			   // its shapes are [shapeFirst, +shapeCount) in
	int shapeCount = 0;			   // the compound's, in creation order
	b3dop::BodyProps props;		   // as merged
	uint64_t shapeSig = 0;		   // as merged
	// Its glue node (Box3DSharedState::glueNodes), -1: none. Set by
	// refreshGlueSlots.
	int glueNode = -1;
};

// A glued group run as one Box3D body (core/Box3DCompound.h).
struct Box3DCompound
{
	b3dop::BodyHandle body = 0;
	// Unique among the compounds the solver ever made (Box3DSharedState::
	// compoundSerial): what a bond's kept anchors were read for
	// (Box3DJointEntry::compoundSerial). A member's lp / lq and the body's origin
	// never change while the compound lasts (shrink only drops members).
	uint64_t serial = 0;
	std::vector<Box3DCompoundMember> members;
	// The impulse of each contact on its shapes in the last Box3D step read for
	// the glue (contactImpulsesByShapeKey, addCompoundGlueHits).
	std::vector<b3dop::ShapeImpulse> shapeHits;
	// Each shape of its body (its key) and the member it is a copy of, sorted by
	// key, and the body's shape count it was made for (-1: none). Made when a
	// contact first needs it, again when the count changes or a key is missing.
	std::vector<std::pair<uint64_t, int>> shapeMembers;
	int shapeMembersCount = -1;
	// Where its body is after the last step, read once before the live frames
	// are written (refreshLivePoses).
	b3dop::BodyPose livePose;
	bool livePoseOk = false;
	// For the inertial load (glueCompoundLoad): its motion before and after the
	// last Box3D step, and its pose after it, read once per step
	// (addCompoundGlueHits).
	b3dop::MergedBody stepPre, stepPost;
	bool stepPreOk = false;
	b3dop::BodyPose postPose;
	// Drag and speed limits (refreshCompoundMotion): its pieces' combined, as
	// Bullet's glue cluster takes them, and whether there are any. pieceForce /
	// pieceTorque: the forces its pieces put on it in this Box3D step (about its
	// centre), which its drag works on (applyExternalForces).
	b3dop::MotionParams motion;
	bool hasMotion = false;
	float pieceForce[3] = { 0, 0, 0 };
	float pieceTorque[3] = { 0, 0, 0 };
};

// What one b3dop::bodySlot is to the glue (Box3DSharedState::glueSlots,
// refreshGlueSlots): the body it was filled for, its glue node and, for a
// parked piece, its compound and index in the compound's members. `shared`:
// two bodies of the slot were listed (a gone body's handle kept beside a new
// one), so a lookup goes to the hash maps instead.
struct Box3DGlueSlot
{
	b3dop::BodyHandle body = 0;
	Box3DCompound* compound = nullptr;
	int member = -1;
	int node = -1;
	bool shared = false;
};
