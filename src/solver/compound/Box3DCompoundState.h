// Box3DCompoundState.h
//
// The solver's compound state: glued groups run as one body, and their members.
#pragma once

#include "core/Box3DCompound.h"
#include "core/Box3DGlue.h"
#include "core/Box3DMotionMath.h"
#include "core/Box3DShapes.h"
#include "core/Box3DSideFX.h"
#include "core/Box3DWorld.h"
#include "solver/Box3DAttribNames.h"
#include "solver/Box3DBodyState.h"
#include "solver/Box3DMemory.h"

#include <GA/GA_Types.h>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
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
	float inertia[3] = {};		   // about its centre of mass, in its own axes: xx yy zz
	float inertiaOff[3] = {};	   // and xy xz yz
	int shapeFirst = 0;			   // its shapes are [shapeFirst, +shapeCount) in
	int shapeCount = 0;			   // the compound's, in creation order
	b3dop::BodyProps props;		   // as merged
	uint64_t shapeSig = 0;		   // as merged
	// Its glue node (Box3DGlueState::nodes), -1: none. Set by
	// indexGlueNodes.
	int glueNode = -1;
};

// A glued group run as one Box3D body (core/Box3DCompound.h).
struct Box3DCompound
{
	b3dop::BodyHandle body = 0;
	// Unique among the compounds the solver ever made (Box3DSharedState::
	// compound.serial): what a bond's kept anchors were read for
	// (Box3DJointEntry::keptSerial). A member's lp / lq and the body's origin
	// never change while the compound lasts (shrink only drops members).
	uint64_t serial = 0;
	std::vector<Box3DCompoundMember> members;
	b3dop::BodyProps bodyProps; // its body-level settings: the members' combined (mergedBodyProps)
	// Its members' mass as one body, in its body's space (applyMemberMass). A held compound's body has none: the glue
	// estimate takes it from here.
	b3dop::MergedBody memberMass;
	// The static or animated piece the group is glued to (0: none, a dynamic compound). It is no member and keeps
	// its own body: the compound body is of its type, at its pose, and follows it (driveHeldCompounds).
	b3dop::BodyHandle holder = 0;
	uint64_t holderKey = 0;
	b3dop::BodySettings::Type holderType = b3dop::BodySettings::Type::Static;
	// Every static or animated piece of its group, as (key, body): any of them changing (activated, say) regroups.
	std::vector<std::pair<uint64_t, b3dop::BodyHandle>> holding;
	bool writePieces = false; // a static compound's pieces have no move events: write them once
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
	// Drag and speed limits (refreshCompoundMotion): its pieces' combined, as
	// Bullet's glue cluster takes them, and whether there are any. pieceForce /
	// pieceTorque: the forces its pieces put on it in this Box3D step (about its
	// centre), which its drag works on (applyExternalForces).
	b3dop::MotionParams motion;
	bool hasMotion = false;
	float pieceForce[3] = { 0, 0, 0 };
	float pieceTorque[3] = { 0, 0, 0 };
};

// Where a piece is held: its compound, and its index in `members`.
struct Box3DCompoundPlace
{
	Box3DCompound* compound = nullptr;
	int member = -1;
};

// The compounds of Glue as One Body and the joints carried onto them, Box3DSharedState::compound.
struct Box3DCompoundState
{
	// The live compounds and each piece's own body -> its compound and index.
	std::vector<std::unique_ptr<Box3DCompound>> list;
	std::unordered_map<b3dop::BodyHandle, Box3DCompoundPlace> placeOf;
	// The last Box3DCompound::serial given out.
	uint64_t serial = 0;
	// The pieces in a compound or showing its `compound_id` (keys into Box3DSharedState::mirror), so one that leaves
	// it shows -1 even if it never showed its id.
	std::vector<uint64_t> idKeys;
	// Bumped whenever placeOf changes (dissolve, shrink, parkPieces), for
	// carryCompoundJoints.
	uint64_t version = 0;
	// What the compounds were last made to match: the glue's topologyVersion, the
	// bodyVersion and the switch. An unchanged scene skips the work.
	uint64_t groupedVersion = ~static_cast<uint64_t>( 0 );
	uint64_t groupedBodyVersion = ~static_cast<uint64_t>( 0 );
	bool groupedAsCompounds = false;
	// A retype may have changed what a compound's pieces were merged with: they are checked again.
	bool groupsRecheck = false;
	// Each compound's body -> the glue group its pieces are in, for contacts
	// with a compound of the same group (estimateGlueBreaks and collectGlueHits
	// make it).
	std::unordered_map<b3dop::BodyHandle, int> glueGroup;
	// Joints on parked pieces (carryCompoundJoints): bumped whenever a joint that is not a two-body bond is made;
	// the keys of those joints as of carryListMade; the `version` the copies were last made for; how many
	// entries have one or carry nothing.
	uint64_t otherJointsMade = 0;
	uint64_t carryListMade = ~static_cast<uint64_t>( 0 );
	std::vector<uint64_t> carryList;
	uint64_t carryCompounds = ~static_cast<uint64_t>( 0 );
	size_t carriedCount = 0;

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		using box3dsolver::hashBytes;
		size_t n = bufferBytes( list ) + hashBytes( placeOf ) + bufferBytes( idKeys ) + hashBytes( glueGroup ) +
				   bufferBytes( carryList );
		for ( const std::unique_ptr<Box3DCompound>& c : list )
		{
			if ( c )
				n += sizeof( Box3DCompound ) + bufferBytes( c->members ) + bufferBytes( c->holding ) +
					 bufferBytes( c->shapeHits ) + bufferBytes( c->shapeMembers );
		}
		return n;
	}
};
