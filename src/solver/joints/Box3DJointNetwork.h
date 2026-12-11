// Box3DJointNetwork.h
//
// What Box3DJointSync.cpp (reads the networks, makes the joints) and
// Box3DJointBreak.cpp (after the step) share: the network's attribute names and
// the helpers that find and fingerprint a network's geometry.
#pragma once

#include "core/Box3DJoints.h"

#include <GA/GA_Types.h>
#include <cstdint>
#include <string>
#include <vector>

struct Box3DBreakClock;
struct Box3DJointEntry;
struct Box3DJointNetwork;
struct Box3DNetworkBreaks;
struct Box3DSharedState;
class GU_Detail;
class SIM_Geometry;
class SIM_GeometryCopy;
class SIM_Object;

// The Constraint Network DOP's attribute and group names.
inline constexpr const char* kConstraintName = "constraint_name";
inline constexpr const char* kNextConstraintName = "next_constraint_name";
inline constexpr const char* kBrokenGroup = "broken";
// Ours: the length a distance joint made with a negative Rest Length started
// at.
inline constexpr const char* kAutoRestLength = "auto_restlength";
// Where each live joint's anchors are after the last step (point attributes).
// P / orient stay the authored anchors: Houdini reads them as the anchors'
// initial world frames and moves its constraint guide with the pieces itself,
// so writing the live frames there drew every moving anchor twice as far.
inline constexpr const char* kCurrentP = "current_P";
inline constexpr const char* kCurrentOrient = "current_orient";
// Glue's feedback: the impulse its hits have accumulated
// (docs/agents/joints-sidefx.md).
inline constexpr const char* kImpact = "impact";
// Detail attribute of a Constraint Network: Glue rounds for a bond with a
// negative count.
inline constexpr const char* kPropagateIteration = "propagate_iteration";
// Detail attribute of the SOP a network comes from: the Box3D Solver SOP's
// Break Thresholds, one dictionary per entry (Box3DJointThresholds.cpp).
inline constexpr const char* kBreakEntries = "box3d_breaks";
// The primitive number a constraint had in that SOP (Update from Input finds a
// constraint there by it).
inline constexpr const char* kPrimId = "__primid";

// Where a network was found: a relationship of `object` (by name), or, with an
// empty name, the object's ConstraintGeometry.
struct NetworkSource
{
	bool inGroup = true;
	std::string relName;
};

// A primitive a Break Thresholds entry takes this step
// (Box3DJointThresholds.cpp): it switches to its next_constraint_name, or goes
// into the `broken` group, or both (`thenBreak`: a later entry took it after the
// switch).
struct ThresholdHit
{
	GA_Offset prim = GA_INVALID_OFFSET;
	bool switchToNext = false;
	bool thenBreak = false;
};
// The network's Break Thresholds for this step (Box3DJointNetwork::breaks),
// from the kBreakEntries detail attribute of the SOP its geometry comes from
// (the SOP path of the node that made it), at the step's end. That SOP is only
// cooked when the network's own geometry has the attribute.
void refreshNetworkBreaks( const Box3DBreakClock& clock, Box3DJointNetwork& net );
// The primitives of a network's geometry that the Break Thresholds take this
// step, in primitive order, from the readings on them (angle, distance, impact,
// torque), as RBD Bullet Solver's break wrangle. `entries`: test only the
// primitives of those joints that are not quiet (their readings were written
// this step); null for every primitive.
void findThresholdBreaks( const Box3DNetworkBreaks& breaks, const Box3DBreakClock& clock, const GU_Detail* gdp,
						  const std::vector<Box3DJointEntry*>* entries, std::vector<ThresholdHit>& hits );

const SIM_Geometry* networkGeometry( const SIM_Object& obj, const NetworkSource& src );
SIM_GeometryCopy* writableNetworkGeometry( SIM_Object& obj, const NetworkSource& src );
// Everything the joints are read from: equal fingerprints mean nothing to
// re-read.
uint64_t networkFingerprint( const GU_Detail* gdp );
// The same by value (a pass over every point and primitive): equal hashes mean
// nothing to re-read, though the data ids changed (Box3DJointNetwork::trackValues).
uint64_t networkValueHash( const GU_Detail* gdp );
// A joint frame and its anchor frame (identity offsets pass through bit for
// bit), and a frame as the geometry stores it (`exact`: a 64-bit P, so as is).
b3dop::JointFrame anchorFrameOf( const b3dop::JointFrame& joint, const b3dop::JointFrame& adj );
b3dop::JointFrame asStored( const b3dop::JointFrame& f, bool exact );
// A bond inside a compound (Box3DJointEntry::wroteAtPoint): one end's anchor
// with its compound's current pose, as the geometry stores it (`p64`: a 64-bit
// P). False if the compound or joint is not the one its anchors were read for.
bool compoundAnchorNow( const Box3DSharedState& st, const Box3DJointEntry& e, bool second, bool p64,
						b3dop::JointFrame& out );
