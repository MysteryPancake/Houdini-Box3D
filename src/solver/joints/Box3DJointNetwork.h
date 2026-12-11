// Box3DJointNetwork.h
//
// What the parts that read or write constraint networks share (the joint sync,
// the joints after the step, sticky collisions, pins): the network's attribute
// names and the helpers that find, fingerprint and write a network's geometry.
#pragma once

#include "core/Box3DJoints.h"

#include <GA/GA_Types.h>
#include <cstdint>
#include <functional>
#include <initializer_list>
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
class SIM_ObjectArray;
class SIM_Relationship;
class SIM_Solver;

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

// Where a network's geometry is, before there is a Box3DJointNetwork
// (Box3DJointNetwork.cpp, as the helpers below it up to the fingerprint).
const SIM_Relationship* networkRelationship( const SIM_Object& obj, const NetworkSource& src );
const SIM_Geometry* networkGeometry( const SIM_Object& obj, const NetworkSource& src );

// A network the sync found (Box3DSharedState::jointNetworks): its geometry, and
// the geometry to write to (the first ask of a frame copies it). Null: its
// object or its data is gone.
const SIM_Geometry* networkGeometry( const SIM_ObjectArray& objects, const Box3DJointNetwork& net );
SIM_GeometryCopy* writableNetworkGeometry( const SIM_ObjectArray& objects, const Box3DJointNetwork& net );
// Each network this sync found that has geometry, locked for reading.
void forEachNetworkGeometry(
	const Box3DSharedState& st, const SIM_ObjectArray& objects,
	const std::function<void( uint64_t key, const Box3DJointNetwork& net, const GU_Detail& gdp )>& f );

// The solver's own writes to a network are not edits to it: every writer calls
// one of these two once its write lock is released. keepNetworkRead when the
// joints already stand for the new geometry (lines to be read on their own go
// in Box3DJointNetwork::appended): the fingerprint is taken again, unless a full
// read is still to come (`solver`: times the hashing in jointsAfterStep's
// stage). rereadNetwork when the next sync must read the whole network.
void keepNetworkRead( const SIM_ObjectArray& objects, Box3DJointNetwork& net, const SIM_Solver* solver = nullptr );
void rereadNetwork( Box3DJointNetwork& net );
// Nothing changed since the network's fingerprint was last taken (before a
// write, whether keepNetworkRead can follow it).
bool networkAsRead( const Box3DJointNetwork& net, const GU_Detail* gdp );

// For the lines the solver appends (sticky collisions, pins). Each makes what
// the geometry is missing and says whether it added an attribute: point `name`
// and constraint_name; current_P / current_orient; a float primitive attribute.
bool ensureLineAttributes( GU_Detail* gdp );
bool ensureCurrentFrameAttributes( GU_Detail* gdp );
bool ensureFloatPrimAttribute( GU_Detail* gdp, const char* name, int size, double def );
// New data ids for P and for each of these attributes that is there.
void bumpLineDataIds( GU_Detail* gdp, std::initializer_list<const char*> points,
					  std::initializer_list<const char*> prims );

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
