// Box3DCompoundInternal.h
//
// What the Box3DCompound*.cpp files share (the sync, the splits, the
// per-step queries): helpers that used to be local to one file.
// Only those files, Box3DGlueEstimate.cpp and Box3DSticky.cpp (memberOfHit) include it.
#pragma once

#include "Box3DCompoundSync.h"
#include "Box3DState.h"
#include "core/Box3DCompound.h"

#include <unordered_map>
#include <vector>

namespace compoundsync
{

using b3dop::BodyHandle;
using Pose = b3dop::BodyPose;

bool bodyPose( const b3dop::Box3DWorld& w, BodyHandle h, Pose& out );

// Where a piece is when its compound body is at `body`.
Pose placed( const Pose& body, const Box3DCompoundMember& m );

// The centre of mass of a piece placed at `pp`.
void centreOf( const Pose& pp, const Box3DCompoundMember& m, double out[3] );

// A body's centre of mass and velocity, as the rigid body pieceVelocity needs.
bool bodyMotion( const b3dop::Box3DWorld& w, BodyHandle h, b3dop::MergedBody& mb, bool& awake );

// A piece the compound can carry: a plain dynamic body.
bool eligible( const Box3DBodyMirror& e );

// A piece that holds a group: static, or animated (its compound is kinematic).
bool holds( const Box3DBodyMirror& e );

uint64_t keyOf( const Box3DBodyMirror& e );

// A move event for a piece of `entry` put at `pp`.
b3dop::BodyMove moveAt( Box3DBodyMirror& entry, BodyHandle body, const Pose& pp, bool asleep,
						const float lin[3] = nullptr, const float ang[3] = nullptr );

// Enables the pieces where the compound left them and destroys the compound
// body. Pieces whose entry is gone (`entry` null) were destroyed with their
// points.
void dissolve( Box3DSharedState& st, Box3DCompound& c );

// Points each piece at its entry now (null: its point, and body, are gone).
// True if some piece is gone, was edited, or differs from what was merged.
bool resolveMembers( Box3DSharedState& st, Box3DCompound& c );

// Which Glue bonds join two pieces of one compound. `nodes`: only the bonds of
// those glue nodes (the components a change was in); null: all.
void markCompoundBonds( Box3DSharedState& st, const std::vector<int>* nodes = nullptr );

// Takes the pieces whose component is not `mainId` out of the compound and
// keeps the body (and the contacts of the pieces that stay): they are enabled
// where the compound has them, their shapes destroyed, and the body keeps the
// momentum of the pieces that stay, which still move as one rigid body. False,
// with nothing changed, if the compound's body cannot be read.
bool shrink( Box3DSharedState& st, Box3DCompound& c, const std::vector<int>& cid, int mainId );

// One compound from `group` (sorted by key, the first is the leader, the
// compound's origin). False, with nothing changed, if Box3D refuses a shape.
bool merge( Box3DSharedState& st, const std::vector<Box3DBodyMirror*>& group );

// Every joint that is not a bond with an end on a parked piece gets a copy on the compound's body
// (Box3DJointEntry::carried, Box3DCompoundJoints.cpp), made again when the compounds or those joints changed. True if
// a joint that cannot be carried (carriable, filtersBodies) has an end on a parked piece: its group must be worked out
// again.
bool carryCompoundJoints( Box3DSharedState& st );

// The piece of glue node `node` if it can be in a compound (a live, eligible
// piece on no joint but its bonds and joints it can carry), else null.
Box3DBodyMirror* compoundPiece( Box3DSharedState& st, int node );

// The static or animated piece of a glue node that holds its group (holds), null if it is neither.
Box3DBodyMirror* holderPiece( Box3DSharedState& st, int node );

// The glue sets (Box3DGlueSets, Box3DCompoundSets.cpp). resetGlueSets: made
// again from every node's component (`of`, `count` of them) and whether each is
// blocked. setGlueSet: `nodes` (one whole component) taken out of their sets
// into a new one. noteGlueSetsCurrent: they hold for the bonds and cuts as they
// are now.
void resetGlueSets( Box3DSharedState& st, const std::vector<int>& of, int count, const std::vector<char>& blocked );
void setGlueSet( Box3DSharedState& st, const std::vector<int>& nodes, bool blocked );
void noteGlueSetsCurrent( Box3DSharedState& st );

// Whether this frame's glue changes are bonds added at the end of glueBonds
// (and pieces tied by other new joints) since the sets were last current.
bool onlyBondsAdded( const Box3DSharedState& st );

// Joins the sets of the bonds added since they were current (onlyBondsAdded).
// A set that changed and can still be one compound goes on to be worked out
// (a node of it in `seeds`); a compound in a set that can no longer be one is
// dissolved (`membership` set).
void joinAddedBonds( Box3DSharedState& st, std::vector<int>& seeds, bool& membership );

// Bonds broke inside compounds (st.glueTouched: their nodes). For each compound
// that loses pieces, the pieces leave it (shrink) and groups of two or more
// become compounds of their own, with work in proportion to the pieces that
// left and not to the compounds. What it cannot do that way is left in
// glueTouched for the full regrouping.
void splitOffSmallPieces( Box3DSharedState& st );

// The member a shape of the compound's body is a copy of (by the key
// shapeKeysByHandle names it with), -1 if none. c.shapeMembers is made again
// when a key is missing, once per `remade` (shapes recreated with the same count
// leave it stale).
int memberOfHit( const Box3DSharedState& st, Box3DCompound& c, uint64_t key, bool& remade );

} // namespace compoundsync
