// Box3DJointSync.h
//
// Constraint networks: the geometry of a Constraint Network DOP's relationship
// (or an object's ConstraintGeometry, with Attach Internal Constraints to
// Object). Each two-point primitive is one Box3D joint:
//   prim  constraint_name   the Data Name of a Box3D constraint relationship
//   wired into the
//                           Constraint Network: it gives the joint type and
//                           settings. SideFX's Glue / Hard / Spring / Bullet
//                           Soft / Cone Twist data are mapped onto Box3D joints
//                           (b3dop::mapSideFX)
//   prim  constraint_type   position / rotation / all (missing: position),
//                           SideFX data only
//   prim  <setting>         modifies that node's value (b3dop::jointParams
//   names, or
//                           b3dop::sideFXParams for SideFX data): floats
//                           multiply, toggles / vectors / Euler angles
//                           (degrees) replace
//   prim  next_constraint_name   switched to when the joint breaks
//   point name              the body: a piece's `name` in any solved object,
//   "object/piece", an
//                           object with one body, or an affector object; empty:
//                           the world
//   point P, orient         that body's joint frame in world space when the
//   joint is made
// The solver calls syncJoints() once per step after the bodies are synced, and
// jointsAfterStep() after the step (breaking, feedback). Both run with
// Box3DSharedState::mutex held.
#pragma once

#include "core/Box3DGlue.h"
#include "core/Box3DWorld.h"

#include <vector>

class SIM_ObjectArray;
class SIM_Solver;
struct Box3DSharedState;
struct Box3DJointEntry;

struct Box3DJointCounts
{
	int networks = 0; // networks seen
	int created = 0;  // joints made (new, or remade after a change)
	int updated = 0;  // live setting changes
	int removed = 0;  // joints whose primitive (or network) went away
	// primitives whose constraint_name names no Box3D or supported SideFX
	// constraint relationship
	int unknown = 0;
	int unresolved = 0; // an anchor name that matches no body
	// a constraint_type of position or rotation on one of our own joint nodes
	// (it is read for SideFX data only)
	int typeIgnored = 0;
	int badAnchorId = 0;	  // an anchor_id that is no point / vertex of its object
	int agentAnchors = 0;	  // agent anchors on a transform with no body on or above
	int anchorNoGeometry = 0; // anchor_id on a body whose geometry was not read
	int notLines = 0;		  // primitives that are not two-point lines
	int failed = 0;			  // Box3D refused (both ends the world, the same body twice, ...)
};

// True if any object has a constraint network (cheap: no geometry is read). The
// sync keeps per-object name lookups only while this is true.
bool anyJointNetwork( SIM_ObjectArray& objects );

// `solver` (here and in jointsAfterStep) is for Performance Monitor events.
void syncJoints( Box3DSharedState& st, SIM_ObjectArray& objects, Box3DJointCounts& counts, const SIM_Solver* solver );

// SideFX Glue (core/Box3DGlue.h) has two sources, as in RBD Bullet Solver.
// Before the frame's steps: syncJoints lists the live bonds and their bodies;
// estimateGlueBreaks gives each glue node its `estimate` from the contacts of
// the glued bodies (core/Box3DGlueEstimate.h, Box3DGlueEstimate.cpp);
// advanceGlue( dt, true ) (dt: the whole frame's time) decays each bond's
// `impact` and queues the bonds whose impact plus the spread estimates passes
// their strength; breakGlueBeforeStep breaks them, so the steps run without
// them. After each Box3D step collectGlueHits adds the impulse the glued
// bodies' contacts carried to their `hits`; after the frame's steps
// advanceGlue( 0, false ) spreads those, adds them to each `impact` (what is
// written) and queues the bonds over their strength for jointsAfterStep.
void estimateGlueBreaks( Box3DSharedState& st, const SIM_Solver* solver );
// Marks `bodies` (sorted) for Box3DWorld::collideMarked and takes the mark off
// the bodies the last call marked that are not in it.
void setGlueMarks( Box3DSharedState& st, const std::vector<b3dop::BodyHandle>& bodies );
// The bonds advanceGlue queued before the steps: their joints destroyed, taken out of the glue
// lists, and the compounds and glue filters worked out again, before the
// frame's steps. jointsAfterStep writes them as broken. `solver` is for
// Performance Monitor events.
void breakGlueBeforeStep( Box3DSharedState& st, const SIM_Solver* solver );
// Box3DJointSync.cpp: the bonds in st.glueRemoved taken out of the glue lists.
void removeGlueBonds( Box3DSharedState& st );
// The glue group of each node (st.glueGroup), worked out again if the bonds
// changed since: pieces of one group are what contacts inside it (weight) are
// told from real hits by.
void refreshGlueGroups( Box3DSharedState& st );
// Moving world anchors (Box3DJointEntry::anchorBody): before the steps, each
// anchor body is given its target for the frame, so Box3D moves it there over
// the frame's steps with the velocity that takes, as Bullet moves its anchor
// body. A body whose joint is gone is destroyed.
void driveWorldAnchors( Box3DSharedState& st );
// Destroys the joint's moving world anchor body, if it has one (with it any
// joint still on it), and takes the entry off the list.
void releaseWorldAnchor( Box3DSharedState& st, Box3DJointEntry& e );
// The joint's local frames, as jointLocalFrames gives them, with an end on a
// moving world anchor's body relative to the world, as a world end's is.
bool jointLocalFramesOf( const b3dop::Box3DWorld& world, const Box3DJointEntry& e, b3dop::JointFrame& a,
						 b3dop::JointFrame& b );
// Gives every dynamic piece of a glue group, and each compound of it, the
// group's mass-weighted friction and bounce, as Bullet's glue clusters have;
// a piece no longer in a group gets its own back. Does nothing unless the
// bonds, the compounds or (`bodiesChanged`) the bodies changed since it last
// ran. Box3DGlueMaterial.cpp.
void applyGlueMaterials( Box3DSharedState& st, bool bodiesChanged );
// The dynamic pieces of one glue group do not collide with each other, nor with
// a compound of it, as in Bullet, where the group is one rigid body. Static and
// kinematic pieces are left out and do not join groups. Once a frame, after
// syncCompounds; does nothing unless the bonds, the compounds or (`retyped`) a
// body's type changed. Box3DGlueFilter.cpp.
void applyGlueNoCollide( Box3DSharedState& st, bool retyped );
// The live bonds as glueAdvance / glueComponents take them, in the order of
// `glueBonds`. `withParams` adds each bond's strength settings and impact;
// `blankBroken` turns a broken bond into one that joins nothing.
std::vector<b3dop::GlueBond> glueBondList( const Box3DSharedState& st, bool withParams, bool blankBroken );
// `solver` is for the Glue Hits sub-stages' Performance Monitor events.
void collectGlueHits( Box3DSharedState& st, const SIM_Solver* solver );
void advanceGlue( Box3DSharedState& st, float dt, bool estimates );

// Before the steps: the position-only SideFX joints whose rest anchors are
// together (Box3DJointEntry::reaim) aim their shifted frame along the anchors'
// current line again, as Bullet makes its constraints every frame.
void reaimJoints( Box3DSharedState& st );

// Before the steps: each SideFX Cone Twist motor (Box3DJointNetwork::
// motorEntries) sets its spherical joint's motor for this frame, toward its
// target (b3dop::coneTwistMotorVelocity) with Bullet's strength
// (b3dop::coneTwistMotorTorque), and wakes the joint's bodies when it turns it.
void driveJointMotors( Box3DSharedState& st );

// Substeps > 1, after each Box3D step of the frame: the joints that
// went over their force / torque threshold in it (Box3D's joint events) are
// destroyed now, so the frame's later steps run without them, and kept in
// st.brokenThisFrame for jointsAfterStep to mark broken.
void breakJointsInStep( Box3DSharedState& st );

// After the step: joints over their force / torque threshold are destroyed and
// marked broken (`broken` primitive group, or switched to their
// next_constraint_name), and the live frames and feedback attributes are
// written onto the networks. Returns the number of joints that broke.
int jointsAfterStep( Box3DSharedState& st, SIM_ObjectArray& objects, const SIM_Solver* solver );
