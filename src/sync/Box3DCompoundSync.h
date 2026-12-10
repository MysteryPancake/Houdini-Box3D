// Box3DCompoundSync.h
//
// Glued groups run as one Box3D body (core/Box3DCompound.h). The solver calls
// syncCompounds() each step after syncJoints(), and expandCompoundMoves()
// after the step. Both run with Box3DSharedState::mutex held.
//
// A group of pieces joined by Glue bonds becomes a compound when every piece is
// a plain dynamic body; their other joints move onto the compound's body (but a
// SideFX Spring, a re-aimed joint, or one with Collide Connected off to a body
// outside the group keeps its piece out); their body-level settings are combined
// and their inertia summed. Static or animated pieces hold the
// group instead of joining it: the others run as a static or kinematic compound
// (a held compound), unless two animated pieces, or one and a static piece,
// hold it, which stays on welds. Each piece keeps its own Box3D body, disabled
// (Box3D parks a disabled body's joints, so the welds sleep with it), and the
// compound body carries copies of the pieces' shapes. The per-point sync,
// mirror entries and joints stay as they are. A group that changes is
// dissolved: its pieces are enabled where the compound left them.
#pragma once

#include "core/Box3DWorld.h"

struct Box3DBodyMirror;
struct Box3DCompound;
class SIM_Solver;
struct Box3DSharedState;

// Merges the groups that qualify and dissolves the ones that changed (a bond
// broke, a piece was removed, rebuilt or edited). With the solver's switch
// (Box3DSharedState::glueCompounds) off, dissolves every compound.
// `solver` is for Performance Monitor events.
void syncCompounds( Box3DSharedState& st, const SIM_Solver* solver );

// With the solver's Write Compound IDs on, queues each compound piece's
// `compound_id` (the lowest point id in its compound; -1 once it is out of one)
// as a point write, for the write-back.
void queueCompoundIds( Box3DSharedState& st );

// After startSourceVelocities has put animated pieces back a step: moves the kinematic held compounds back with their
// holders and aims them again, so they move with them in the first step.
void restartHeldCompounds( Box3DSharedState& st );

// After the step, before the write-back: every moved compound adds a move
// event for each of its pieces (pose = the compound's pose * the piece's
// offset), with the piece's velocity kept on its mirror entry (glueLin /
// glueAng). The parked bodies are not set to where the pieces are: they are
// lazy (Box3DWorld::setLazyPose) and put there when something reads one.
void expandCompoundMoves( Box3DSharedState& st );
// Reads each compound's body pose into `livePose`, where the joint write-back
// places the anchors of the bonds inside it: the parked bodies' own transforms
// are not kept current.
void refreshLivePoses( Box3DSharedState& st );

// The glue group (st.glueGroup: the pieces joined by bonds) of a compound's
// pieces, -1 if none of them is a glue node.
int compoundGlueGroup( const Box3DSharedState& st, const Box3DCompound& c );

// Whether `body` is a glue node of glue group `group` or the body of a compound
// of it (st.compoundGroup, made by estimateGlueBreaks and collectGlueHits).
bool glueSameGroup( const Box3DSharedState& st, b3dop::BodyHandle body, int group );

// Whether a glued body's contact with `other` is no hit: `other` is of the glue
// group `group` (glueSameGroup), or a kinematic body that is moving (squared
// speed over kMovingKinematicSpeed2). RBD Bullet Solver's Glue counts nothing
// of a moving kinematic body's push (a piece moved by a SOP Solver), however
// fast, where a dynamic body's hit counts: a lone glued pair holds at the same
// Strength at 3 and at 6 m/s (`glue_compound_kinematic`, `glue_kinematic_hit`).
// A kinematic body at rest is a ground: the Solver SOP's collision pieces are
// kinematic, and a pair landing on them breaks
// (`solver_sop_break_impact_bullet`).
inline constexpr float kMovingKinematicSpeed2 = 1e-4f;
bool glueIgnoresContact( const Box3DSharedState& st, b3dop::BodyHandle other, int group );

// Makes st.glueSlots, st.looseGlueNodes and each member's glueNode again if
// the compounds (compoundsVersion) or the glue graph (glueNodesVersion) changed
// since they were made.
void refreshGlueSlots( Box3DSharedState& st );

// A body's glue node (index into st.glueNodes), -1 if none. Reads st.glueSlots,
// which must be current (refreshGlueSlots).
int glueNodeIndex( const Box3DSharedState& st, b3dop::BodyHandle h );

// A parked piece's compound and its index in the compound's members, null (and
// `member` -1) for any other body. Reads st.glueSlots, as glueNodeIndex.
Box3DCompound* compoundOfPiece( const Box3DSharedState& st, b3dop::BodyHandle h, int& member );

// After each Box3D step: the glue's hits on a compound's pieces, added to
// their glue nodes' `hits`: a piece takes the impulse of the contacts on its
// shapes. Nothing if a dynamic compound sleeps, so that one costs one check. A
// held compound (a static one is never awake) is read while anything is awake,
// leaving out sleeping bodies. `group`: its glue group (compoundGlueGroup),
// whose contacts are weight, not hits.
void addCompoundGlueHits( Box3DSharedState& st, Box3DCompound& c, int group );

// What a force evaluation reads of a piece of a compound (awake, mass, its
// centre, its velocity from the compound). False if the entry is not one.
bool compoundPieceState( Box3DSharedState& st, const Box3DBodyMirror& piece, b3dop::BodyState& out );

// Whether a piece's compound is awake (a parked piece's own body never is).
bool compoundPieceAwake( Box3DSharedState& st, const Box3DBodyMirror& piece );

// A piece's force and torque as the force and torque on its compound (about
// its centre of mass). `target` becomes the compound's body. False if the
// entry is not a piece of a compound (nothing changed).
bool compoundPieceForce( Box3DSharedState& st, const Box3DBodyMirror& piece, float force[3], float torque[3],
						 b3dop::BodyHandle& target );
