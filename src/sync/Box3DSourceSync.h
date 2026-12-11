// Box3DSourceSync.h
//
// Animated bodies follow their source SOP (Box3DSourceSync.cpp), and the point
// attributes that keep what a world made anew cannot work out again.
#pragma once

class GU_Detail;
class SIM_Object;
class SIM_ObjectArray;
class SIM_Solver;
struct Box3DSharedState;

namespace box3dsolver
{

// The point attribute that says a piece was `animated`, so that a world made anew still knows that a static
// piece's `v` / `w` were the animation's. kAnimatedFromStart: `animated` ever since its object's first step, so when
// it is made active it takes its input's `v` / `w` (Box3DSourceSync.cpp).
inline constexpr const char* kWasAnimatedName = "box3d_wasanimated";
inline constexpr int kAnimatedFromStart = 2;
// The point attribute that keeps a Box3DBodyMirror::anchorScale a world made anew cannot work out again: a kinematic
// piece's (one that follows its input takes the input's size), or a scaled one's whose rest was replaced. All zero:
// none kept.
inline constexpr const char* kAnchorScaleName = "box3d_anchorscale";
// The point attribute followSourceSops keeps on the pieces that follow or are `deforming`, so that a world made anew
// still knows it. kSourceFollowed: P and `orient` hold the source's motion since rest (the piece followed it), none of
// which is the piece's own once it deforms without following. kSourceDeformMoved: its source has moved it while
// `deforming`, so inactive it is kinematic and carries what rests on it, as in Bullet. kSourceReleased: it stopped
// following without deforming, so where it is by now is its own: deforming later, it stays there.
inline constexpr const char* kSourceStateName = "box3d_sourcestate";
inline constexpr int kSourceFollowed = 1;
inline constexpr int kSourceDeformMoved = 2;
inline constexpr int kSourceReleased = 3;
// Point attributes of a `deforming` piece for the Solver SOP's outputs. kSourceRefusedName: 1 while its source's
// change is not taken (a shared name, another primitive type), so they draw its Start Frame geometry.
// kStartRestName: its `restxform` before the first change taken, translated to its `pivot` then, which places that
// geometry. All zero: none taken.
inline constexpr const char* kSourceRefusedName = "box3d_sourcerefused";
inline constexpr const char* kStartRestName = "box3d_startrest";

// Re-records the key of the object's followers (followSourceSops) over `gdp`, whose ids our writes renewed.
void recordFollowersKeyAfterWrites( Box3DSharedState& st, const SIM_Object& obj, const GU_Detail* gdp );
// Our write changed what the followers were read from (a new `restxform`): they are found again next step.
void forgetFollowers( Box3DSharedState& st, int objectId );

// Before the sync: each kinematic piece (an inactive point with `animated`, or
// every point of a Kinematic Box3D Data) of an object with SourceObject data gets the
// P and `orient` its piece has in that SOP at the end of the step (`now`,
// simulation time), written as an edit would be, when that pose differs from
// the one last read (the first read compares with the SOP a step `dt` earlier).
// Pieces are matched by `name`. `solver` is for Performance Monitor events.
void followSourceSops( Box3DSharedState& st, SIM_ObjectArray& objects, double now, double dt,
					   const SIM_Solver* solver );
// In the sync, before the joints: in a world rebuilt mid-simulation, the bodies startSourceVelocities moves are put
// back already, so a joint is made where its anchors were written.
void placeSourceStarts( Box3DSharedState& st );
// After the sync: an `animated` body, or a `deforming` one its source moved (kSourceDeformMoved), whose piece was read
// for the first time while moving is put where the piece was a step earlier and given its pose as the target, so the
// first step has the animation's velocity.
void startSourceVelocities( Box3DSharedState& st );

} // namespace box3dsolver
