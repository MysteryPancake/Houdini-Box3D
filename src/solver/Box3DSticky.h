// Box3DSticky.h
//
// Sticky collisions (Box3DSticky.cpp).
#pragma once

#include <string>
#include <unordered_map>

class GU_Detail;
class SIM_ObjectArray;
class SIM_Solver;
struct Box3DBodyMirror;
struct Box3DObjectSync;
struct Box3DSharedState;

namespace box3dsolver
{

// Sticky collisions (Box3DSticky.cpp): the point attributes that ask for them, and what the solver writes on the
// constraint lines it makes. readStickyOf reads the attributes (when their data ids changed), collectSticky finds the
// contact points that carried enough impulse after a Box3D step and decides which make lines (with `weld`, a step
// before the frame's last, it welds them at once), writeSticky writes the frame's lines in a constraint network and
// clears `newstickycollisions` of the one before, and dropStickyWelds, after the next joint sync, destroys the welds
// the lines' joints replace.
inline constexpr const char* kStickyMinImpulseName = "minstickycollisionimpulse";
inline constexpr const char* kStickyMaxObjectsName = "maxstickycollisionobjects";
inline constexpr const char* kStickyMaxPointsName = "maxstickycollisionpoints";
inline constexpr const char* kStickyIgnoreName = "stickycollisionignore";
inline constexpr const char* kStickyGroup = "stickycollisions";
inline constexpr const char* kNewStickyGroup = "newstickycollisions";
inline constexpr const char* kStickyKindName = "Glue"; // the constraint_name of the lines
// Reads one object's attributes (called by refreshMotion with the geometry it has locked); refreshSticky then sets
// `anySticky`, which beginSticky reads.
void readStickyOf( Box3DObjectSync& os, const GU_Detail* gdp );
void refreshSticky( Box3DSharedState& st );
void collectSticky( Box3DSharedState& st, SIM_ObjectArray& objects, bool weld, const SIM_Solver* solver );
void dropStickyWelds( Box3DSharedState& st );
void beginSticky( Box3DSharedState& st, SIM_ObjectArray& objects );
// What a frame could not make into lines, for the node's warnings.
struct StickyStats
{
	int noName = 0;	   // a piece with no point `name`, or sharing it
	int noNetwork = 0; // no network with Glue data
};
StickyStats writeSticky( Box3DSharedState& st, SIM_ObjectArray& objects );
// A piece's `name` as a constraint line names it (sticky lines, pins): its point's, if it is the first with it, else
// null. preparePieceNames makes the object's names (Box3DObjectSync::stickyNames) again when byName changed; call it
// on the solve thread before pieceName, which only reads. objectNames: an RBD Object style body's object name.
void preparePieceNames( Box3DObjectSync* os );
const std::string* pieceName( const std::unordered_map<int, std::string>& objectNames, const Box3DBodyMirror& m );

} // namespace box3dsolver
