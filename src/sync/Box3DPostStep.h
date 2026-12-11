// Box3DPostStep.h
//
// After the step: point writes, move events, automatic ids, aging,
// deletion (Box3DPostStep.cpp).
#pragma once

#include "core/Box3DWorld.h"

#include <cstddef>
#include <unordered_map>
#include <vector>

class SIM_Object;
class SIM_ObjectArray;
struct Box3DSharedState;

namespace box3dsolver
{

// Our own write to the object's Geometry this step: its fingerprint is
// re-recorded by recordFingerprintsAfterWrites, once every lock is released.
void noteOwnWrite( Box3DSharedState& st, const SIM_Object& obj );
void recordFingerprintsAfterWrites( Box3DSharedState& st, SIM_ObjectArray& objects );

void forceScan( Box3DSharedState& st, int objectId );

// Merges one Box3D step's move events into st.moves (the frame's, by body).
void mergeMoveEvents( Box3DSharedState& st, const std::vector<b3dop::BodyMove>& events,
					  std::unordered_map<b3dop::BodyHandle, size_t>& slot );

void writePointAttrs( Box3DSharedState& st, SIM_ObjectArray& objects );
// The detail attribute (the next unused id) that marks an object's `id` as made by the solver.
inline constexpr const char* kAutoIdName = "box3d_autoid";
// Makes the `id` attribute of objects that have none, and gives new points of such an object their ids.
void writeAutoIds( Box3DSharedState& st, SIM_ObjectArray& objects );
void ageObjects( Box3DSharedState& st, SIM_ObjectArray& objects, float dt );
void deleteDeadPoints( Box3DSharedState& st, SIM_ObjectArray& objects );

} // namespace box3dsolver
