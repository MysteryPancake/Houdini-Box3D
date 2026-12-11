// Box3DContactExport.h
//
// Export Contact Points (Box3DContactExport.cpp).
#pragma once

class SIM_ObjectArray;
struct Box3DSharedState;

namespace box3dsolver
{

// Export Contact Points (Box3DContactExport.cpp): every manifold point of the
// last Box3D step, speculative ones included, as points with N (from the body
// into the other), separation, impulse, persisted, manifold, triangle,
// feature, piece, otherobjid and otherpiece in each object's kContactsDataName
// geometry, rewritten every step. A contact is written once, on the object of
// the first of its dynamic bodies visited; an object with no bodies has the
// data removed. Call it before the step's point deletions (`piece` is a point
// number). removeContactPoints takes the data off every object that has it.
inline constexpr const char* kContactsDataName = "Box3DContacts";
void exportContactPoints( Box3DSharedState& st, SIM_ObjectArray& objects );
void removeContactPoints( SIM_ObjectArray& objects );

} // namespace box3dsolver
