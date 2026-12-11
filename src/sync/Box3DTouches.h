// Box3DTouches.h
//
// Add Touch Data (Box3DTouches.cpp).
#pragma once

class SIM_ObjectArray;
struct Box3DSharedState;

namespace box3dsolver
{

// Add Touch Data: the point attributes written by recordTouches, and the pieces' touching state. collectTouches reads
// a Box3D step's begin / end events (appended: the frame's steps), recordTouches writes the frame's result.
inline constexpr const char* kTouchCountName = "touchcount";
inline constexpr const char* kTouchIdsName = "touchids";
inline constexpr const char* kTouchBeganName = "touchbegan";
inline constexpr const char* kTouchEndedName = "touchended";
bool wantsTouches( const Box3DSharedState& st );
void collectTouches( Box3DSharedState& st );
void recordTouches( Box3DSharedState& st, SIM_ObjectArray& objects );

} // namespace box3dsolver
