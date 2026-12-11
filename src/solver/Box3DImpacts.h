// Box3DImpacts.h
//
// Impacts data (Box3DImpacts.cpp).
#pragma once

class SIM_ObjectArray;
class SIM_Solver;
class SIM_Time;
struct Box3DSharedState;

namespace box3dsolver
{

// Some solved object has Add Impact Data on.
bool wantsImpacts( const Box3DSharedState& st );
// The contacts of the bodies in `moves` (a Box3D step's move events) as this
// frame's impact hits; `append` keeps the earlier steps' (Substeps > 1: every
// step's contacts are impacts, so the frame's impulses add up). Sets
// st.impacts.collected.
void collectImpacts( Box3DSharedState& st, bool append );

// `solver` is for Performance Monitor events.
void recordImpacts( Box3DSharedState& st, SIM_ObjectArray& objects, const SIM_Time& now, const SIM_Solver* solver );

} // namespace box3dsolver
