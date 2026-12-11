// Box3DPins.h
//
// Pins (Box3DPins.cpp).
#pragma once

class GU_Detail;
class SIM_ObjectArray;
struct Box3DObjectSync;
struct Box3DSharedState;

namespace box3dsolver
{

// Pins (Box3DPins.cpp), as RBD Bullet Solver's pin solver: a piece whose point `__pin` is 1 (Glue), 2 (Hard) or 3
// (Soft) gets a constraint line from the world in the `pinconstraints` group, and while it holds its velocity is
// zeroed; at 0 the line goes into `broken` and leaves the group. readPinsOf reads the attribute (when its data id
// changed), refreshPins sets `pins.any`, updatePins, after the step, adds and releases the lines and zeroes the held
// pieces' velocities.
inline constexpr const char* kPinAttribName = "__pin";
inline constexpr const char* kPinGroup = "pinconstraints";
void readPinsOf( Box3DObjectSync& os, const GU_Detail* gdp );
void refreshPins( Box3DSharedState& st );
void updatePins( Box3DSharedState& st, SIM_ObjectArray& objects );

} // namespace box3dsolver
