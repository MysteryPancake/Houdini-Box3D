// Box3DAgent.h
//
// Crowd agent ragdolls (Box3DAgent.cpp).
#pragma once

#include "core/Box3DWorld.h"

#include <GA/GA_Handle.h>
#include <GA/GA_Types.h>
#include <vector>

class GU_Detail;
class SIM_ObjectArray;
struct Box3DObjectSync;
struct Box3DPointSlot;
struct Box3DSharedState;

namespace box3dsolver
{

struct PackedInfo;
struct PointAttrs;
struct SyncCounts;

// The geometry has crowd agent primitives (Box3DAgent.cpp).
bool hasAgentPrims( const GU_Detail* gdp );

// The point's packed primitive is a crowd agent.
bool isAgentPrim( const PackedInfo& pk );
// The point's primitive is a crowd agent and the point's `active_agent` array
// has elements (the crowd solver made it a ragdoll).
bool isRagdollAgent( const PackedInfo& pk, const GA_ROHandleIA& active, GA_Offset off );
// After a scan's apply pass: the bodies of every ragdoll agent among `slots`
// (made once, then kept current: stamped, retyped by `active_agent`).
void syncAgentBodies( Box3DSharedState& st, Box3DObjectSync& os, int objectId, const GU_Detail* gdp,
					  const std::vector<Box3DPointSlot>& slots, const PointAttrs& a, const b3dop::BodySettings& node,
					  SyncCounts& c );
// After the step: the agents' per-transform arrays from their bodies
// (pivot_agent, trans_agent, orient_agent, v_agent, w_agent, mass_agent), as
// Bullet writes them.
void writeAgentArrays( Box3DSharedState& st, SIM_ObjectArray& objects );

} // namespace box3dsolver
