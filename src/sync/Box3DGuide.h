// Box3DGuide.h
//
// The guide geometry and Export Collision Shapes (Box3DGuide.cpp).
#pragma once

#include <UT/UT_VectorTypes.h>

class GU_Detail;
class SIM_Object;
class SIM_ObjectArray;
struct Box3DSharedState;

namespace box3dsolver
{

// The Box3D Solver's guide for one object: each of its bodies' collision shapes
// (as Box3D holds them) as wireframe polylines at the pose the object's
// geometry shows on this frame, coloured `color` (dimmed for sleeping and
// static bodies). Nothing if no Box3D world has the object's bodies.
void buildCollisionGuide( const SIM_Object& obj, GU_Detail& out, const UT_Vector3& color );

// The guide's contact points: the object's kContactsDataName points (Export
// Contact Points) drawn into `out`: a point at each, red where it pushed and
// yellow where it is speculative, and a line against its normal, `length` long
// or with `byImpulse` its impulse times `impulseScale` (none for a point with no
// impulse). Added to what `out` holds; nothing if the object has no such data.
struct ContactGuideOptions
{
	float length = 0.1f;
	bool byImpulse = false;
	float impulseScale = 1.0f;
};
void buildContactGuide( const SIM_Object& obj, GU_Detail& out, const ContactGuideOptions& options );

// Export Collision Shapes: the same shapes as world-space polylines (Cd = the
// dimming, white when awake) in each object's kShapesDataName geometry,
// rewritten every step. The solver's lock is held by the caller; poses are the
// written-back ones, so call it after the step's point writes.
inline constexpr const char* kShapesDataName = "Box3DShapes";
void exportCollisionShapes( Box3DSharedState& st, SIM_ObjectArray& objects );

} // namespace box3dsolver
