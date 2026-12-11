// Box3DPointBody.h
//
// Body settings, mass, type, making a body (Box3DPointBody.cpp).
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DState.h"

#include <GA/GA_Types.h>

namespace box3dsolver
{

struct BuiltShapes;
struct PointAttrs;

b3dop::BodyProps readDynamicProps( const b3dop::BodySettings& node, const PointAttrs& a, GA_Offset off );
float boxDensity( const b3dop::BodyProps& p, float volume );
float effectiveMass( const b3dop::BodyProps& p, float volume );
b3dop::BodySettings::Type wantedType( const b3dop::BodySettings& node, bool active, bool animated, bool shapeless );
// `restRot`: the rotation of the body's rest frame (Box3DBodyMirror::restRot),
// for the bounding box inertia.
void applyBodyMass( b3dop::Box3DWorld& world, b3dop::BodyHandle h, const b3dop::BodyProps& p, float volume,
					const float* restRot = nullptr, bool setShapeDensity = true );
// Sets the body's type to `want` if it differs (a dynamic body gets its mass
// back: a type change recomputes it from the shapes). True if it changed.
bool retypeBody( b3dop::Box3DWorld& world, Box3DBodyMirror& entry, b3dop::BodySettings::Type want );
bool startAwakeFor( const b3dop::BodySettings& node, const PointAttrs& a, GA_Offset off );

int addShapes( b3dop::Box3DWorld& world, b3dop::BodyHandle h, const b3dop::BodySettings& b, const BuiltShapes& shapes );
bool pieceRepeatsBody( const BuiltShapes& shapes, const b3dop::BodyProps& p );
bool addAllShapes( b3dop::Box3DWorld& world, b3dop::BodyHandle h, const b3dop::BodySettings& b,
				   const BuiltShapes& shapes );
b3dop::BodyHandle createBodyWithShapes( b3dop::Box3DWorld& world, const b3dop::BodySettings& b,
										const Box3DBodyPose& pose, const BuiltShapes& shapes, bool shapeless,
										const b3dop::BodyProps& p, bool giveVelocity, Box3DBodyMirror& entry );
// A baked compound's surface is built in: true when `p` differs from `o` in a field it holds.
bool compoundSurfaceChanged( const b3dop::BodyProps& p, const b3dop::BodyProps& o );
unsigned applyPropChanges( b3dop::Box3DWorld& world, Box3DBodyMirror& e, const b3dop::BodyProps& p,
						   bool shapesRebuilt );

enum : unsigned
{
	kPropsChanged = 1,
	kMassChanged = 2
};

} // namespace box3dsolver
