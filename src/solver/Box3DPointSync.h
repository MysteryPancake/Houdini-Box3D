// Box3DPointSync.h
//
// One body per point: reading points and syncObject() (Box3DPointSync.cpp).
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DState.h"

#include <GA/GA_Types.h>

class GU_Detail;
class SIM_Object;
struct StepProgress;

namespace box3dsolver
{

struct PackedInfo;
struct PointAttrs;

bool readPointState( const GU_Detail* gdp, const PointAttrs& a, GA_Offset off, const PackedInfo& pk, Box3DBodyPose& out,
					 bool* badVelocity = nullptr, Box3DRestCache* cache = nullptr );
bool poseDiffers( const Box3DBodyPose& a, const Box3DBodyPose& b );
Box3DSyncFingerprint makeFingerprint( const GU_Detail* gdp, const PointAttrs& a, int nodeType,
									  const b3dop::BodyProps& nodeProps, bool addImpact );

// What a sync did, for the debug log and for what has to follow it. Its warnings go to Box3DSharedState::diagnostics.
struct SyncCounts
{
	int added = 0, edited = 0, retyped = 0;
	int rebuilt = 0; // shapes replaced
	int dead = 0;	 // `dead` points
	int updated = 0; // settings changed
	int skipped = 0; // objects not scanned
};

void syncObject( Box3DSharedState& st, const SIM_Object& obj, SyncCounts& c, StepProgress& progress );

// pscale / scale (a packed point's size is its transform; these only size its
// fallback box).
void readPscaleScale( const PointAttrs& a, GA_Offset off, float& ps, float sc[3] );

// The scale convex / concave shapes depend on: packed row lengths, else pscale
// * scale.
bool sizeKey( bool packed, const double m3[9], float ps, const float sc[3], double out[3] );

} // namespace box3dsolver
