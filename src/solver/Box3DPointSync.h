// Box3DPointSync.h
//
// One body per point: reading points and syncObject() (Box3DPointSync.cpp).
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DState.h"

#include <GA/GA_Types.h>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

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

struct SyncCounts
{
	int added = 0, edited = 0, retyped = 0, failed = 0, duplicates = 0, badP = 0;
	int rebuilt = 0;									  // shapes replaced
	int dead = 0;										  // `dead` points
	int badVelocity = 0;								  // non-finite v or w, read as zero
	int updated = 0;									  // settings changed
	int skipped = 0;									  // objects not scanned
	std::unordered_map<std::string, int> fallbacks;		  // note -> count
	int failedObjects = 0;								  // whole objects (syncWholeObject) that got no body
	std::unordered_map<std::string, int> objectFallbacks; // whole objects: note -> count
	// Box3D Data values overridden by point attributes (RBD Packed Object writes
	// several from its own parameters): attribute -> objects, sorted for the
	// message. Each object counts once (noteOverriddenData).
	std::map<std::string, int> overriddenData;
	int overriddenObjects = 0;
	// Points on primitives that are not packed, in objects that also have
	// packed points: not simulated (warning).
	int unpackedPrimPoints = 0;
	// Crowd agent ragdolls (Box3DAgent.cpp): bodies made, agents with a rig
	// transform whose shape failed, agents whose layer has no shape at all.
	int agentBodies = 0, agentFailed = 0, agentNoShapes = 0;
	// Objects with unpacked primitives and nothing packed: not simulated at all
	// (warning, as RBD Bullet Solver's "Geometry does not contain any primitive
	// types supported").
	std::vector<std::string> unsupportedObjects;
};

void syncObject( Box3DSharedState& st, const SIM_Object& obj, SyncCounts& c, StepProgress& progress );

// pscale / scale (a packed point's size is its transform; these only size its
// fallback box).
void readPscaleScale( const PointAttrs& a, GA_Offset off, float& ps, float sc[3] );

// The scale convex / concave shapes depend on: packed row lengths, else pscale
// * scale.
bool sizeKey( bool packed, const double m3[9], float ps, const float sc[3], double out[3] );

} // namespace box3dsolver
