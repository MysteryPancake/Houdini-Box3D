// Box3DWholeObject.h
//
// One body per DOP object (RBD Object etc.): sync and write-back
// (Box3DWholeObject.cpp).
#pragma once

#include <cstdint>

class GU_Detail;
class SIM_Geometry;
class SIM_Object;
class SIM_PositionSimple;
struct Box3DBodyMirror;
struct Box3DBodyPose;
struct Box3DSharedState;

namespace box3dsolver
{

struct SyncCounts;

// The point id of a whole object's single body in the mirror key.
inline constexpr int64_t kWholeObjectId = -1;

bool isWholeObject( const SIM_Object& obj );
// The body's pose from the object's Position data (pivot in object space, pose
// at the pivot). False if the object has none. `forcePivot` (object space)
// replaces the data's pivot.
bool readWholePose( const SIM_Object& obj, double pivot[3], Box3DBodyPose& out, const double* forcePivot = nullptr );
void syncWholeObject( Box3DSharedState& st, const SIM_Object& obj, const SIM_Geometry& geo, const GU_Detail* gdp,
					  SyncCounts& c );
// The write-back in three parts, serial: wholeObjectPosition (null: the
// Position data cannot be written), setWholeObjectPivot, setWholeObjectPose.
SIM_PositionSimple* wholeObjectPosition( SIM_Object& obj );
void setWholeObjectPivot( SIM_PositionSimple* ps, const Box3DBodyMirror& e );
void setWholeObjectPose( SIM_PositionSimple* ps, Box3DBodyMirror& e, const double pos[3], const float rot[4],
						 const float lin[3], const float ang[3] );

// The centroid of the convex hull of the geometry's points through `m`, packed
// primitives unpacked as buildWholeObjectShapes takes them; the bounding box
// centre when no hull can be made.
void geometryCentreOfMass( const GU_Detail* gdp, const double m[16], double centre[3] );

} // namespace box3dsolver
