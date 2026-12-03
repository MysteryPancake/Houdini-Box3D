// Box3DBreakRules.h
//
// The Box3D Solver SOP's Break Thresholds entries as the solver tests them
// (sync/Box3DJointThresholds.cpp), as RBD Bullet Solver's break wrangle: a
// constraint the entry names breaks when one of its readings (angle,
// distance, impact, torque) passes the entry's threshold, or at the entry's
// At Frame.
#pragma once

#include "core/Box3DShapes.h"

#include <cstdint>
#include <string>

namespace b3dop
{

// The readings a threshold compares, in the order Bullet checks them (the
// primitive attributes of the same names).
enum class BreakReading
{
	Angle,
	Distance,
	Impact,
	Torque,
};
inline constexpr int kBreakReadings = 4;
inline constexpr const char* kBreakReadingNames[kBreakReadings] = { "angle", "distance", "impact", "torque" };

// One reading's threshold: the value (World Scale already applied), its
// variance (below 0: none), the primitive attribute it is multiplied by
// (empty: none), and whether that attribute is read from the live input
// (Update from Input).
struct BreakThreshold
{
	bool use = false;
	float value = 0.0f;
	float variance = -1.0f;
	std::string attrib;
	bool update = false;
};

// One entry. `names`: the constraint_name patterns it takes, separated by
// spaces. Frames are absolute (Relative to Start Frame already applied).
struct BreakRule
{
	std::string names;
	bool switchToNext = false;
	bool useAtFrame = false, useFromFrame = false;
	double atFrame = 0.0, fromFrame = 0.0;
	BreakThreshold thresholds[kBreakReadings];

	// At Frame comes up: `frame` within `window` of it (half a time step, as
	// Bullet's 0.5 / Global Substeps).
	bool atFrameHits( double frame, double window ) const
	{
		return useAtFrame && frame > atFrame - window && frame < atFrame + window;
	}
	// From Frame not reached yet: the thresholds do not apply (At Frame does).
	bool fromFrameWaits( double frame ) const
	{
		return useFromFrame && fromFrame > frame;
	}
	// From Frame reached in the step that ends at `frame`, `stepFrames` long.
	bool fromFrameReached( double frame, double stepFrames ) const
	{
		return useFromFrame && fromFrame > frame - stepFrames && fromFrame <= frame;
	}
	bool anyUpdate() const
	{
		for ( const BreakThreshold& t : thresholds )
			if ( t.use && t.update && !t.attrib.empty() )
				return true;
		return false;
	}
};

// Variance's factor for a constraint: the same for the same id, spread evenly
// over [1 - variance, 1 + variance], as Bullet's fit01(rand(id), 1 - var,
// 1 + var) (another random sequence).
inline float breakVarianceFactor( int64_t id, float variance )
{
	const uint64_t h = mixHash( kHashSeed, static_cast<uint64_t>( id ) );
	const double u = static_cast<double>( h >> 40 ) / static_cast<double>( 1ull << 24 ); // [0, 1)
	return static_cast<float>( 1.0 - variance + 2.0 * variance * u );
}

} // namespace b3dop
