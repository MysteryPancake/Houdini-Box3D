// Box3DBreakRules.h
//
// The Box3D Solver SOP's Break Thresholds entries as the solver tests them
// (solver/joints/Box3DJointThresholds.cpp), as RBD Bullet Solver's break wrangle: a
// constraint the entry names (and its Group holds) breaks when one of its
// readings (angle, distance, force, impact, torque) passes the entry's
// threshold, or at the entry's At Frame.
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
	Force,
	Impact,
	Torque,
};
inline constexpr int kBreakReadings = 5;
inline constexpr const char* kBreakReadingNames[kBreakReadings] = { "angle", "distance", "force", "impact", "torque" };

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
// spaces. `group`: a primitive group expression the constraint must also be in
// (empty: any), worked out on the live constraints each step. Frames are
// absolute (Relative to Start Frame already applied).
struct BreakRule
{
	std::string names;
	std::string group;
	bool switchToNext = false;
	bool useAtFrame = false, useFromFrame = false;
	double atFrame = 0.0, fromFrame = 0.0;
	BreakThreshold thresholds[kBreakReadings];

	// Whether the Group limits the entry (empty and "*" take every constraint).
	bool usesGroup() const
	{
		const char* const blanks = " \t";
		const size_t first = group.find_first_not_of( blanks );
		if ( first == std::string::npos )
			return false;
		const size_t last = group.find_last_not_of( blanks );
		return !( first == last && group[first] == '*' );
	}

	// Whether the Group reads attributes (an `@` expression), so it can hold different constraints from one step
	// to the next; a name or range cannot.
	bool groupIsDynamic() const
	{
		return usesGroup() && group.find( '@' ) != std::string::npos;
	}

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
