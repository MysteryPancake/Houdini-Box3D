// Box3DSolverInternal.h
//
// What most of the Box3D Solver's parts share (not a public interface: only the
// solver's own files include it): Escape checks, the parallel loops and the
// point attributes the solver reads. What one part declares for the others is in
// that part's header (Box3DShapeBuild.cpp: Box3DShapeBuild.h), all in
// namespace box3dsolver. SIM_SolverBox3D.cpp holds the node and the solve loop.
#pragma once

#include "core/Box3DDebug.h"
#include "core/Box3DShapes.h"
#include "dop/SIM_Box3DData.h"
#include "dop/SIM_Box3DWorld.h"
#include "solver/Box3DAttribNames.h"
#include "solver/Box3DHoudiniUtil.h"

#include <GA/GA_AIFSharedStringTuple.h>
#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GA/GA_Primitive.h>
#include <GU/GU_Detail.h>
#include <GU/GU_DetailHandle.h>
#include <GU/GU_PackedFragment.h>
#include <GU/GU_PackedImpl.h>
#include <GU/GU_PrimPacked.h>
#include <SIM/SIM_ColliderLabel.h>
#include <SIM/SIM_Data.h>
#include <SIM/SIM_DataFilter.h>
#include <SIM/SIM_Engine.h>
#include <SIM/SIM_Error.h>
#include <SIM/SIM_Force.h>
#include <SIM/SIM_Geometry.h>
#include <SIM/SIM_GeometryCopy.h>
#include <SIM/SIM_Impacts.h>
#include <SIM/SIM_Motion.h>
#include <SIM/SIM_Names.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <SIM/SIM_Position.h>
#include <SIM/SIM_PositionSimple.h>
#include <SIM/SIM_Solver.h>
#include <SIM/SIM_Time.h>
#include <SIM/SIM_Utils.h>
#include <UT/UT_Interrupt.h>
#include <UT/UT_Matrix3.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_ParallelUtil.h>
#include <UT/UT_PerfMonAutoEvent.h>
#include <UT/UT_Quaternion.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_XformOrder.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// File scope (not the anonymous namespace): the header forward-declares it.
// Escape during one solve. Like SideFX's own SIM code
// (SIM_VolumetricConnectedComponentBuilder), no operation of our own:
// opInterrupt() under the one Houdini already runs while stepping, so its
// "Stepping simulation" message and progress bar stay as they are (no percent
// passed). Checked only from serial code, between whole points (never inside a
// Box3D call).
struct StepProgress
{
	UT_Interrupt* boss = nullptr;
	const SIM_Solver* solver = nullptr; // for Performance Monitor events
	bool cancelled = false;				// latched: once true, every check says so

	bool check()
	{
		if ( !cancelled && boss )
			cancelled = boss->opInterrupt() != 0;
		return cancelled;
	}
};

namespace box3dsolver
{

// Below these counts a pass runs serially (untuned starting points).
inline constexpr size_t kMinParallelPoints = 512;	  // default
inline constexpr size_t kMinParallelReadPlain = 1024; // sync read, no primitives in the geometry
inline constexpr size_t kMinParallelReadPacked = 512; // sync read, geometry has primitives
inline constexpr size_t kMinParallelWrite = 256;	  // write-back
// Bodies of one object before its Force DOPs are evaluated in parallel.
inline constexpr size_t kMinParallelForces = 256;
// Agents posed (Box3DAgent.cpp) and Cone Twist motors driven (driveJointMotors) on the pool.
inline constexpr size_t kMinParallelAgents = 32;
inline constexpr size_t kMinParallelMotors = 256;

// The thresholds in use. In BOX3DDOP_DEBUG builds an environment variable
// overrides each one (a decimal count, read once per process), so a benchmark
// can sweep them without rebuilding:
//   BOX3DDOP_MIN_PARALLEL_POINTS / _READ_PLAIN / _READ_PACKED / _WRITE /
//   _FORCES / _AGENTS / _MOTORS
// Release builds always use the constants above.
inline size_t tunedMinParallel( [[maybe_unused]] const char* envName, size_t fallback )
{
#ifdef BOX3DDOP_DEBUG
	if ( const char* v = std::getenv( envName ) )
	{
		char* end = nullptr;
		const unsigned long long n = std::strtoull( v, &end, 10 );
		if ( end != v )
			return static_cast<size_t>( n );
	}
#endif
	return fallback;
}
inline size_t minParallelPoints()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_POINTS", kMinParallelPoints );
	return v;
}
inline size_t minParallelReadPlain()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_READ_PLAIN", kMinParallelReadPlain );
	return v;
}
inline size_t minParallelReadPacked()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_READ_PACKED", kMinParallelReadPacked );
	return v;
}
inline size_t minParallelWrite()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_WRITE", kMinParallelWrite );
	return v;
}

inline size_t minParallelForces()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_FORCES", kMinParallelForces );
	return v;
}

inline size_t minParallelAgents()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_AGENTS", kMinParallelAgents );
	return v;
}

inline size_t minParallelMotors()
{
	static const size_t v = tunedMinParallel( "BOX3DDOP_MIN_PARALLEL_MOTORS", kMinParallelMotors );
	return v;
}

// f(i) for i in [0, n), on Houdini's TBB pool when n is large. f may only read
// shared data and write element i of its own output.
template <class F>
void parallelForEach( size_t n, const F& f, size_t minParallel = minParallelPoints(), size_t grain = 1 )
{
	box3dParallelFor( n, f, minParallel, grain );
}

// Point attributes the solver reads (Houdini RBD names). All optional: invalid
// = default.
struct PointAttrs
{
	// One GA_ROHandle per entry of Box3DAttribNames.h (id, active, v, w, orient,
	// then the props and shape attributes); see that file for what each means.
	// Invalid = default.
#define BOX3D_ATTR_MEMBER( member, name, Tag ) GA_ROHandle##Tag member;
	BOX3D_SYNC_ATTRS( BOX3D_ATTR_MEMBER )
	BOX3D_PROP_ATTRS( BOX3D_ATTR_MEMBER )
	BOX3D_SHAPE_ATTRS( BOX3D_ATTR_MEMBER )
#undef BOX3D_ATTR_MEMBER

	// The constructor binds what the skip check and write-back need;
	// bindBuildAttrs() the rest, once an object is actually scanned.
	explicit PointAttrs( const GU_Detail* gdp )
	{
#define BOX3D_ATTR_BIND( member, name, Tag ) member = GA_ROHandle##Tag( gdp, GA_ATTRIB_POINT, name );
		BOX3D_SYNC_ATTRS( BOX3D_ATTR_BIND )
	}

	void bindBuildAttrs( const GU_Detail* gdp )
	{
		BOX3D_PROP_ATTRS( BOX3D_ATTR_BIND )
		BOX3D_SHAPE_ATTRS( BOX3D_ATTR_BIND )
	}
#undef BOX3D_ATTR_BIND
};

// Elements per task for the loops whose work per element is a few memory
// reads and writes.
inline constexpr size_t kCheapGrain = 256;

} // namespace box3dsolver
