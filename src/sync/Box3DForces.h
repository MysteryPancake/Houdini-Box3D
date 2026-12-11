// Box3DForces.h
//
// Force DOPs and point force / torque (Box3DForces.cpp).
#pragma once

#include <GA/GA_Types.h>
#include <SIM/SIM_Force.h>
#include <UT/UT_Vector3.h>
#include <memory>
#include <unordered_map>
#include <vector>

class SIM_ObjectArray;
class SIM_Solver;
struct Box3DSharedState;

namespace box3dsolver
{

struct ForceStats
{
	int bodies = 0;	   // bodies that got a force or torque
	int nonFinite = 0; // bodies whose force DOPs returned NaN / inf (those are skipped)
};

// A point's non-zero `force` / `torque` (what POP Force and other POP / SOP
// nodes write).
struct PointForce
{
	GA_Offset off;
	UT_Vector3 force, torque;
};

// The point forces of one frame's Box3D steps (Substeps > 1): the first call
// reads and clears the attributes and keeps what it read; `replay` makes the
// later calls apply the kept ones again, so the frame's force acts in every
// step, not only the first.
struct PointForceCarry
{
	// A thread-safe resolver and the force's Sample Mode: a circle or sphere is
	// its point sample times the area or volume (resolvedSampling).
	struct ResolvedForce
	{
		std::unique_ptr<SIM_ForceResolver> resolver;
		SIM_Force::SIM_ForceSample sampling = SIM_Force::SIM_FORCE_SAMPLEPOINT;
	};
	// What one object's Force DOPs need that does not change within a frame: the
	// forces on it and their split into thread-safe resolvers and the rest
	// (made on first use). Taken again by the frame's first step.
	struct ObjectForces
	{
		std::vector<const SIM_Force*> forces;
		bool split = false;
		std::vector<ResolvedForce> parallel;
		std::vector<const SIM_Force*> serial;
	};
	bool replay = false;
	std::unordered_map<int, std::vector<PointForce>> byObject; // object id
	std::unordered_map<int, ObjectForces> forcesOf;			   // object id
};

// `dt`: the Box3D step the forces act over (the drag needs it). `solver` owns the
// Performance Monitor events of its parts.
ForceStats applyExternalForces( Box3DSharedState& st, SIM_ObjectArray& objects, bool wake, float dt,
								const SIM_Solver* solver, PointForceCarry* carry = nullptr );

} // namespace box3dsolver
