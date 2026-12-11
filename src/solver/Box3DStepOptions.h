// Box3DStepOptions.h
//
// What a step is run with: the solver node's parameters and the step's times. The solver fills one
// (SIM_SolverBox3D::currentStepOptions) before the step's first stage, and the stages only read it.
#pragma once

#include <string>

// When this step's Break Thresholds are tested (Box3DJointThresholds.cpp): the global time and frame at the end of
// the step, the step and half of it in frames (At Frame's window, as Bullet's 0.5 / Global Substeps).
struct Box3DBreakClock
{
	double time = 0.0, frame = 0.0, stepFrames = 0.0, window = 0.0;
};

struct Box3DStepOptions
{
	float stepDt = 0.0f; // this step's Box3D time step (DOP step * Time Scale)
	// Enable Aging: the time step added to each constraint's `age` this step (the
	// DOP step, not Time Scale-adjusted), 0 when aging is off.
	float constraintAgeDt = 0.0f;
	// Break Thresholds: when this step ends. Each network's entries are in Box3DJointNetwork::breaks.
	Box3DBreakClock breakClock;
	// The solver's Ambient Wind, added to every point's `wind` (Box3DForces.cpp).
	float ambientWind[3] = { 0.0f, 0.0f, 0.0f };
	// The solver's World Scale (finite and above 0): the simulation runs at this times the size the point forces, drag
	// and speed limits are written in, so those are read through it (Box3DMotion.cpp, Box3DForces.cpp).
	float worldScale = 1.0f;
	// solver Reap Dead Points: `dead` points are deleted (else kept, out of the
	// simulation)
	bool reapDead = true;
	// solver Reap At Frame End: points that die during the step (aging) are
	// deleted at its end; else kept this frame and deleted by the next step
	bool reapAtFrameEnd = true;
	// solver Bounding Box Inertia (BodyProps::shapeBoundsInertia)
	bool shapeBoundsInertia = false;
	// Glued groups as compound bodies (syncCompounds), and writing `compound_id` onto the points of glued pieces.
	bool glueCompounds = false;
	bool compoundIds = false;
	// Sticky collisions (Box3DSticky.cpp): the solver's External Constraint Network and Use Internal Constraint
	// Networks.
	std::string stickyNetwork;
	bool stickyInternal = true;
};
