// SIM_SolverBox3D.h
//
// Multi-object solver: one call per step with all its objects (one Box3D
// world). It holds no simulation state; that lives in SIM_Box3DWorld, attached
// to an object.
#pragma once

#include "core/Box3DWorld.h"
#include "solver/Box3DStepOptions.h"

#include <SIM/SIM_DataUtils.h>
#include <SIM/SIM_Names.h>
#include <SIM/SIM_OptionsUser.h>
#include <SIM/SIM_Solver.h>
#include <UT/UT_Error.h>
#include <UT/UT_Vector3.h>
#include <string>
#include <vector>

class SIM_Box3DWorld;
class SIM_Guide;
class SIM_Engine;
struct Box3DSharedState;
struct StepProgress;
namespace box3dsolver
{
class Diagnostics;
struct PointForceCarry;
} // namespace box3dsolver
class SIM_Object;
class SIM_ObjectArray;

class SIM_SolverBox3D : public SIM_Solver, public SIM_OptionsUser
{
public:
	GETSET_DATA_FUNCS_V3( "gravity", Gravity );
	GETSET_DATA_FUNCS_V3( "groundsize", GroundSize ); // x, depth (y), z
	GETSET_DATA_FUNCS_B( "useforces", UseForces );	  // apply the Force DOPs attached to the objects
	GETSET_DATA_FUNCS_B( "forceswake",
						 ForcesWake ); // a force also wakes a sleeping body
	// The air's velocity for Box3D's wind, added to each point's `wind`.
	GETSET_DATA_FUNCS_V3( "ambientwind", AmbientWind );
	// The scale the simulation runs at against the units the point forces, drag and speed limits are written in.
	GETSET_DATA_FUNCS_F( "worldscale", WorldScale );
	// "solverpasses": constraint iterations per Box3D step (labelled Constraint
	// Iterations).
	GETSET_DATA_FUNCS_I( "solverpasses", SolverPasses );
	// "substeps": full Box3D steps per DOP step (labelled Substeps).
	GETSET_DATA_FUNCS_I( "substeps", Substeps );
	GETSET_DATA_FUNCS_B( "autothreads",
						 AutoThreads );		   // every core, ignoring "threads"
	GETSET_DATA_FUNCS_I( "threads", Threads ); // 1..b3dop::kMaxWorkerCount
	GETSET_DATA_FUNCS_B( "enablesleep", EnableSleep );
	GETSET_DATA_FUNCS_F( "timescale", TimeScale );
	GETSET_DATA_FUNCS_F( "contactpushspeed",
						 ContactPushSpeed ); // Box3D contact speed
	GETSET_DATA_FUNCS_F( "contactstiffness",
						 ContactStiffness ); // Box3D contact stiffness (Hz)
	GETSET_DATA_FUNCS_F( "contactdamping",
						 ContactDamping ); // Box3D contact damping ratio
	GETSET_DATA_FUNCS_F( "bouncethreshold",
						 BounceThreshold ); // Box3D restitution threshold
	GETSET_DATA_FUNCS_F( "contactrecycledistance",
						 ContactRecycleDistance ); // 0 = no contact recycling
	GETSET_DATA_FUNCS_F( "maxlinearspeed", MaxLinearSpeed );
	GETSET_DATA_FUNCS_B( "enablecontinuous", EnableContinuous );
	GETSET_DATA_FUNCS_I( "restitutioniterations", RestitutionIterations );
	GETSET_DATA_FUNCS_B( "restitutionpropagation", RestitutionPropagation );
	GETSET_DATA_FUNCS_F( "isotropicinertia", IsotropicInertia );
	GETSET_DATA_FUNCS_B( "enablewarmstarting", EnableWarmStarting );
	GETSET_DATA_FUNCS_F( "impactminspeed", ImpactMinSpeed );
	GETSET_DATA_FUNCS_I( "frictionmixing",
						 FrictionMixing ); // 0 geometric mean, 1 min, 2 max, 3
										   // average, 4 multiply (default)
	GETSET_DATA_FUNCS_I( "restitutionmixing",
						 RestitutionMixing ); // same order as friction (4 multiply is the default)
	GETSET_DATA_FUNCS_B( "boundsinertia",
						 BoundsInertia ); // hulls get a box's inertia, as Bullet
	GETSET_DATA_FUNCS_B( "enableaging",
						 EnableAging ); // age += dt; dead = 1 once age > life
	GETSET_DATA_FUNCS_B( "reapdead",
						 ReapDead ); // delete `dead` points (else keep, unsimulated)
	GETSET_DATA_FUNCS_B( "reapatframeend",
						 ReapAtFrameEnd ); // points dying this step: delete now

	GETSET_DATA_FUNCS_B( "exportshapes",
						 ExportShapes ); // every body's collision shapes as data
	GETSET_DATA_FUNCS_B( "exportcontacts",
						 ExportContacts ); // the last step's contact points as data
	// Sticky collisions (Box3DSticky.cpp): the relationship the lines go to (empty: the first found), and whether a
	// pair in one object with its own internal network uses that.
	GETSET_DATA_FUNCS_S( "stickynetwork", StickyNetwork );
	GETSET_DATA_FUNCS_B( "stickyinternal", StickyInternal );
	GETSET_DATA_FUNCS_B( "compoundids",
						 CompoundIds ); // compound_id on the glued pieces
	GETSET_DATA_FUNCS_B( "gluecompound",
						 GlueCompound ); // glued groups run as one body

	// Guide (the node's Guide Options tab). Show Guide is Houdini's own master
	// switch: no guide is built while it is off. Then every body's collision
	// shapes ...
	GET_GUIDE_FUNC_B( SIM_NAME_SHOWGUIDE, ShowGuide, false );
	GET_GUIDE_FUNC_B( "showshapes", ShowShapes, true );
	GET_GUIDE_FUNC_V3( SIM_NAME_COLOR, Color, ( 0.2, 0.8, 1.0 ) );
	// ... and the last step's contact points (needs Export Contact Points): a
	// point at each one and a line against its normal.
	GET_GUIDE_FUNC_B( "showcontacts", ShowContacts, false );
	GET_GUIDE_FUNC_F( "contactlength", ContactLength, 0.1 );
	GET_GUIDE_FUNC_B( "contactbyimpulse", ContactByImpulse, false );
	GET_GUIDE_FUNC_F( "contactimpulsescale", ContactImpulseScale, 1.0 );

protected:
	explicit SIM_SolverBox3D( const SIM_DataFactory* factory );
	~SIM_SolverBox3D() override;

	SIM_Result solveObjectsSubclass( SIM_Engine& engine, SIM_ObjectArray& objects, SIM_ObjectArray& newobjects,
									 SIM_ObjectArray& feedbacktoobjects, const SIM_Time& timestep ) override;

	int getRequestedCacheSubclass() const override;

	// One guide per object (SIM_GuidePerObject): its bodies' collision shapes
	// and contact points.
	SIM_Guide* createGuideObjectSubclass() const override;
	void buildGuideGeometrySubclass( const SIM_RootData& root, const SIM_Options& options, const GU_DetailHandle& gdh,
									 UT_DMatrix4* xform, const SIM_Time& t ) const override;

private:
	// The step itself; solveObjectsSubclass runs it inside UTisolate.
	SIM_Result solveStep( SIM_ObjectArray& allObjects, SIM_ObjectArray& newobjects, const SIM_Time& timestep,
						  SIM_Engine& engine );

	// solveStep's parts, in order. The state this step continues from: the cached
	// world's, or a fresh world's when that one is of no use. Null (with a node
	// error): Box3D could not create one.
	Box3DSharedState* continuedState( SIM_Box3DWorld& worldData, SIM_ObjectArray& objects,
									  const b3dop::WorldSettings& tuning, double now, double dt );
	// The scene as it is now into the world. False if the user cancelled (Escape).
	bool syncStep( SIM_Box3DWorld& worldData, Box3DSharedState& st, SIM_ObjectArray& objects,
				   const b3dop::WorldSettings& tuning, double now, double dt, StepProgress& progress );
	// What is driven, broken or refreshed once per frame before Box3D steps: the
	// joints, the glue, the motion limits, the sticky points and pins.
	void prepareStep( Box3DSharedState& st, SIM_ObjectArray& objects );
	// The frame's Box3D steps (Substeps).
	void runSubsteps( Box3DSharedState& st, SIM_ObjectArray& objects );
	// The forces of one Box3D step of `dt`. `carry`: across a frame's steps, else null.
	void applyForces( Box3DSharedState& st, SIM_ObjectArray& objects, float dt, box3dsolver::PointForceCarry* carry );
	void exportResults( SIM_Box3DWorld& worldData, Box3DSharedState& st, SIM_ObjectArray& objects );
	void updateConstraintStates( Box3DSharedState& st, SIM_ObjectArray& objects );
	void recordContacts( Box3DSharedState& st, SIM_ObjectArray& objects, double time );
	void updatePoints( Box3DSharedState& st, SIM_ObjectArray& objects, double dt );

	b3dop::WorldSettings currentWorldSettings() const;
	// The parameters and times a step is run with (Box3DStepOptions): `now` and `dt` are the step's.
	Box3DStepOptions currentStepOptions( SIM_Engine& engine, double now, double dt ) const;
	int currentWorkerCount() const;

	// The world data on the first object carrying it, else created on the
	// first object of the solve.
	SIM_Box3DWorld* findOrCreateWorldData( SIM_ObjectArray& objects );

	// A new world for this data (other timesteps keep the old one). False if
	// Box3D could not create one; the data then still holds its old state, which
	// must not be continued.
	bool createFreshWorld( SIM_Box3DWorld& worldData, const b3dop::WorldSettings& settings, const char* reason );
	// The node error for a world that could not be created (names the world limit
	// if hit).
	void reportWorldCreationFailure( SIM_ObjectArray& objects );

	// One body per point: adds and removes bodies and pushes the points' changes
	// into Box3D. False if the user cancelled (Escape) part way: the world is
	// then half synced.
	bool syncFromGeometry( SIM_Box3DWorld& worldData, SIM_ObjectArray& objects, StepProgress& progress );

	// P, orient, v, w (and packed transforms) of the awake dynamic bodies. A
	// rebuild only has the geometry to work from.
	void writeResultsBack( SIM_Box3DWorld& worldData, SIM_ObjectArray& objects );

	// A node message on the first object. report: one for each warning that has something to say.
	void message( SIM_ObjectArray& objects, const std::string& text, UT_ErrorSeverity severity = UT_ERROR_WARNING );
	void report( SIM_ObjectArray& objects, const box3dsolver::Diagnostics& diagnostics );

	static const SIM_DopDescription* getDescription();

	DECLARE_STANDARD_GETCASTTOTYPE();
	DECLARE_DATAFACTORY( SIM_SolverBox3D, SIM_Solver, "Box3D Solver", getDescription() );
};
