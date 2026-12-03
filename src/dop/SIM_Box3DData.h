// SIM_Box3DData.h
//
// Box3D Data: per-object defaults (like Bullet Data). Point attributes of the
// same names override them; Add Impact Data has no attribute.
#pragma once

#include "core/Box3DWorld.h"

#include <SIM/SIM_Data.h>
#include <SIM/SIM_DataUtils.h>
#include <SIM/SIM_OptionsUser.h>

// Where Box3D Data is attached on a DOP object: under its Geometry, as Bullet
// Data is (Geometry/BulletData).
inline constexpr const char* kBox3DDataName = "Geometry/Box3DData";

// The name the Box3D World is attached under on the solver's carrier object.
inline constexpr const char* kBox3DWorldDataName = "Box3DWorld";

class SIM_Box3DData : public SIM_Data, public SIM_OptionsUser
{
public:
	GETSET_DATA_FUNCS_I( "bodytype", BodyType ); // 0 static, 1 kinematic, 2 dynamic
	GETSET_DATA_FUNCS_F( "mass", Mass );
	GETSET_DATA_FUNCS_B( "computemass",
						 ComputeMass ); // mass = density * shape volume
	GETSET_DATA_FUNCS_B( "computecom",
						 ComputeCom ); // centre of mass from the shapes
	GETSET_DATA_FUNCS_F( "density", Density );
	GETSET_DATA_FUNCS_F( "inertialtensorstiffness", InertiaStiffness );
	GETSET_DATA_FUNCS_F( "friction", Friction );
	GETSET_DATA_FUNCS_F( "bounce", Bounce );					   // Box3D restitution
	GETSET_DATA_FUNCS_F( "rollingresistance", RollingResistance ); // 0 .. 1
	GETSET_DATA_FUNCS_V3( "tangentvelocity",
						  TangentVelocity ); // conveyor belt speed, local to the body
	GETSET_DATA_FUNCS_F( "lineardamping", LinearDamping );
	GETSET_DATA_FUNCS_F( "angulardamping", AngularDamping );
	GETSET_DATA_FUNCS_F( "gravityscale", GravityScale );
	GETSET_DATA_FUNCS_B( "enablesleep", EnableSleep );
	GETSET_DATA_FUNCS_B( "startasleep",
						 StartAsleep );				 // point attribute: awake (0 = asleep)
	GETSET_DATA_FUNCS_B( "fastobject", FastObject ); // Box3D "bullet"
	GETSET_DATA_FUNCS_B( "contactrecycling",
						 // contacts may be recycled (solver's Contact Recycle
						 // Distance)
						 ContactRecycling );
	GETSET_DATA_FUNCS_F( "sleepthreshold", SleepThreshold );
	// Box3D's wind: defaults for the airdensity, windlift and windmaxspeed
	// point attributes (Box3DMotion.cpp).
	GETSET_DATA_FUNCS_F( "airdensity", AirDensity );
	GETSET_DATA_FUNCS_F( "windlift", WindLift );
	GETSET_DATA_FUNCS_F( "windmaxspeed", WindMaxSpeed );
	GETSET_DATA_FUNCS_F( "ccdthreshold", CcdThreshold );
	GETSET_DATA_FUNCS_B( "addimpact", AddImpact );	   // Impacts data
	GETSET_DATA_FUNCS_B( "touchevents", TouchEvents ); // touch point attributes
	GETSET_DATA_FUNCS_I( "defaultshape",
						 // 0 box, 1 sphere, 2 convexhull, 3 concave, 4 capsule,
						 // 5 none, 6 plane, 7 cylinder, 8 compound
						 DefaultShape );
	GETSET_DATA_FUNCS_B( "hullperconnected", HullPerConnected ); // point attribute: bullet_groupconnected
	GETSET_DATA_FUNCS_B( "autofit", AutoFit );					 // point attribute: bullet_autofit
	// The hand-set shape, with Auto Fit off: the bullet_prim* / radius / length
	// point attributes. primR is Euler degrees.
	GETSET_DATA_FUNCS_V3( "bullet_primS", PrimSize );
	GETSET_DATA_FUNCS_F( "bullet_radius", PrimRadius );
	GETSET_DATA_FUNCS_F( "bullet_length", PrimLength );
	GETSET_DATA_FUNCS_V3( "bullet_primT", PrimOffset );
	GETSET_DATA_FUNCS_V3( "bullet_primR", PrimRotation );

	b3dop::BodySettings toBodySettings() const;

protected:
	explicit SIM_Box3DData( const SIM_DataFactory* factory );
	~SIM_Box3DData() override;

private:
	static const SIM_DopDescription* getDescription();

	DECLARE_STANDARD_GETCASTTOTYPE();
	DECLARE_DATAFACTORY( SIM_Box3DData, SIM_Data, "Box3D Data", getDescription() );
};
