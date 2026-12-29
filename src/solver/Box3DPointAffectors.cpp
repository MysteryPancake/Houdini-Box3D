// Box3DPointAffectors.cpp
//
// An affector with points and no primitives (POP particles, as RBD Bullet
// Solver takes them): every point is a sphere of radius `pscale` at its
// position. A still particle is a static body (a kinematic one links every body
// it touches into one island, which keeps a pile on a floor of them awake long
// after it has settled); a particle that moves is retyped kinematic and followed
// by a target pose each step, so it pushes what it touches, and goes back to
// static once it has stayed put. Particles are told apart by `id` (else the
// point number); a body is made when a particle is first seen and destroyed when
// the particle is gone.
#include "core/Box3DDebug.h"
#include "core/Box3DMath.h"
#include "dop/SIM_Box3DWorld.h"
#include "solver/Box3DAffectors.h"
#include "solver/Box3DHoudiniUtil.h" // box3dPos

#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GU/GU_Detail.h>
#include <algorithm>
#include <cmath>

namespace
{

// Box3D has no sphere of no size; a particle without `pscale` is a point to
// Bullet, so it gets a sphere of this radius.
constexpr float kMinPointRadius = 0.005f;

} // namespace

void clearPointSpheres( Box3DSharedState& st, Box3DAffectorBody& ab )
{
	for ( auto& [id, sphere] : ab.spheres )
		if ( sphere.handle )
			st.world.destroyBody( sphere.handle );
	ab.spheres.clear();
}

void syncPointSpheres( Box3DSharedState& st, Box3DAffectorBody& ab, const GU_Detail* gdp, const double m[16],
					   const b3dop::BodySettings& material, Box3DAffectorCounts& counts )
{
	const uint64_t stamp = ++ab.sphereStamp;
	b3dop::BodySettings body = material;
	body.type = b3dop::BodySettings::Type::Static;

	const GA_ROHandleF pscale( gdp, GA_ATTRIB_POINT, "pscale" );
	const GA_ROHandleID ids( gdp, GA_ATTRIB_POINT, "id" );
	const GA_ROHandleI dead( gdp, GA_ATTRIB_POINT, "dead" );
	const float rot[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
	const float zero[3] = { 0.0f, 0.0f, 0.0f };

	GA_Offset off;
	GA_FOR_ALL_PTOFF( gdp, off )
	{
		if ( dead.isValid() && dead.get( off ) != 0 )
			continue;
		const int64_t key =
			ids.isValid() ? static_cast<int64_t>( ids.get( off ) ) : static_cast<int64_t>( gdp->pointIndex( off ) );
		double local[3];
		box3dPos( gdp, off, local );
		double pos[3];
		b3dop::xformPoint( m, local, pos );
		if ( !b3dop::finite3( pos ) )
			continue;
		float radius = pscale.isValid() ? pscale.get( off ) : 0.0f;
		if ( !( radius >= kMinPointRadius ) || !std::isfinite( radius ) )
			radius = kMinPointRadius;

		using Motion = Box3DColliderMotion;
		Box3DPointSphere& s = ab.spheres[key];
		s.stamp = stamp;
		if ( s.handle && std::fabs( s.radius - radius ) > 1e-4f * std::max( s.radius, radius ) )
		{
			st.world.destroyBody( s.handle ); // another size: a new sphere
			s.handle = 0;
		}
		if ( !s.handle )
		{
			const b3dop::BodyHandle h = st.world.createBody( body, pos, rot, nullptr );
			b3dop::ShapeSpec spec;
			spec.type = b3dop::ShapeType::Sphere;
			spec.radius = radius;
			if ( !h || !st.world.createShape( h, body, spec ) )
			{
				if ( h )
					st.world.destroyBody( h );
				++counts.failedSpheres;
				continue;
			}
			s.handle = h;
			s.radius = radius;
			b3dop::copy3( s.pos, pos );
			s.motion = Motion::Static;
			++counts.spheres;
			continue;
		}
		const bool moved = std::fabs( s.pos[0] - pos[0] ) > 1e-9 || std::fabs( s.pos[1] - pos[1] ) > 1e-9 ||
						   std::fabs( s.pos[2] - pos[2] ) > 1e-9;
		if ( moved )
		{
			if ( st.options.stepDt > 0.0f )
			{
				bool kinematic = s.motion != Motion::Static;
				if ( !kinematic )
				{
					st.world.setType( s.handle, b3dop::BodySettings::Type::Kinematic );
					// Box3D refuses silently, so read the type back
					kinematic = st.world.type( s.handle ) == b3dop::BodySettings::Type::Kinematic;
				}
				if ( kinematic )
					st.world.setTargetTransform( s.handle, pos, rot, st.options.stepDt );
				else
					st.world.setTransform( s.handle, pos, rot );
				s.motion = kinematic ? Motion::Driven : Motion::Static;
			}
			else
			{
				st.world.setTransform( s.handle, pos, rot );
				if ( s.motion == Motion::Driven )
					s.motion = Motion::Kinematic;
			}
			b3dop::copy3( s.pos, pos );
			++counts.moved;
		}
		else if ( s.motion == Motion::Driven )
		{
			st.world.setVelocity( s.handle, zero, zero ); // it stopped
			s.motion = Motion::Kinematic;
		}
		else if ( s.motion == Motion::Kinematic )
		{
			// Still for a whole step: static again.
			st.world.setType( s.handle, b3dop::BodySettings::Type::Static );
			if ( st.world.type( s.handle ) == b3dop::BodySettings::Type::Static )
				s.motion = Motion::Static;
		}
	}

	// Particles that are gone.
	for ( auto it = ab.spheres.begin(); it != ab.spheres.end(); )
	{
		if ( it->second.stamp != stamp )
		{
			if ( it->second.handle )
				st.world.destroyBody( it->second.handle );
			++counts.removed;
			it = ab.spheres.erase( it );
		}
		else
			++it;
	}
}
