// Box3DForces.cpp
//
// Force DOPs (SIM_Force data on the objects), point force / torque attributes,
// Box3D's wind and the drag, applied to the bodies right before the step.
#include "solver/Box3DForces.h"

#include "solver/Box3DMotion.h"
#include "solver/Box3DPostStep.h"
#include "solver/Box3DSolverInternal.h"
#include "solver/compound/Box3DCompoundSync.h"

#include <GA/GA_SplittableRange.h>
#include <algorithm>
#include <atomic>
#include <mutex>

namespace box3dsolver
{

namespace
{

// Collects the SIM_Force data an object carries (Gravity Force, Wind Force, Fan
// Force, POP Force, any custom force DOP): the lookup Houdini's own solvers use
// (see SIM_SolverHair).
class ForceCollector : public SIM_EachDataCallback
{
public:
	explicit ForceCollector( std::vector<const SIM_Force*>& out )
		: myOut( out )
	{
	}

	void callbackConst( const SIM_Data* data, const char* ) override
	{
		if ( const SIM_Force* f = SIM_DATA_CASTCONST( data, SIM_Force ) )
			myOut.push_back( f );
	}

private:
	std::vector<const SIM_Force*>& myOut;
};

// The data ids of an object's `force` / `torque` attributes (kNoId when
// absent).
void forceAttribIds( const GU_Detail* gdp, GA_DataId& forceId, GA_DataId& torqueId )
{
	const GA_Attribute* f = gdp->findPointAttribute( "force" );
	const GA_Attribute* t = gdp->findPointAttribute( "torque" );
	forceId = f ? f->getDataId() : Box3DSyncFingerprint::kNoId;
	torqueId = t ? t->getDataId() : Box3DSyncFingerprint::kNoId;
}

// The SIM_Force data on the object.
void collectForceDops( const SIM_Object& obj, std::vector<const SIM_Force*>& forces )
{
	forces.clear();
	ForceCollector collector( forces );
	obj.forEachConstSubData( collector, SIM_DataFilterByType( "SIM_Force" ), SIM_FORCES_DATANAME,
							 SIM_DataFilterNone() );
}

// The object's point forces, sorted by offset. We clear them after applying
// them; while their data ids are still the ones we recorded then, nothing has
// written new ones and the read is skipped. They are in the scene's units: the
// simulation is `worldScale` times larger, so a force is read times it and a
// torque times its square (the masses are the same).
void readPointForces( const SIM_Object& obj, Box3DObjectSync& os, float worldScale,
					  std::vector<PointForce>& pointForces )
{
	pointForces.clear();
	if ( os.wholeObject )
		return; // one body: no per-point forces
	const SIM_Geometry* geo = SIM_DATA_GETCONST( obj, SIM_GEOMETRY_DATANAME, SIM_Geometry );
	if ( !geo )
		return;
	SIM_GeometryAutoReadLock lock( geo );
	const GU_Detail* gdp = lock.getGdp();
	if ( !gdp )
		return;

	GA_DataId fId, tId;
	forceAttribIds( gdp, fId, tId );
	const bool any = fId != Box3DSyncFingerprint::kNoId || tId != Box3DSyncFingerprint::kNoId;
	if ( !any || ( fId == os.forceId && tId == os.torqueId ) )
		return;

	const GA_ROHandleV3 fh( gdp, GA_ATTRIB_POINT, "force" );
	const GA_ROHandleV3 th( gdp, GA_ATTRIB_POINT, "torque" );
	const UT_Vector3 zero( 0.0f, 0.0f, 0.0f );
	const float torqueScale = worldScale * worldScale;
	auto nonZero = []( const UT_Vector3& v ) { return v.x() != 0.0f || v.y() != 0.0f || v.z() != 0.0f; };
	const auto collect = [&]( GA_Offset off, std::vector<PointForce>& out ) {
		const UT_Vector3 f = fh.isValid() ? fh.get( off ) : zero;
		const UT_Vector3 t = th.isValid() ? th.get( off ) : zero;
		if ( nonZero( f ) || nonZero( t ) )
			out.push_back( { off, f * worldScale, t * torqueScale } );
	};
	const GA_Range range( gdp->getPointRange() );
	if ( static_cast<size_t>( range.getEntries() ) < minParallelPoints() )
	{
		for ( GA_Iterator it( range ); !it.atEnd(); ++it )
			collect( *it, pointForces );
	}
	else
	{
		// Read-only: each range gathers its own points, in offset order (the
		// bodies look them up by offset). The ranges are disjoint spans of the
		// offsets, so putting the lists in order of their first offset orders the
		// whole; a sort of every point is only the fallback.
		std::mutex mergeLock;
		std::vector<std::vector<PointForce>> parts;
		UTparallelFor( GA_SplittableRange( range ), [&]( const GA_SplittableRange& r ) {
			std::vector<PointForce> mine;
			GA_Offset start, end;
			for ( GA_Iterator it( r ); it.blockAdvance( start, end ); )
				for ( GA_Offset off = start; off < end; ++off )
					collect( off, mine );
			if ( mine.empty() )
				return;
			const std::lock_guard<std::mutex> guard( mergeLock );
			parts.push_back( std::move( mine ) );
		} );
		std::sort( parts.begin(), parts.end(),
				   []( const std::vector<PointForce>& a, const std::vector<PointForce>& b ) {
					   return a.front().off < b.front().off;
				   } );
		size_t total = 0;
		for ( const std::vector<PointForce>& part : parts )
			total += part.size();
		pointForces.reserve( total );
		for ( const std::vector<PointForce>& part : parts )
			pointForces.insert( pointForces.end(), part.begin(), part.end() );
		const auto byOffset = []( const PointForce& a, const PointForce& b ) { return a.off < b.off; };
		if ( !std::is_sorted( pointForces.begin(), pointForces.end(), byOffset ) )
			std::sort( pointForces.begin(), pointForces.end(), byOffset );
	}
	if ( pointForces.empty() ) // all zero: no need to look again until they change
	{
		os.forceId = fId;
		os.torqueId = tId;
	}
}

// The radius of the sphere sampled over a body: the volume of its bounding box
// (`size`, world axes, so a turned body counts a little larger).
float sphereRadius( const float size[3] )
{
	const float volume = size[0] * size[1] * size[2];
	return std::cbrt( 0.75f * volume / b3dop::kPi );
}

// The radius of the circle sampled over a body facing the unit direction `n`:
// the area of its bounding box seen along it.
float circleRadius( const UT_Vector3& n, const float size[3] )
{
	const float area = std::fabs( n.x() ) * size[1] * size[2] + std::fabs( n.y() ) * size[0] * size[2] +
					   std::fabs( n.z() ) * size[0] * size[1];
	return std::sqrt( area / b3dop::kPi );
}

// The unit direction of a point sample's force, false when it has none.
bool forceDirection( const UT_Vector3& f, UT_Vector3& n )
{
	const float len = static_cast<float>( f.length() );
	if ( !( len > 0.0f && std::isfinite( len ) ) )
		return false;
	n = f / len;
	return true;
}

// One body's inputs and result: read and applied serially, the Force DOPs
// between them possibly in parallel.
struct ForceJob
{
	const Box3DBodyMirror* body = nullptr;
	const Box3DMotionEntry* drag = nullptr; // the point's drag, if it has one
	const Box3DMotionEntry* wind = nullptr; // the point's wind, if it has one
	b3dop::BodyState state;
	UT_Vector3 force{ 0.0f, 0.0f, 0.0f };
	UT_Vector3 torque{ 0.0f, 0.0f, 0.0f };
	// The drag's own force and torque: applied without waking the body, so a
	// resting body is not woken by a drag it does not need.
	UT_Vector3 dragForce{ 0.0f, 0.0f, 0.0f };
	UT_Vector3 dragTorque{ 0.0f, 0.0f, 0.0f };
	// The body's bounding box size, read once and only when a force samples a
	// circle or a sphere (readExtent). Not valid for a body with no shapes.
	bool extentRead = false, extentValid = false;
	float extent[3] = { 0.0f, 0.0f, 0.0f };
	// What goes into Box3D (the last phase's first pass): the body that takes it
	// (a compound for one of its pieces), the force and torque, and the drag's.
	b3dop::BodyHandle target = 0;
	float fv[3] = { 0.0f, 0.0f, 0.0f }, tv[3] = { 0.0f, 0.0f, 0.0f };
	float dfv[3] = { 0.0f, 0.0f, 0.0f }, dtv[3] = { 0.0f, 0.0f, 0.0f };
	bool hasForce = false, hasDrag = false;
};

// The job's bounding box size, read on first use: on one thread, as it reads
// Box3D.
bool readExtent( const b3dop::Box3DWorld& world, ForceJob& job )
{
	if ( !job.extentRead )
	{
		job.extentRead = true;
		job.extentValid = world.extent( job.body->handle, job.extent );
	}
	return job.extentValid;
}

// The force of one Force DOP on the body, by the sampling the force asks for
// (its Sample Mode): at the centre of mass (a point), over the body as a sphere
// of the same volume as its bounding box (force per volume), or over the body
// as a circle facing the force, of the same area as the box seen along it
// (force per area). A circle needs the force's direction, taken from the point
// sample.
void sampleForce( const SIM_Force& sf, const SIM_Object& obj, const b3dop::Box3DWorld& world, const UT_Vector3& pos,
				  const UT_Vector3& vel, const UT_Vector3& angvel, float mass, ForceJob& job, UT_Vector3& f,
				  UT_Vector3& t )
{
	const SIM_Force::SIM_ForceSample mode = sf.getOptimalForceSampling();
	if ( mode == SIM_Force::SIM_FORCE_SAMPLESPHERE && readExtent( world, job ) )
	{
		const float radius = sphereRadius( job.extent );
		if ( radius > 0.0f )
		{
			sf.getForceOnSphere( obj, pos, radius, vel, angvel, mass, f, t );
			return;
		}
	}
	else if ( mode == SIM_Force::SIM_FORCE_SAMPLECIRCLE && readExtent( world, job ) )
	{
		sf.getForce( obj, pos, vel, angvel, mass, f, t );
		UT_Vector3 n;
		if ( forceDirection( f, n ) )
		{
			const float radius = circleRadius( n, job.extent );
			if ( radius > 0.0f )
			{
				f = UT_Vector3( 0.0f, 0.0f, 0.0f );
				t = UT_Vector3( 0.0f, 0.0f, 0.0f );
				sf.getForceOnCircle( obj, pos, n, radius, vel, angvel, mass, f, t );
			}
		}
		return;
	}
	sf.getForce( obj, pos, vel, angvel, mass, f, t );
}

// The sum of the Force DOPs at the body's centre of mass, with its mass and
// velocities (job.state, read once for the body).
void addForceDops( const SIM_Object& obj, const b3dop::Box3DWorld& world, const std::vector<const SIM_Force*>& forces,
				   ForceJob& job )
{
	const b3dop::BodyState& bs = job.state;
	const float mass = bs.mass;
	if ( !( mass > 0.0f && std::isfinite( mass ) ) )
		return;
	const UT_Vector3 pos( static_cast<float>( bs.com[0] ), static_cast<float>( bs.com[1] ),
						  static_cast<float>( bs.com[2] ) );
	const UT_Vector3 vel( bs.lin[0], bs.lin[1], bs.lin[2] );
	const UT_Vector3 angvel( bs.ang[0], bs.ang[1], bs.ang[2] );
	for ( const SIM_Force* sf : forces )
	{
		UT_Vector3 f( 0.0f, 0.0f, 0.0f ), t( 0.0f, 0.0f, 0.0f );
		sampleForce( *sf, obj, world, pos, vel, angvel, mass, job, f, t );
		job.force += f;
		job.torque += t;
	}
}

// Finds the bodies' point forces (`pointForces` is sorted by offset). The
// bodies are mostly visited in point order, so each lookup starts where the
// last one ended and a few steps find the next; a body far ahead or behind
// takes a binary search.
class PointForceCursor
{
public:
	explicit PointForceCursor( const std::vector<PointForce>& pointForces )
		: myForces( pointForces )
	{
	}

	const PointForce* find( GA_Offset off )
	{
		const size_t n = myForces.size();
		if ( n == 0 )
			return nullptr;
		constexpr size_t kSteps = 8;
		if ( myPos >= n || myForces[myPos].off > off )
			myPos = search( 0, n, off ); // behind the cursor
		else if ( myForces[myPos].off < off )
		{
			size_t steps = 0;
			while ( myPos < n && myForces[myPos].off < off && steps++ < kSteps )
				++myPos;
			if ( myPos < n && myForces[myPos].off < off ) // far ahead
				myPos = search( myPos, n, off );
		}
		return myPos < n && myForces[myPos].off == off ? &myForces[myPos] : nullptr;
	}

private:
	size_t search( size_t first, size_t last, GA_Offset off ) const
	{
		const auto it = std::lower_bound( myForces.begin() + static_cast<std::ptrdiff_t>( first ),
										  myForces.begin() + static_cast<std::ptrdiff_t>( last ), off,
										  []( const PointForce& pf, GA_Offset o ) { return pf.off < o; } );
		return static_cast<size_t>( it - myForces.begin() );
	}

	const std::vector<PointForce>& myForces;
	size_t myPos = 0;
};

void addPointForce( const PointForce& pf, UT_Vector3& force, UT_Vector3& torque )
{
	force += pf.force;
	torque += pf.torque;
}

using ResolverPtr = std::unique_ptr<SIM_ForceResolver>;
using ResolvedForce = PointForceCarry::ResolvedForce;

// How a resolver's point sample gives the force's Circle or Sphere sample, for
// the forces whose circle and sphere are known (SIM_Force.h, Houdini 22.0):
// Uniform and Point keep SIM_Force's default, the point force and torque times
// the circle's area or the sphere's volume; Gravity ignores the shape, so its
// circle and sphere are its point. False for any other force, whose circle or
// sphere only SIM_Force's own calls give. The data type is matched whole, so
// a subclass, which may sample otherwise, is not taken for its base.
bool resolvedSampling( const SIM_Force& sf, SIM_Force::SIM_ForceSample mode, SIM_Force::SIM_ForceSample& out )
{
	if ( mode == SIM_Force::SIM_FORCE_SAMPLEPOINT )
	{
		out = mode;
		return true;
	}
	if ( mode != SIM_Force::SIM_FORCE_SAMPLECIRCLE && mode != SIM_Force::SIM_FORCE_SAMPLESPHERE )
		return false;
	const UT_StringHolder& type = sf.getDataType();
	if ( type == "SIM_ForceGravity" )
	{
		out = SIM_Force::SIM_FORCE_SAMPLEPOINT;
		return true;
	}
	if ( type == "SIM_ForceUniform" || type == "SIM_ForcePoint" )
	{
		out = mode;
		return true;
	}
	return false;
}

// The Force DOPs that can run on several threads: a resolver that says it is
// thread-safe (Houdini's own forces mostly are; a custom force gets the generic
// resolver, which is not), sampled at a point or over a circle or sphere that
// the resolver's point sample gives (resolvedSampling). `serial` gets the
// rest, which keep the per-body evaluation on one thread.
void splitForces( const SIM_Object& obj, const std::vector<const SIM_Force*>& forces,
				  std::vector<ResolvedForce>& parallel, std::vector<const SIM_Force*>& serial )
{
	for ( const SIM_Force* sf : forces )
	{
		ResolvedForce rf;
		const SIM_Force::SIM_ForceSample mode = sf->getOptimalForceSampling();
		const bool sampled = resolvedSampling( *sf, mode, rf.sampling );
		if ( sampled )
			rf.resolver.reset( sf->getForceResolver( obj ) );
		const bool safe = rf.resolver && rf.resolver->threadsafe();
		B3D_DEBUG_LOG( "force %s: sampling %d (resolved %d), resolver %d, threadsafe %d: %s", sf->getDataType().c_str(),
					   static_cast<int>( mode ), sampled ? 1 : 0, rf.resolver ? 1 : 0, safe ? 1 : 0,
					   safe ? "parallel" : "serial" );
		if ( safe )
			parallel.push_back( std::move( rf ) );
		else
			serial.push_back( sf );
	}
}

// A resolver's point sample `f`, `t` turned into the force's circle or sphere
// sample on the job's body, as sampleForce's SIM_Force calls would give it
// (the same radius; the point sample when the body has no size or the force
// no direction).
void scaleToSampling( SIM_Force::SIM_ForceSample sampling, const ForceJob& job, UT_Vector3& f, UT_Vector3& t )
{
	if ( sampling == SIM_Force::SIM_FORCE_SAMPLEPOINT || !job.extentValid )
		return;
	float scale = 0.0f;
	if ( sampling == SIM_Force::SIM_FORCE_SAMPLESPHERE )
	{
		const fpreal radius = sphereRadius( job.extent );
		if ( !( radius > 0.0 ) )
			return;
		scale = static_cast<float>( 4.0 / 3.0 * M_PI * radius * radius * radius );
	}
	else
	{
		UT_Vector3 n;
		if ( !forceDirection( f, n ) )
			return;
		const fpreal radius = circleRadius( n, job.extent );
		if ( !( radius > 0.0 ) )
			return;
		scale = static_cast<float>( M_PI * radius * radius );
	}
	f *= scale;
	t *= scale;
}

// What the resolvers add to each job, on Houdini's TBB pool: every range of
// jobs works with its own copies of the resolvers, as SIM_ForceResolver asks.
// A circle or sphere needs the body's extent, read before (readExtent).
void evaluateResolvers( const std::vector<ResolvedForce>& resolvers, std::vector<ForceJob>& jobs )
{
	constexpr size_t kGrain = 64;
	UTparallelFor( UT_BlockedRange<size_t>( 0, jobs.size(), kGrain ), [&]( const UT_BlockedRange<size_t>& range ) {
		std::vector<ResolverPtr> mine;
		mine.reserve( resolvers.size() );
		for ( const ResolvedForce& r : resolvers )
			mine.emplace_back( r.resolver->copy() );
		for ( size_t i = range.begin(); i != range.end(); ++i )
		{
			ForceJob& job = jobs[i];
			const float mass = job.state.mass;
			if ( !( mass > 0.0f && std::isfinite( mass ) ) )
				continue;
			const UT_Vector3 pos( static_cast<float>( job.state.com[0] ), static_cast<float>( job.state.com[1] ),
								  static_cast<float>( job.state.com[2] ) );
			const UT_Vector3 vel( job.state.lin[0], job.state.lin[1], job.state.lin[2] );
			const UT_Vector3 angvel( job.state.ang[0], job.state.ang[1], job.state.ang[2] );
			for ( size_t k = 0; k < mine.size(); ++k )
			{
				UT_Vector3 f( 0.0f, 0.0f, 0.0f ), t( 0.0f, 0.0f, 0.0f );
				mine[k]->getForce( pos, vel, angvel, mass, f, t );
				scaleToSampling( resolvers[k].sampling, job, f, t );
				job.force += f;
				job.torque += t;
			}
		}
	} );
}

// A point's (or a compound's) wind settings as the world takes them, the
// solver's ambient wind added to the air's velocity.
b3dop::WindParams windParams( const b3dop::MotionParams& m, const float ambient[3] )
{
	b3dop::WindParams w;
	for ( int k = 0; k < 3; ++k )
		w.velocity[k] = ambient[k] + m.wind[k];
	w.lift = m.windLift;
	w.maxSpeed = m.windMaxSpeed;
	w.airDensity = m.airDensity;
	return w;
}

// Box3D's wind on the bodies whose point has it, added to their forces. It only
// reads the world, so many bodies are worked on in parallel.
void addWind( const b3dop::Box3DWorld& world, const float ambient[3], std::vector<ForceJob>& jobs )
{
	const auto one = [&]( ForceJob& job ) {
		if ( !job.wind )
			return;
		float f[3], t[3];
		if ( world.computeWind( job.body->handle, windParams( job.wind->params, ambient ), f, t ) )
		{
			job.force += UT_Vector3( f[0], f[1], f[2] );
			job.torque += UT_Vector3( t[0], t[1], t[2] );
		}
	};
	if ( jobs.size() < minParallelForces() )
	{
		for ( ForceJob& job : jobs )
			one( job );
		return;
	}
	constexpr size_t kGrain = 64;
	UTparallelFor( UT_BlockedRange<size_t>( 0, jobs.size(), kGrain ), [&]( const UT_BlockedRange<size_t>& range ) {
		for ( size_t i = range.begin(); i != range.end(); ++i )
			one( jobs[i] );
	} );
}

// The drag of `m` (airresist, spinresist, ...) on body `h` over `dt`, as a force
// and torque of its own (`dragForce`, `dragTorque`), from its state `s` and the
// other forces on it this step (`force`, `torque`, about its centre of mass).
// Applied implicitly, as Bullet does, so a strong drag cannot overshoot: the
// velocity the body would have after the step under those forces and gravity is
// slowed by applyImplicitDrag, and the force that gives that change is the drag.
// `gravity`: the world's, and the body's scale of it. The body's own linear and
// angular damping, which Box3D applies in its integration, is not in the
// predicted velocity, so with damping the end speed is a little lower than the
// drag solved for.
void dragOn( const b3dop::Box3DWorld& world, const float gravity[3], float dt, b3dop::BodyHandle h, float gravityScale,
			 const b3dop::MotionParams& m, const b3dop::BodyState& s, const float force[3], const float torque[3],
			 float dragForce[3], float dragTorque[3] )
{
	const float mass = s.mass;
	if ( !( dt > 0.0f ) || !( mass > 0.0f ) || !std::isfinite( mass ) )
		return;
	const float invMass = 1.0f / mass;
	if ( m.airResist > 0.0f )
	{
		float before[3], after[3];
		for ( int k = 0; k < 3; ++k )
			before[k] = s.lin[k] + dt * ( invMass * force[k] + gravity[k] * gravityScale );
		std::copy( before, before + 3, after );
		b3dop::applyImplicitDrag( m.dragExp, m.airResist, m.targetV, dt, invMass, after );
		for ( int k = 0; k < 3; ++k )
			dragForce[k] = ( after[k] - before[k] ) / ( invMass * dt );
	}
	float inertia[6], inverse[6];
	if ( m.spinResist > 0.0f && world.inertiaWorld( h, inertia ) && b3dop::invertSymmetric3( inertia, inverse ) )
	{
		const auto mul = []( const float sym[6], const float* v, float out[3] ) {
			out[0] = sym[0] * v[0] + sym[3] * v[1] + sym[4] * v[2];
			out[1] = sym[3] * v[0] + sym[1] * v[1] + sym[5] * v[2];
			out[2] = sym[4] * v[0] + sym[5] * v[1] + sym[2] * v[2];
		};
		float spin[3], before[3], after[3], change[3], twist[3];
		mul( inverse, torque, spin );
		for ( int k = 0; k < 3; ++k )
			before[k] = s.ang[k] + dt * spin[k];
		std::copy( before, before + 3, after );
		b3dop::applyImplicitDrag( m.dragExp, m.spinResist, m.targetW, dt, 1.0f, after );
		for ( int k = 0; k < 3; ++k )
			change[k] = after[k] - before[k];
		mul( inertia, change, twist );
		for ( int k = 0; k < 3; ++k )
			dragTorque[k] = twist[k] / dt;
	}
}

void addDrag( const b3dop::Box3DWorld& world, const float gravity[3], float dt, ForceJob& job )
{
	const float f[3] = { job.force.x(), job.force.y(), job.force.z() };
	const float t[3] = { job.torque.x(), job.torque.y(), job.torque.z() };
	float df[3] = { 0, 0, 0 }, dt3[3] = { 0, 0, 0 };
	dragOn( world, gravity, dt, job.body->handle, job.body->props.gravityScale, job.drag->params, job.state, f, t, df,
			dt3 );
	job.dragForce = UT_Vector3( df[0], df[1], df[2] );
	job.dragTorque = UT_Vector3( dt3[0], dt3[1], dt3[2] );
}

// Box3D's wind on the Glue as One Body compounds, from their pieces' combined
// settings (refreshCompoundMotion) on the compound's own shapes, which are
// copies of its pieces'. Before their drag, which works on it.
void applyCompoundWind( Box3DSharedState& st, bool wake )
{
	b3dop::Box3DWorld& world = st.world;
	for ( const auto& cp : st.compound.list )
	{
		Box3DCompound& c = *cp;
		if ( !c.hasMotion || !c.motion.hasWind() || ( !wake && !world.isAwake( c.body ) ) )
			continue;
		float f[3], t[3];
		if ( !world.computeWind( c.body, windParams( c.motion, st.options.ambientWind ), f, t ) )
			continue;
		world.applyForce( c.body, f, t, wake );
		for ( int k = 0; k < 3; ++k )
		{
			c.pieceForce[k] += f[k];
			c.pieceTorque[k] += t[k];
		}
		noteAccelForce( st, c.body, f, t );
	}
}

// The drag of the Glue as One Body compounds (their combined drag,
// refreshCompoundMotion), on the forces their pieces put on them this step.
// Never wakes one.
void applyCompoundDrag( Box3DSharedState& st, float dt )
{
	b3dop::Box3DWorld& world = st.world;
	const float* g = world.settings().gravity;
	for ( const auto& cp : st.compound.list )
	{
		Box3DCompound& c = *cp;
		if ( !c.hasMotion || !c.motion.hasDrag() || c.members.empty() )
			continue;
		b3dop::BodyState s;
		if ( !world.bodyState( c.body, s ) || !s.awake )
			continue;
		float df[3] = { 0, 0, 0 }, dtq[3] = { 0, 0, 0 };
		dragOn( world, g, dt, c.body, c.bodyProps.gravityScale, c.motion, s, c.pieceForce, c.pieceTorque, df, dtq );
		if ( b3dop::finite3( df ) && b3dop::finite3( dtq ) )
		{
			world.applyForce( c.body, df, dtq, false );
			noteAccelForce( st, c.body, df, dtq );
		}
	}
}

// Point forces alone (no Force DOP, drag, wind, compound or acceleration limit
// on the object) onto its bodies, many of them on the pool: a body's whole job
// reads its own mirror and Box3D and adds to its own force, so there is nothing
// to merge. Nothing is woken in the loop (`wake` off), so the awake set stays as
// it is there. A force that ended wakes its body first, in a serial pass, as
// that changes Box3D. False when the object does not qualify (nothing is done
// then).
bool applyPointForcesParallel( Box3DSharedState& st, const SIM_Solver* solver, Box3DObjectSync& os,
							   const PointForceCarry::ObjectForces& of, const std::vector<PointForce>& pointForces,
							   bool wake, ForceStats& stats )
{
	if ( wake || !of.forces.empty() || !os.motion.empty() || !st.compound.list.empty() ||
		 !st.motion.accelSlots.empty() || os.bodies.size() < minParallelForces() )
		return false;
	UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Applying Point Forces" );
	b3dop::Box3DWorld& world = st.world;
	// A point force that has ended: a sleeping body does not feel it go, so it is
	// woken once. Serial and before the forces go in, as waking a body can wake
	// the sleeping bodies it touches, which then take their own forces this step.
	{
		PointForceCursor cursor( pointForces );
		for ( Box3DBodyMirror* e : os.bodies )
		{
			if ( !e->pointForced )
				continue;
			if ( !pointForces.empty() && cursor.find( static_cast<GA_Offset>( e->pointOff ) ) )
				continue;
			e->pointForced = false;
			if ( e->handle && e->dynamic() && !e->inCompound() )
				world.wake( e->handle );
		}
	}
	std::atomic<int> applied( 0 ), nonFinite( 0 );
	std::atomic<bool> anyForced( false );
	constexpr size_t kGrain = 64;
	UTparallelFor( UT_BlockedRange<size_t>( 0, os.bodies.size(), kGrain ), [&]( const UT_BlockedRange<size_t>& range ) {
		PointForceCursor cursor( pointForces );
		int mineApplied = 0, mineNonFinite = 0;
		bool forced = false;
		for ( size_t i = range.begin(); i != range.end(); ++i )
		{
			Box3DBodyMirror* e = os.bodies[i];
			const PointForce* own =
				pointForces.empty() ? nullptr : cursor.find( static_cast<GA_Offset>( e->pointOff ) );
			if ( own && e->handle && e->dynamic() && e->props.enabled && world.isAwake( e->handle ) )
			{
				e->pointForced = !e->inCompound();
				const float f[3] = { own->force.x(), own->force.y(), own->force.z() };
				const float t[3] = { own->torque.x(), own->torque.y(), own->torque.z() };
				if ( !b3dop::finite3( f ) || !b3dop::finite3( t ) )
					++mineNonFinite;
				else if ( f[0] != 0.0f || f[1] != 0.0f || f[2] != 0.0f || t[0] != 0.0f || t[1] != 0.0f || t[2] != 0.0f )
				{
					world.applyForce( e->handle, f, t, false );
					++mineApplied;
				}
			}
			forced = forced || e->pointForced;
		}
		applied += mineApplied;
		nonFinite += mineNonFinite;
		if ( forced )
			anyForced = true;
	} );
	os.pointForcedAny = anyForced;
	stats.bodies += applied;
	stats.nonFinite += nonFinite;
	return true;
}

// What acts on body `e` this step, its state read when something needs it: a
// Force DOP on the object (`anyForceDop`), the drag or the wind, or its own
// point force (`own`). False: nothing does, or it is asleep and `wake` is off
// (Box3D would ignore the force anyway).
bool buildForceJob( Box3DSharedState& st, const Box3DObjectSync& os, Box3DBodyMirror& e, const PointForce* own,
					bool anyForceDop, bool wake, ForceJob& job )
{
	const b3dop::Box3DWorld& world = st.world;
	job.body = &e;
	// A piece of a compound (Box3DCompoundSync.h) is parked: its state is read
	// from the compound.
	const bool piece = e.inCompound();
	// Drag and wind: a compound's pieces are parked and the compound has no
	// point: its combined drag and wind are applied to it
	// (applyCompoundDrag, applyCompoundWind), not theirs.
	if ( !piece && !os.motion.empty() && !e.wholeObject() )
	{
		const Box3DMotionEntry* m = os.motion.find( e.pointOff );
		if ( m && m->params.hasDrag() )
			job.drag = m;
		if ( m && m->params.hasWind() )
			job.wind = m;
	}
	if ( anyForceDop || job.drag || job.wind )
	{
		const bool read = piece ? compoundPieceState( st, e, job.state ) : world.bodyState( e.handle, job.state );
		if ( !read || ( !wake && !job.state.awake ) )
			return false;
	}
	else if ( !own || ( !wake && !( piece ? compoundPieceAwake( st, e ) : world.isAwake( e.handle ) ) ) )
		return false;
	if ( own )
	{
		addPointForce( *own, job.force, job.torque );
		e.pointForced = !e.inCompound();
	}
	return true;
}

// The jobs of the object's bodies that a force acts on. Serial: it reads Box3D
// and wakes bodies.
void readForceJobs( Box3DSharedState& st, Box3DObjectSync& os, const std::vector<PointForce>& pointForces,
					bool anyForceDop, bool wake, std::vector<ForceJob>& jobs )
{
	jobs.clear();
	jobs.reserve( os.bodies.size() );
	PointForceCursor cursor( pointForces );
	for ( Box3DBodyMirror* e : os.bodies )
	{
		const PointForce* own = pointForces.empty() ? nullptr : cursor.find( static_cast<GA_Offset>( e->pointOff ) );
		// A point force that has ended: a sleeping body does not feel it go, so it
		// is woken once.
		if ( e->pointForced && !own )
		{
			e->pointForced = false;
			if ( e->handle && e->dynamic() && !e->inCompound() )
				st.world.wake( e->handle );
		}
		if ( !e->handle || !e->dynamic() || !e->props.enabled )
			continue;
		// Built in place, and taken out again if there is nothing to do.
		if ( !buildForceJob( st, os, *e, own, anyForceDop, wake, jobs.emplace_back() ) )
			jobs.pop_back();
	}
	os.pointForcedAny =
		std::any_of( os.bodies.begin(), os.bodies.end(), []( const Box3DBodyMirror* e ) { return e->pointForced; } );
}

// The object's Force DOPs, added to each job: the thread-safe ones in parallel
// when there are many bodies.
void evaluateForceDops( const b3dop::Box3DWorld& world, const SIM_Object& obj, PointForceCarry::ObjectForces& of,
						std::vector<ForceJob>& jobs )
{
	if ( of.forces.empty() || jobs.empty() )
		return;
	// The split is made once per frame (the resolvers copy the forces' state
	// when made, which does not change between steps).
	const bool many = jobs.size() >= minParallelForces();
	if ( many && !of.split )
	{
		splitForces( obj, of.forces, of.parallel, of.serial );
		of.split = true;
	}
	if ( many && !of.parallel.empty() )
	{
		const bool sized = std::any_of( of.parallel.begin(), of.parallel.end(), []( const ResolvedForce& r ) {
			return r.sampling != SIM_Force::SIM_FORCE_SAMPLEPOINT;
		} );
		if ( sized )
			for ( ForceJob& job : jobs )
				readExtent( world, job );
		evaluateResolvers( of.parallel, jobs );
	}
	const std::vector<const SIM_Force*>& serial = many ? of.serial : of.forces;
	if ( !serial.empty() )
		for ( ForceJob& job : jobs )
			addForceDops( obj, world, serial, job );
}

// Box3D's wind, a force like the others, then the drag, which works on the sum
// of everything else.
void addWindAndDrag( const Box3DSharedState& st, float dt, std::vector<ForceJob>& jobs )
{
	const b3dop::Box3DWorld& world = st.world;
	if ( std::any_of( jobs.begin(), jobs.end(), []( const ForceJob& j ) { return j.wind != nullptr; } ) )
		addWind( world, st.options.ambientWind, jobs );
	if ( std::any_of( jobs.begin(), jobs.end(), []( const ForceJob& j ) { return j.drag != nullptr; } ) )
	{
		const float* g = world.settings().gravity;
		for ( ForceJob& job : jobs )
			if ( job.drag )
				addDrag( world, g, dt, job );
	}
}

bool isZero3( const float v[3] )
{
	return v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f;
}

enum class Prep
{
	Nothing,
	NonFinite,
	Ready
};

// What the body takes: its sums as floats, checked. Reads and writes only the
// job, so it runs on any thread.
Prep prepareJob( ForceJob& job )
{
	for ( int k = 0; k < 3; ++k )
	{
		job.fv[k] = job.force[k];
		job.tv[k] = job.torque[k];
		job.dfv[k] = job.dragForce[k];
		job.dtv[k] = job.dragTorque[k];
	}
	if ( !b3dop::finite3( job.fv ) || !b3dop::finite3( job.tv ) || !b3dop::finite3( job.dfv ) ||
		 !b3dop::finite3( job.dtv ) )
		return Prep::NonFinite;
	job.hasForce = !isZero3( job.fv ) || !isZero3( job.tv );
	job.hasDrag = !isZero3( job.dfv ) || !isZero3( job.dtv );
	if ( !job.hasForce && !job.hasDrag )
		return Prep::Nothing;
	job.target = job.body->handle;
	return Prep::Ready;
}

// Each body takes its own, and with `wake` off a call only adds to the force of
// a body in the awake set (nothing is woken, so the set does not change), so the
// bodies can go on several threads.
void giveToBox3D( b3dop::Box3DWorld& world, const ForceJob& job, bool wake )
{
	if ( job.hasForce )
		world.applyForce( job.target, job.fv, job.tv, wake );
	// The drag never wakes a sleeping body.
	if ( job.hasDrag )
		world.applyForce( job.target, job.dfv, job.dtv, false );
}

constexpr size_t kApplyGrain = 64;

// Jobs that touch nothing shared (no compound piece, no acceleration limit):
// each checked and applied in one pass.
void applyOwnJobs( b3dop::Box3DWorld& world, std::vector<ForceJob>& jobs, bool wake, bool threaded, ForceStats& stats )
{
	std::atomic<int> applied( 0 ), nonFinite( 0 );
	const auto range = [&]( size_t begin, size_t end ) {
		int a = 0, n = 0;
		for ( size_t i = begin; i != end; ++i )
		{
			const Prep p = prepareJob( jobs[i] );
			if ( p == Prep::Ready )
			{
				giveToBox3D( world, jobs[i], wake );
				++a;
			}
			else if ( p == Prep::NonFinite )
				++n;
		}
		applied += a;
		nonFinite += n;
	};
	if ( threaded )
		UTparallelFor( UT_BlockedRange<size_t>( 0, jobs.size(), kApplyGrain ),
					   [&]( const UT_BlockedRange<size_t>& r ) { range( r.begin(), r.end() ); } );
	else
		range( 0, jobs.size() );
	stats.bodies += applied;
	stats.nonFinite += nonFinite;
}

// A piece of a compound pushes its compound, about the compound's centre.
void redirectToCompound( Box3DSharedState& st, ForceJob& job )
{
	compoundPieceForce( st, *job.body, job.fv, job.tv, job.target );
	job.hasForce = !isZero3( job.fv ) || !isZero3( job.tv );
	if ( job.target == job.body->handle )
		return;
	// What the pieces put on their compound, for its drag.
	const auto c = st.compound.placeOf.find( job.body->handle );
	if ( c == st.compound.placeOf.end() )
		return;
	for ( int k = 0; k < 3; ++k )
	{
		c->second.compound->pieceForce[k] += job.fv[k];
		c->second.compound->pieceTorque[k] += job.tv[k];
	}
}

// Jobs with compound pieces or acceleration limits, in two passes: first,
// serial, the bookkeeping that touches shared state (a compound's sums, the
// acceleration limits), then into Box3D.
void applySharedJobs( Box3DSharedState& st, std::vector<ForceJob>& jobs, bool wake, bool threaded, ForceStats& stats )
{
	bool anyPiece = false;
	for ( ForceJob& job : jobs )
	{
		const Prep p = prepareJob( job );
		if ( p == Prep::NonFinite )
			++stats.nonFinite;
		if ( p != Prep::Ready )
			continue;
		if ( job.body->inCompound() )
		{
			anyPiece = true;
			redirectToCompound( st, job );
		}
		// accelmax / angaccelmax take the forces out of the step's change.
		if ( !st.motion.accelSlots.empty() )
		{
			const float f[3] = { job.fv[0] + job.dfv[0], job.fv[1] + job.dfv[1], job.fv[2] + job.dfv[2] };
			const float t[3] = { job.tv[0] + job.dtv[0], job.tv[1] + job.dtv[1], job.tv[2] + job.dtv[2] };
			noteAccelForce( st, job.target, f, t );
		}
		++stats.bodies;
	}
	// Serial for the pieces of a compound, which add to the compound they share.
	if ( !threaded || anyPiece )
	{
		for ( const ForceJob& job : jobs )
			giveToBox3D( st.world, job, wake );
		return;
	}
	UTparallelFor( UT_BlockedRange<size_t>( 0, jobs.size(), kApplyGrain ), [&]( const UT_BlockedRange<size_t>& r ) {
		for ( size_t i = r.begin(); i != r.end(); ++i )
			giveToBox3D( st.world, jobs[i], wake );
	} );
}

// The jobs' forces into Box3D, in parallel when nothing is shared or woken.
void applyJobs( Box3DSharedState& st, std::vector<ForceJob>& jobs, bool wake, ForceStats& stats )
{
	const bool threaded = !wake && jobs.size() >= minParallelForces();
	const bool shared =
		!st.motion.accelSlots.empty() ||
		std::any_of( jobs.begin(), jobs.end(), []( const ForceJob& j ) { return j.body->inCompound(); } );
	if ( shared )
		applySharedJobs( st, jobs, wake, threaded, stats );
	else
		applyOwnJobs( st.world, jobs, wake, threaded, stats );
}

// Force DOPs and point forces onto the object's dynamic bodies, in three
// phases: the bodies' inputs are read, the forces on each are summed, and the
// sums go into Box3D.
void applyToObjectBodies( Box3DSharedState& st, const SIM_Solver* solver, const SIM_Object& obj, Box3DObjectSync& os,
						  PointForceCarry::ObjectForces& of, const std::vector<PointForce>& pointForces, bool wake,
						  float dt, ForceStats& stats )
{
	if ( applyPointForcesParallel( st, solver, os, of, pointForces, wake, stats ) )
		return;
	// Kept between calls (every object, every substep): no allocation. The phases
	// take it as a parameter, as a worker naming it would get its own, empty one.
	thread_local std::vector<ForceJob> jobs;
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Reading Bodies" );
		readForceJobs( st, os, pointForces, !of.forces.empty(), wake, jobs );
	}
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Evaluating Forces" );
		evaluateForceDops( st.world, obj, of, jobs );
		addWindAndDrag( st, dt, jobs );
	}
	UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Applying to Box3D" );
	applyJobs( st, jobs, wake, stats );
}

// Clear what was read (every body, applied or not), or a POP Force that only
// adds to `force` would pile up from step to step. False if the geometry is not
// writable.
bool clearPointForces( SIM_Object& obj, const std::vector<PointForce>& pointForces )
{
	SIM_GeometryCopy* geo = box3dWritableGeometry( obj, SIM_GEOMETRY_DATANAME );
	if ( !geo )
		return false;
	SIM_GeometryAutoWriteLock lock( geo );
	GU_Detail* gdp = &lock.getGdp();
	GA_RWHandleV3 fh( gdp, GA_ATTRIB_POINT, "force" );
	GA_RWHandleV3 th( gdp, GA_ATTRIB_POINT, "torque" );
	const UT_Vector3 zero( 0.0f, 0.0f, 0.0f );
	for ( const PointForce& pf : pointForces )
	{
		if ( fh.isValid() )
			fh.set( pf.off, zero );
		if ( th.isValid() )
			th.set( pf.off, zero );
	}
	if ( fh.isValid() )
		fh.getAttribute()->bumpDataId();
	if ( th.isValid() )
		th.getAttribute()->bumpDataId();
	return true;
}

// With the locks released (releasing may bump ids): the cleared ids. The
// fingerprints are re-recorded at the end of the step (noteOwnWrite).
void recordClearedForces( Box3DSharedState& st, const std::vector<SIM_Object*>& cleared )
{
	for ( SIM_Object* obj : cleared )
	{
		noteOwnWrite( st, *obj );
		const SIM_Geometry* geo = SIM_DATA_GETCONST( *obj, SIM_GEOMETRY_DATANAME, SIM_Geometry );
		const auto osIt = st.objectSync.find( obj->getObjectId() );
		if ( !geo || osIt == st.objectSync.end() )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		if ( const GU_Detail* gdp = lock.getGdp() )
			forceAttribIds( gdp, osIt->second.forceId, osIt->second.torqueId );
	}
}

} // namespace

// Force DOPs: every dynamic body takes the sum of the SIM_Force data on its
// object, evaluated at its centre of mass with its mass and velocities, the way
// Houdini's solvers do, plus its point's `force` / `torque` attributes. The
// force and torque go into Box3D for the coming step (it integrates them in
// every substep and clears them afterwards), so this runs after the sync and
// right before the step. A Gravity Force DOP adds to the solver's own Gravity:
// set that to 0 when using one. Only the bodies of objects that have forces are
// visited (Box3DObjectSync::bodies).
ForceStats applyExternalForces( Box3DSharedState& st, SIM_ObjectArray& objects, bool wake, float dt,
								const SIM_Solver* solver, PointForceCarry* carry )
{
	ForceStats stats;
	PointForceCarry::ObjectForces single; // without a carry: made for each call
	std::vector<PointForce> pointForces;
	const std::vector<PointForce> noForces;
	std::vector<SIM_Object*> cleared;
	const bool replay = carry && carry->replay;
	for ( const auto& c : st.compound.list )
		for ( int k = 0; k < 3; ++k )
			c->pieceForce[k] = c->pieceTorque[k] = 0.0f;

	for ( int i = 0; i < objects.entries(); ++i )
	{
		SIM_Object* obj = objects( i );
		const auto osIt = st.objectSync.find( obj->getObjectId() );
		if ( osIt == st.objectSync.end() || osIt->second.visited != st.syncStamp || osIt->second.bodies.empty() )
			continue;
		Box3DObjectSync& os = osIt->second;

		// The frame's first step finds the object's forces; later steps reuse them.
		PointForceCarry::ObjectForces& of = carry ? carry->forcesOf[obj->getObjectId()] : single;
		if ( !replay )
		{
			of = PointForceCarry::ObjectForces();
			collectForceDops( *obj, of.forces );
		}
		const std::vector<PointForce>* applied = &pointForces;
		if ( replay )
		{
			// The attributes were cleared by the frame's first step: apply what it
			// read.
			const auto kept = carry->byObject.find( obj->getObjectId() );
			applied = kept != carry->byObject.end() ? &kept->second : &noForces;
		}
		else if ( os.wholeObject )
			pointForces.clear(); // one body, no point forces; no event per RBD Object (perf-monitor.md)
		else
		{
			{
				UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Reading Point Forces" );
				readPointForces( *obj, os, st.options.worldScale, pointForces );
			}
			if ( carry && !pointForces.empty() )
				carry->byObject[obj->getObjectId()] = pointForces;
		}
		// A body whose point force just ended is still visited (to wake it).
		if ( of.forces.empty() && applied->empty() && !os.pointForcedAny && os.motion.empty() )
			continue;

		applyToObjectBodies( st, solver, *obj, os, of, *applied, wake, dt, stats );
		if ( !replay && !pointForces.empty() )
		{
			UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Clearing Point Forces" );
			if ( clearPointForces( *obj, pointForces ) )
				cleared.push_back( obj );
		}
	}

	applyCompoundWind( st, wake );
	applyCompoundDrag( st, dt );
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Stepping Simulation}/{Applying Forces}/{Recording Clears" );
		recordClearedForces( st, cleared );
	}
	return stats;
}

} // namespace box3dsolver
