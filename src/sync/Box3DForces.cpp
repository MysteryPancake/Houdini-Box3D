// Box3DForces.cpp
//
// Force DOPs (SIM_Force data on the objects), point force / torque attributes,
// Box3D's wind and the drag, applied to the bodies right before the step.
#include "Box3DCompoundSync.h"
#include "Box3DSolverInternal.h"

#include <GA/GA_SplittableRange.h>
#include <algorithm>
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
// written new ones and the read is skipped.
void readPointForces( const SIM_Object& obj, Box3DObjectSync& os, std::vector<PointForce>& pointForces )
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
	auto nonZero = []( const UT_Vector3& v ) { return v.x() != 0.0f || v.y() != 0.0f || v.z() != 0.0f; };
	const auto collect = [&]( GA_Offset off, std::vector<PointForce>& out ) {
		const UT_Vector3 f = fh.isValid() ? fh.get( off ) : zero;
		const UT_Vector3 t = th.isValid() ? th.get( off ) : zero;
		if ( nonZero( f ) || nonZero( t ) )
			out.push_back( { off, f, t } );
	};
	const GA_Range range( gdp->getPointRange() );
	if ( static_cast<size_t>( range.getEntries() ) < minParallelPoints() )
	{
		for ( GA_Iterator it( range ); !it.atEnd(); ++it )
			collect( *it, pointForces );
	}
	else
	{
		// Read-only: each range gathers its own points, merged under a lock and
		// sorted by offset afterwards (addPointForce searches by offset).
		std::mutex mergeLock;
		UTparallelFor( GA_SplittableRange( range ), [&]( const GA_SplittableRange& r ) {
			std::vector<PointForce> mine;
			GA_Offset start, end;
			for ( GA_Iterator it( r ); it.blockAdvance( start, end ); )
				for ( GA_Offset off = start; off < end; ++off )
					collect( off, mine );
			if ( mine.empty() )
				return;
			const std::lock_guard<std::mutex> guard( mergeLock );
			pointForces.insert( pointForces.end(), mine.begin(), mine.end() );
		} );
		std::sort( pointForces.begin(), pointForces.end(),
				   []( const PointForce& a, const PointForce& b ) { return a.off < b.off; } );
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
};

// The job's bounding box size, read on first use: on one thread, as it reads
// Box3D.
bool readExtent( const b3dop::Box3DWorld& world, ForceJob& job )
{
	if ( !job.extentRead )
	{
		job.extentRead = true;
		job.extentValid = world.extentByHandle( job.body->handle, job.extent );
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

// The body's point force, if it has one (binary search: pointForces is sorted
// by offset).
const PointForce* findPointForce( const std::vector<PointForce>& pointForces, const Box3DBodyMirror& e )
{
	const GA_Offset po = static_cast<GA_Offset>( e.pointOff );
	const auto it = std::lower_bound( pointForces.begin(), pointForces.end(), po,
									  []( const PointForce& pf, GA_Offset o ) { return pf.off < o; } );
	return it != pointForces.end() && it->off == po ? &*it : nullptr;
}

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
		if ( world.computeWindByHandle( job.body->handle, windParams( job.wind->params, ambient ), f, t ) )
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

// The drag of a body's point (airresist, spinresist, ...), as a force and a
// torque of its own (`dragForce`, `dragTorque`). Bullet applies it implicitly
// (a strong drag then cannot overshoot): the velocity the body would have after
// the step under the other forces and gravity is slowed by the drag, and the
// force that gives that change is the drag. `gravity`: the world's, and the
// body's scale of it. The body's own linear and angular damping, which Box3D
// applies in its integration, is not in the predicted velocity, so with damping
// the end speed is a little lower than the drag solved for.
// The drag of `m` on body `h` over `dt`, as the force and torque that give it
// (`dragForce`, `dragTorque`), from its state `s` and the other forces on it
// this step (`force`, `torque`, about its centre of mass): the velocity the
// body would have after the step, with gravity, slowed by applyImplicitDrag.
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
	if ( m.spinResist > 0.0f && world.inertiaWorldByHandle( h, inertia ) &&
		 b3dop::invertSymmetric3( inertia, inverse ) )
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
	for ( const auto& cp : st.compounds )
	{
		Box3DCompound& c = *cp;
		if ( !c.hasMotion || !c.motion.hasWind() || ( !wake && !world.isAwakeByHandle( c.body ) ) )
			continue;
		float f[3], t[3];
		if ( !world.computeWindByHandle( c.body, windParams( c.motion, st.ambientWind ), f, t ) )
			continue;
		world.applyForceByHandle( c.body, f, t, wake );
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
	for ( const auto& cp : st.compounds )
	{
		Box3DCompound& c = *cp;
		if ( !c.hasMotion || !c.motion.hasDrag() || c.members.empty() )
			continue;
		b3dop::BodyState s;
		if ( !world.bodyStateByHandle( c.body, s ) || !s.awake )
			continue;
		float df[3] = { 0, 0, 0 }, dtq[3] = { 0, 0, 0 };
		dragOn( world, g, dt, c.body, c.members[0].props.gravityScale, c.motion, s, c.pieceForce, c.pieceTorque, df,
				dtq );
		if ( b3dop::finite3( df ) && b3dop::finite3( dtq ) )
		{
			world.applyForceByHandle( c.body, df, dtq, false );
			noteAccelForce( st, c.body, df, dtq );
		}
	}
}

// Force DOPs and point forces onto the object's dynamic bodies, in three
// phases: the bodies' inputs are read (serial: it reads Box3D), the Force DOPs
// are evaluated (the thread-safe ones in parallel when there are many bodies),
// and the results go into Box3D (serial).
void applyToObjectBodies( Box3DSharedState& st, const SIM_Object& obj, Box3DObjectSync& os,
						  PointForceCarry::ObjectForces& of, const std::vector<PointForce>& pointForces, bool wake,
						  float dt, ForceStats& stats )
{
	const std::vector<const SIM_Force*>& forces = of.forces;
	b3dop::Box3DWorld& world = st.world;

	// Kept between calls (every object, every substep): no allocation.
	thread_local std::vector<ForceJob> jobs;
	jobs.clear();
	jobs.reserve( os.bodies.size() );
	for ( Box3DBodyMirror* e : os.bodies )
	{
		const PointForce* own = pointForces.empty() ? nullptr : findPointForce( pointForces, *e );
		// A point force that has ended: a sleeping body does not feel it go, so it
		// is woken once.
		if ( e->pointForced && !own )
		{
			e->pointForced = false;
			if ( e->handle && e->dynamic() && !e->inCompound )
				world.wakeByHandle( e->handle );
		}
		if ( !e->handle || !e->dynamic() || !e->props.enabled )
			continue;
		// The body's state is read once, and only when a Force DOP needs it.
		ForceJob job;
		job.body = e;
		// A piece of a compound (Box3DCompoundSync.h) is parked: its state is read
		// from the compound.
		const bool piece = e->inCompound;
		// Drag and wind: a compound's pieces are parked and the compound has no
		// point: its combined drag and wind are applied to it
		// (applyCompoundDrag, applyCompoundWind), not theirs.
		if ( !piece && !os.motion.empty() && !e->wholeObject )
		{
			const Box3DMotionEntry* m = findMotion( os, static_cast<GA_Offset>( e->pointOff ) );
			if ( m && m->params.hasDrag() )
				job.drag = m;
			if ( m && m->params.hasWind() )
				job.wind = m;
		}
		if ( !forces.empty() || job.drag || job.wind )
		{
			const bool read =
				piece ? compoundPieceState( st, *e, job.state ) : world.bodyStateByHandle( e->handle, job.state );
			if ( !read )
				continue;
			if ( !wake && !job.state.awake )
				continue; // Box3D would ignore the force anyway
		}
		else if ( !wake && !( piece ? compoundPieceAwake( st, *e ) : world.isAwakeByHandle( e->handle ) ) )
			continue;
		if ( own )
		{
			addPointForce( *own, job.force, job.torque );
			e->pointForced = !e->inCompound;
		}
		jobs.push_back( job );
	}
	os.pointForcedAny =
		std::any_of( os.bodies.begin(), os.bodies.end(), []( const Box3DBodyMirror* e ) { return e->pointForced; } );

	// The Force DOPs.
	if ( !forces.empty() && !jobs.empty() )
	{
		// The split is made once per frame (the resolvers copy the forces' state
		// when made, which does not change between steps).
		const bool many = jobs.size() >= minParallelForces();
		if ( many && !of.split )
		{
			splitForces( obj, forces, of.parallel, of.serial );
			of.split = true;
		}
		const std::vector<const SIM_Force*>& serial = many ? of.serial : forces;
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
		if ( !serial.empty() )
			for ( ForceJob& job : jobs )
				addForceDops( obj, world, serial, job );
	}

	// Box3D's wind, a force like the others: before the drag.
	if ( std::any_of( jobs.begin(), jobs.end(), []( const ForceJob& j ) { return j.wind != nullptr; } ) )
		addWind( world, st.ambientWind, jobs );

	// Drag, last: it works on the sum of everything else.
	if ( std::any_of( jobs.begin(), jobs.end(), []( const ForceJob& j ) { return j.drag != nullptr; } ) )
	{
		const float* g = world.settings().gravity;
		for ( ForceJob& job : jobs )
			if ( job.drag )
				addDrag( world, g, dt, job );
	}

	for ( const ForceJob& job : jobs )
	{
		float fv[3] = { static_cast<float>( job.force.x() ), static_cast<float>( job.force.y() ),
						static_cast<float>( job.force.z() ) };
		float tv[3] = { static_cast<float>( job.torque.x() ), static_cast<float>( job.torque.y() ),
						static_cast<float>( job.torque.z() ) };
		float dfv[3] = { job.dragForce.x(), job.dragForce.y(), job.dragForce.z() };
		float dtv[3] = { job.dragTorque.x(), job.dragTorque.y(), job.dragTorque.z() };
		if ( !b3dop::finite3( fv ) || !b3dop::finite3( tv ) || !b3dop::finite3( dfv ) || !b3dop::finite3( dtv ) )
		{
			++stats.nonFinite;
			continue;
		}
		const auto zero = []( const float v[3] ) { return v[0] == 0.0f && v[1] == 0.0f && v[2] == 0.0f; };
		if ( zero( fv ) && zero( tv ) && zero( dfv ) && zero( dtv ) )
			continue;
		// A piece of a compound pushes its compound, about the compound's centre.
		b3dop::BodyHandle target = job.body->handle;
		if ( job.body->inCompound )
			compoundPieceForce( st, *job.body, fv, tv, target );
		if ( !zero( fv ) || !zero( tv ) )
			world.applyForceByHandle( target, fv, tv, wake );
		// What the pieces put on their compound, for its drag.
		if ( job.body->inCompound && target != job.body->handle )
		{
			const auto c = st.compoundOf.find( job.body->handle );
			if ( c != st.compoundOf.end() )
				for ( int k = 0; k < 3; ++k )
				{
					c->second.first->pieceForce[k] += fv[k];
					c->second.first->pieceTorque[k] += tv[k];
				}
		}
		// The drag never wakes a sleeping body.
		if ( !zero( dfv ) || !zero( dtv ) )
			world.applyForceByHandle( target, dfv, dtv, false );
		// accelmax / angaccelmax take the forces out of the step's change.
		if ( !st.accelSlots.empty() )
		{
			const float f[3] = { fv[0] + dfv[0], fv[1] + dfv[1], fv[2] + dfv[2] };
			const float t[3] = { tv[0] + dtv[0], tv[1] + dtv[1], tv[2] + dtv[2] };
			noteAccelForce( st, target, f, t );
		}
		++stats.bodies;
	}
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
								PointForceCarry* carry )
{
	ForceStats stats;
	PointForceCarry::ObjectForces single; // without a carry: made for each call
	std::vector<PointForce> pointForces;
	const std::vector<PointForce> noForces;
	std::vector<SIM_Object*> cleared;
	const bool replay = carry && carry->replay;
	for ( const auto& c : st.compounds )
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
		else
		{
			readPointForces( *obj, os, pointForces );
			if ( carry && !pointForces.empty() )
				carry->byObject[obj->getObjectId()] = pointForces;
		}
		// A body whose point force just ended is still visited (to wake it).
		if ( of.forces.empty() && applied->empty() && !os.pointForcedAny && os.motion.empty() )
			continue;

		applyToObjectBodies( st, *obj, os, of, *applied, wake, dt, stats );
		if ( !replay && !pointForces.empty() && clearPointForces( *obj, pointForces ) )
			cleared.push_back( obj );
	}

	applyCompoundWind( st, wake );
	applyCompoundDrag( st, dt );
	recordClearedForces( st, cleared );
	return stats;
}

} // namespace box3dsolver
