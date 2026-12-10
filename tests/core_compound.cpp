// A compound body (several shapes on one body) as a stand-in for glued pieces:
// its mass is the pieces' sum, a beam of it does not sag the way a chain of
// weld joints can, and contactImpulsesByShape tells which piece a contact hit.
#include "TestUtil.h"
#include "core/Box3DCompound.h"
#include "core/Box3DMath.h"
#include "core/Box3DWorld.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace b3dop;

namespace
{

const float kQid[4] = { 0, 0, 0, 1 };
const float kDt = 1.0f / 60.0f;
const float kHalf = 0.25f; // pieces are cubes of 0.5, touching along x

ShapeSpec cube( float x )
{
	ShapeSpec s;
	s.type = ShapeType::Box;
	s.halfExtents[0] = s.halfExtents[1] = s.halfExtents[2] = kHalf;
	s.center[0] = x;
	return s;
}

BodyHandle staticBox( Box3DWorld& w, double x, double y, double hx, double hy )
{
	BodySettings b;
	b.type = BodySettings::Type::Static;
	const double p[3] = { x, y, 0 };
	const BodyHandle h = w.createBody( b, p, kQid );
	ShapeSpec s;
	s.type = ShapeType::Box;
	s.halfExtents[0] = static_cast<float>( hx );
	s.halfExtents[1] = static_cast<float>( hy );
	s.halfExtents[2] = 0.5f;
	w.createShape( h, b, s );
	return h;
}

JointFrame frameAt( double x, double y )
{
	JointFrame f;
	f.pos[0] = x;
	f.pos[1] = y;
	f.pos[2] = 0;
	for ( int i = 0; i < 4; ++i )
		f.rot[i] = kQid[i];
	return f;
}

double bodyY( const Box3DWorld& w, BodyHandle h )
{
	double p[3];
	float q[4];
	w.getTransformByHandle( h, p, q );
	return p[1];
}

} // namespace

int main()
{
	WorldSettings ws;
	ws.workerCount = 1;
	const int n = 12;
	const double span = ( n - 1 ) * 2.0 * kHalf; // first to last piece centre

	// ---- body settings: weighted by mass, flags from any piece ----
	{
		BodyProps a, b;
		a.linearDamping = 0.1f;
		a.gravityScale = 0.0f;
		a.enableSleep = false;
		b.linearDamping = 0.5f;
		b.gravityScale = 2.0f;
		b.fastObject = true;
		b.fixedRotation = true;
		b.contactRecycling = false;
		a.friction = 0.2f;
		b.friction = 1.0f;
		b.restitution = 0.8f;
		const BodyProps m = mergedBodyProps( { { &a, 3.0f }, { &b, 1.0f } } );
		CHECK( near( m.linearDamping, 0.2, 1e-6 ) && near( m.gravityScale, 0.5, 1e-6 ) );
		CHECK( near( m.friction, 0.4, 1e-6 ) && near( m.restitution, 0.2, 1e-6 ) );
		CHECK( m.enableSleep && m.fastObject && m.fixedRotation && !m.fastRotation && !m.contactRecycling );
		// Pieces alike keep their values to the bit.
		const BodyProps same = mergedBodyProps( { { &b, 0.3f }, { &b, 7.1f }, { &b, 1.9f } } );
		CHECK( same == b );
		// A negative threshold is the default, and is averaged as that.
		a.ccdThreshold = -1.0f;
		b.ccdThreshold = 2.0f;
		CHECK( near( mergedBodyProps( { { &a, 1.0f }, { &b, 1.0f } } ).ccdThreshold, 1.25, 1e-6 ) );
	}

	// ---- mass: the compound weighs what its pieces weigh ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		BodySettings b;
		const double p[3] = { 0, 5, 0 };
		const BodyHandle one = w.createBody( b, p, kQid );
		CHECK( w.createShape( one, b, cube( 0.0f ) ) );
		const BodyHandle all = w.createBody( b, p, kQid );
		for ( int i = 0; i < n; ++i )
			CHECK( w.createShape( all, b, cube( static_cast<float>( i ) * 2.0f * kHalf ) ) );
		CHECK( w.shapeCountByHandle( all ) == n );
		CHECK( near( w.massByHandle( all ), n * w.massByHandle( one ), 1e-3 ) );

		// Mass data set in place of the shapes' reads back as set.
		const float center[3] = { 0.1f, 0.2f, 0.3f }, diag[3] = { 5.0f, 6.0f, 7.0f }, off[3] = { 0.1f, 0.2f, 0.3f };
		w.setMassDataByHandle( all, 42.0f, center, diag, off );
		float mass = 0.0f, c2[3], d2[3], o2[3];
		CHECK( w.getMassDataByHandle( all, mass, c2, d2, o2 ) && near( mass, 42.0, 1e-6 ) );
		for ( int k = 0; k < 3; ++k )
			CHECK( near( c2[k], center[k], 1e-6 ) && near( d2[k], diag[k], 1e-6 ) && near( o2[k], off[k], 1e-6 ) );
	}

	// ---- a beam resting on two posts: compound against a chain of welds ----
	{
		double sag[2] = { 0, 0 }; // how far the middle piece sits below the ends
		for ( int compound = 0; compound < 2; ++compound )
		{
			Box3DWorld w;
			CHECK( w.create( ws ) );
			staticBox( w, 0.0, 0.5, 0.2, 0.5 );	 // post under the first piece
			staticBox( w, span, 0.5, 0.2, 0.5 ); // post under the last
			BodySettings b;
			const double y0 = 1.75; // bottom 0.25 above the posts' tops
			BodyHandle mid = 0, first = 0;
			if ( compound )
			{
				const double p[3] = { 0, y0, 0 };
				const BodyHandle h = w.createBody( b, p, kQid );
				for ( int i = 0; i < n; ++i )
					w.createShape( h, b, cube( static_cast<float>( i ) * 2.0f * kHalf ), false );
				w.applyMassFromShapes( h );
				mid = first = h;
			}
			else
			{
				std::vector<BodyHandle> hs;
				for ( int i = 0; i < n; ++i )
				{
					const double p[3] = { i * 2.0 * kHalf, y0, 0 };
					const BodyHandle h = w.createBody( b, p, kQid );
					w.createShape( h, b, cube( 0.0f ) );
					hs.push_back( h );
				}
				for ( int i = 0; i + 1 < n; ++i )
				{
					const double x = ( i + 0.5 ) * 2.0 * kHalf;
					CHECK( w.createJoint( JointType::Weld, hs[static_cast<size_t>( i )],
										  hs[static_cast<size_t>( i + 1 )], frameAt( x, y0 ), frameAt( x, y0 ),
										  Box3DWorld::defaultJointSettings( JointType::Weld ) ) != 0 );
				}
				mid = hs[n / 2];
				first = hs[0];
			}
			for ( int i = 0; i < 240; ++i )
				w.step( kDt );
			sag[compound] = bodyY( w, first ) - bodyY( w, mid );
		}
		std::printf( "beam of %d pieces on two posts, middle below the end: weld "
					 "chain %.4f, compound %.4f\n",
					 n, sag[0], sag[1] );
		// The compound is one rigid body: the middle cannot sit lower than the end.
		CHECK( std::fabs( sag[1] ) < 1e-3 );
	}

	// ---- impulses per piece: only the piece over the post is hit ----
	{
		for ( int hit = 0; hit < 3; ++hit )
		{
			Box3DWorld w;
			CHECK( w.create( ws ) );
			// A post narrower than a piece, under piece `hit` only.
			staticBox( w, hit * 2.0 * kHalf, 0.5, 0.15, 0.5 );
			BodySettings b;
			const double p[3] = { 0, 1.3, 0 }; // bottom 0.05 above the post's top
			const BodyHandle h = w.createBody( b, p, kQid );
			for ( int i = 0; i < 3; ++i )
				w.createShape( h, b, cube( static_cast<float>( i ) * 2.0f * kHalf ), false );
			w.applyMassFromShapes( h );

			std::vector<float> per;
			float total = 0.0f;
			bool found = false;
			for ( int s = 0; s < 120 && !found; ++s )
			{
				w.step( kDt );
				w.contactImpulsesByShape( h, per );
				total = 0.0f;
				for ( const float v : per )
					total += v;
				found = total > 0.0f;
			}
			CHECK( found && per.size() == 3 );
			if ( found && per.size() == 3 )
			{
				for ( int i = 0; i < 3; ++i )
					CHECK( i == hit ? per[static_cast<size_t>( i )] > 0.0f : per[static_cast<size_t>( i )] == 0.0f );
				// The per-piece impulses add up to the body's.
				CHECK( near( total, w.contactImpulseByHandle( h, nullptr, 0 ), 1e-4 * total + 1e-6 ) );
			}
		}
	}

	// ---- a hull placed in a compound: the same mass data as the equal box ----
	{
		const float hx = 0.5f, hy = 0.1f, hz = 0.1f;
		std::vector<float> pts;
		for ( int i = 0; i < 8; ++i )
		{
			pts.push_back( ( i & 1 ? hx : -hx ) );
			pts.push_back( ( i & 2 ? hy : -hy ) );
			pts.push_back( ( i & 4 ? hz : -hz ) );
		}
		// Offsets and turns (90 degrees about z, and about an oblique axis).
		struct Place
		{
			float c[3];
			float q[4];
		};
		const float s = 0.70710678f;
		const Place places[] = { { { 0.5f, 0, 0 }, { 0, 0, 0, 1 } },
								 { { 0, 0.7f, -0.2f }, { 0, 0, s, s } },
								 { { -0.3f, 0.2f, 0.4f }, { 0.3f, 0.5f, 0.2f, 0.78f } } };
		for ( const Place& pl : places )
		{
			float q[4] = { pl.q[0], pl.q[1], pl.q[2], pl.q[3] };
			sanitizeQuat( q );
			Box3DWorld w;
			CHECK( w.create( ws ) );
			BodySettings b;
			const double p[3] = { 0, 5, 0 };
			const BodyHandle hullBody = w.createBody( b, p, kQid );
			const BodyHandle viaHull = w.createBody( b, p, kQid );
			const BodyHandle viaBox = w.createBody( b, p, kQid );
			const HullId hull = w.createHull( pts.data(), 8 );
			CHECK( hull != 0 );
			CHECK( w.createHullShape( hullBody, b, hull ) );
			CHECK( w.copyShapesByHandle( hullBody, viaHull, pl.c, q ) == 1 );
			w.applyMassFromShapes( viaHull );
			// Hulls moved ahead give the same shapes.
			const BodyHandle viaBaked = w.createBody( b, p, kQid );
			BakedShapes baked;
			w.bakeShapesByHandle( hullBody, pl.c, q, baked );
			CHECK( w.copyShapesByHandle( hullBody, viaBaked, pl.c, q, &baked ) == 1 );
			baked.clear();
			w.applyMassFromShapes( viaBaked );
			float mb = 0, cb[3] = {}, ib[3] = {}, mh = 0, ch[3] = {}, ih[3] = {};
			CHECK( w.getMassDataByHandle( viaBaked, mb, cb, ib ) && w.getMassDataByHandle( viaHull, mh, ch, ih ) );
			CHECK( mb == mh );
			for ( int i = 0; i < 3; ++i )
				CHECK( cb[i] == ch[i] && ib[i] == ih[i] );
			ShapeSpec box;
			box.type = ShapeType::Box;
			box.halfExtents[0] = hx;
			box.halfExtents[1] = hy;
			box.halfExtents[2] = hz;
			for ( int i = 0; i < 3; ++i )
				box.center[i] = pl.c[i];
			for ( int i = 0; i < 4; ++i )
				box.rot[i] = q[i];
			CHECK( w.createShape( viaBox, b, box ) );
			float m0 = 0, m1 = 0, c0[3] = {}, c1[3] = {}, i0[3] = {}, i1[3] = {};
			CHECK( w.getMassDataByHandle( viaHull, m0, c0, i0 ) && w.getMassDataByHandle( viaBox, m1, c1, i1 ) );
			CHECK( near( m0, m1, 1e-4 * m1 ) );
			for ( int i = 0; i < 3; ++i )
			{
				CHECK( near( c0[i], c1[i], 1e-4 ) );
				CHECK( near( i0[i], i1[i], 1e-3 * i1[i] + 1e-6 ) );
			}
		}
	}

	// ---- a kinematic mover and a compound: hits one piece, is not slowed ----
	{
		WorldSettings flying = ws;
		flying.gravity[0] = flying.gravity[1] = flying.gravity[2] = 0.0f;
		Box3DWorld w;
		CHECK( w.create( flying ) );
		// Four pieces of a compound in a row along x, at 0, 0.5, 1 and 1.5.
		BodySettings b;
		const double origin[3] = { 0, 0, 0 };
		const BodyHandle compound = w.createBody( b, origin, kQid );
		for ( int i = 0; i < 4; ++i )
			CHECK( w.createShape( compound, b, cube( 0.5f * static_cast<float>( i ) ), false ) );
		w.applyMassFromShapes( compound );
		BodySettings kb;
		kb.type = BodySettings::Type::Kinematic;
		const double start[3] = { -2, 0, 0 };
		const BodyHandle mover = w.createBody( kb, start, kQid );
		CHECK( w.createShape( mover, kb, cube( 0.0f ) ) );
		const float v[3] = { 6, 0, 0 }, none[3] = { 0, 0, 0 };
		CHECK( w.setVelocityByHandle( mover, v, none ) );

		// The hit: the first step with an impulse is on the nearest piece alone
		// (the piece a glue hit is read from), the mover keeps its speed and pose,
		// and the compound is carried off at the mover's speed.
		int steps = 0;
		std::vector<float> impulses;
		bool hit = false;
		// The impulse events name the shape of the compound that was touched, which
		// shapeKeysByHandle places among its pieces' (creation order).
		w.enableContactImpulseEvents( true );
		std::vector<b3dop::ContactImpulse> events;
		std::vector<uint64_t> keys;
		int touched = -1;
		for ( ; steps < 120 && !hit; ++steps )
		{
			w.step( kDt );
			w.contactImpulsesByShape( compound, impulses );
			for ( const float i : impulses )
				hit = hit || i > 0.0f;
			w.getContactImpulseEvents( events );
			for ( const b3dop::ContactImpulse& ev : events )
			{
				if ( !( ev.impulse > 0.0f ) || ( ev.a != compound && ev.b != compound ) )
					continue;
				w.shapeKeysByHandle( compound, keys );
				const uint64_t shape = ev.a == compound ? ev.shapeA : ev.shapeB;
				for ( size_t k = 0; k < keys.size(); ++k )
					if ( keys[k] == shape )
						touched = static_cast<int>( k );
			}
		}
		CHECK( keys.size() == 4 );
		CHECK( touched == 0 ); // the nearest piece, as the impulses by shape say
		// contactImpulsesByShapeKey: the same impulses, for the touched shapes
		// alone, by key.
		std::vector<b3dop::ShapeImpulse> byKey;
		w.contactImpulsesByShapeKey( compound, byKey );
		std::vector<float> fromKeys( keys.size(), 0.0f );
		for ( const b3dop::ShapeImpulse& si : byKey )
			for ( size_t k = 0; k < keys.size(); ++k )
				if ( keys[k] == si.shape )
					fromKeys[k] += si.impulse;
		CHECK( !byKey.empty() && fromKeys == impulses );
		CHECK( hit && impulses.size() == 4 );
		if ( hit && impulses.size() == 4 )
		{
			std::printf( "kinematic hit on step %d: piece impulses %.2f %.2f %.2f "
						 "%.2f\n",
						 steps, impulses[0], impulses[1], impulses[2], impulses[3] );
			CHECK( impulses[0] > 0.0f );
			CHECK( impulses[1] == 0.0f && impulses[2] == 0.0f && impulses[3] == 0.0f );
		}
		for ( int i = 0; i < 30; ++i )
			++steps, w.step( kDt );
		double pm[3], pc[3];
		float qm[4] = {}, qc[4] = {}, lin[3] = {}, spin[3] = {};
		CHECK( w.getTransformByHandle( mover, pm, qm ) );
		CHECK( w.getTransformByHandle( compound, pc, qc ) );
		CHECK( w.getVelocityByHandle( mover, lin, spin ) );
		const double travelled = -2.0 + 6.0 * steps * static_cast<double>( kDt );
		std::printf( "kinematic after %d steps: x %.3f (a free run %.3f), speed "
					 "%.4f, compound x %.3f\n",
					 steps, pm[0], travelled, lin[0], pc[0] );
		CHECK( near( lin[0], 6.0, 1e-4 ) );
		CHECK( near( pm[0], travelled, 1e-3 ) );
		float compLin[3], compSpin[3];
		CHECK( w.getVelocityByHandle( compound, compLin, compSpin ) );
		CHECK( near( compLin[0], 6.0, 0.3 ) && pc[0] > 0.5 );
		// Pushed on its axis: the contact's corners leave a little sideways speed.
		CHECK( std::fabs( compLin[1] ) < 1.0f && std::fabs( compLin[2] ) < 1.0f );
		(void)compSpin;
	}

	// ---- contactImpulseByHandle: contacts the caller ignores are left out ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		staticBox( w, 0.0, -0.5, 5.0, 0.5 );
		BodySettings b;
		const double pa[3] = { 0, 0.26, 0 }, pb[3] = { 0, 0.77, 0 };
		const BodyHandle lower = w.createBody( b, pa, kQid );
		CHECK( w.createShape( lower, b, cube( 0.0f ) ) );
		const BodyHandle upper = w.createBody( b, pb, kQid );
		CHECK( w.createShape( upper, b, cube( 0.0f ) ) );
		for ( int i = 0; i < 60; ++i )
			w.step( kDt );
		// The lower cube presses on the ground and carries the upper one.
		const float all = w.contactImpulseByHandle( lower, nullptr, 0 );
		const std::function<bool( BodyHandle )> notUpper = [upper]( BodyHandle h ) { return h == upper; };
		const std::function<bool( BodyHandle )> everything = []( BodyHandle ) { return true; };
		const float ground = w.contactImpulseByHandle( lower, nullptr, 0, &notUpper );
		CHECK( all > 0.0f && ground > 0.0f && ground < all );
		// Skipping the upper cube by handle comes to the same.
		CHECK( near( ground, w.contactImpulseByHandle( lower, &upper, 1 ), 1e-5 * all ) );
		CHECK( w.contactImpulseByHandle( lower, nullptr, 0, &everything ) == 0.0f );
	}

	// ---- the impulse events add up, body by body, to contactImpulseByHandle
	// for the awake bodies (what the Glue's hits read; a body asleep has no
	// events, and the Glue gives it no hits) ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		w.enableContactImpulseEvents( true );
		staticBox( w, 0.0, -0.5, 5.0, 0.5 );
		BodySettings b;
		std::vector<BodyHandle> bodies;
		// A leaning stack and a pair side by side: resting, pressed and sliding
		// contacts between the bodies and with the ground.
		const double at[5][3] = {
			{ 0, 0.26, 0 }, { 0.1, 0.77, 0 }, { 0.15, 1.28, 0.05 }, { 2, 0.26, 0.4 }, { 2.45, 0.26, 0.4 } };
		for ( const auto& p : at )
		{
			const BodyHandle h = w.createBody( b, p, kQid );
			CHECK( w.createShape( h, b, cube( 0.0f ) ) );
			bodies.push_back( h );
		}
		for ( int i = 0; i < 40; ++i )
			w.step( kDt );
		std::vector<ContactImpulse> events;
		w.getContactImpulseEvents( events );
		CHECK( !events.empty() );
		// The same events one record per body pair: fewer records, the same sums.
		std::vector<ContactImpulseSum> sums;
		w.getContactImpulseSums( sums );
		CHECK( !sums.empty() && sums.size() < events.size() );
		int awake = 0;
		bool agree = true;
		for ( const BodyHandle h : bodies )
		{
			double fromEvents = 0.0, fromSums = 0.0;
			for ( const ContactImpulse& e : events )
				if ( e.a == h || e.b == h )
					fromEvents += e.impulse;
			for ( const ContactImpulseSum& e : sums )
				if ( e.a == h || e.b == h )
					fromSums += e.impulse;
			agree = agree && near( fromSums, fromEvents, 1e-5 * ( fromEvents + 1e-9 ) );
			if ( w.isAwakeByHandle( h ) )
			{
				++awake;
				const double perBody = w.contactImpulseByHandle( h, nullptr, 0 );
				agree = agree && perBody > 0.0 && near( fromEvents, perBody, 1e-4 * perBody );
			}
			else
			{
				agree = agree && fromEvents == 0.0;
			}
		}
		CHECK( awake >= 2 && agree );
	}

	// ---- contactImpulsesByShape: contacts the caller ignores are left out ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		staticBox( w, 0.0, -0.5, 5.0, 0.5 );
		BodySettings b;
		const double pLow[3] = { 0, 0.26, 0 }, pHigh[3] = { 0, 0.77, 0 };
		const BodyHandle lower = w.createBody( b, pLow, kQid );
		CHECK( w.createShape( lower, b, cube( 0.0f ) ) );
		const BodyHandle upper = w.createBody( b, pHigh, kQid );
		CHECK( w.createShape( upper, b, cube( 0.0f ) ) );
		for ( int i = 0; i < 60; ++i )
			w.step( kDt );
		std::vector<float> all, groundOnly, none;
		w.contactImpulsesByShape( lower, all );
		const std::function<bool( BodyHandle )> notUpper = [upper]( BodyHandle h ) { return h == upper; };
		const std::function<bool( BodyHandle )> everything = []( BodyHandle ) { return true; };
		w.contactImpulsesByShape( lower, groundOnly, &notUpper );
		w.contactImpulsesByShape( lower, none, &everything );
		CHECK( all.size() == 1 && groundOnly.size() == 1 && none.size() == 1 );
		CHECK( all[0] > 0.0f && groundOnly[0] > 0.0f && groundOnly[0] < all[0] );
		CHECK( none[0] == 0.0f );
		std::vector<b3dop::ShapeImpulse> keyed, keyedNone;
		w.contactImpulsesByShapeKey( lower, keyed, &notUpper );
		w.contactImpulsesByShapeKey( lower, keyedNone, &everything );
		float keyedSum = 0.0f;
		for ( const b3dop::ShapeImpulse& si : keyed )
			keyedSum += si.impulse;
		CHECK( keyedNone.empty() && keyedSum == groundOnly[0] );
	}

	// ---- copying the shapes of two bodies onto a third (a compound) ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		BodySettings b;
		const double pa[3] = { 0, 5, 0 }, pb[3] = { 0.5, 5, 0 };
		const BodyHandle a = w.createBody( b, pa, kQid );
		const BodyHandle bb = w.createBody( b, pb, kQid );
		CHECK( w.createShape( a, b, cube( 0.0f ) ) );
		// The second piece: a box and a sphere on it, denser than the first.
		BodySettings dense = b;
		dense.props.density = 3.0f;
		CHECK( w.createShape( bb, dense, cube( 0.0f ) ) );
		ShapeSpec ball;
		ball.type = ShapeType::Sphere;
		ball.radius = 0.2f;
		ball.center[1] = 0.45f;
		CHECK( w.createShape( bb, dense, ball ) );

		const BodyHandle all = w.createBody( b, pa, kQid );
		const float none[3] = { 0, 0, 0 }, shift[3] = { 0.5f, 0, 0 };
		CHECK( w.copyShapesByHandle( a, all, none, kQid ) == 1 );
		CHECK( w.copyShapesByHandle( bb, all, shift, kQid ) == 2 );
		CHECK( w.shapeCountByHandle( all ) == 3 );
		w.applyMassFromShapes( all );
		// Masses add, and the centre is between the pieces' centres.
		CHECK(
			near( w.massByHandle( all ), w.massByHandle( a ) + w.massByHandle( bb ), 1e-4 * w.massByHandle( all ) ) );
		float m = 0, c[3] = {}, in[3] = {}, off[3] = {};
		CHECK( w.getMassDataByHandle( all, m, c, in, off ) );

		// Box3D's inertia of the compound agrees with merging the two pieces.
		auto piece = [&]( BodyHandle h, double x, double y ) {
			RigidPiece p;
			float mm = 0, cc[3] = {}, ii[3] = {}, oo[3] = {};
			CHECK( w.getMassDataByHandle( h, mm, cc, ii, oo ) );
			p.mass = mm;
			p.pos[0] = x + cc[0];
			p.pos[1] = y + cc[1];
			for ( int i = 0; i < 3; ++i )
			{
				p.inertia[i] = ii[i];
				p.inertiaOff[i] = oo[i];
			}
			return p;
		};
		const MergedBody merged = mergePieces( { piece( a, 0.0, 5.0 ), piece( bb, 0.5, 5.0 ) } );
		CHECK( merged.ok && near( merged.mass, m, 1e-4 * m ) );
		CHECK( near( merged.com[0], c[0], 1e-4 ) && near( merged.com[1] - 5.0, c[1], 1e-4 ) );
		CHECK( near( merged.inertia[0], in[0], 1e-3 * in[0] ) && near( merged.inertia[4], in[1], 1e-3 * in[1] ) &&
			   near( merged.inertia[8], in[2], 1e-3 * in[2] ) );

		// Shapes of another kind refuse the copy: a static body's mesh.
		BodySettings st;
		st.type = BodySettings::Type::Static;
		const BodyHandle ground = w.createBody( st, pa, kQid );
		const float tri[9] = { 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		const int32_t idx[3] = { 0, 1, 2 };
		CHECK( w.createMeshShape( ground, st, tri, 3, idx, 1 ) );
		CHECK( w.copyShapesByHandle( ground, all, none, kQid ) == -1 );
		CHECK( w.copyShapesByHandle( a, a, none, kQid ) == -1 );
	}

	// ---- taking pieces out of a compound: the shapes that stay keep their
	// order, and the rest moves on as one rigid body ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		BodySettings b;
		const double p[3] = { 0, 5, 0 };
		const BodyHandle h = w.createBody( b, p, kQid );
		for ( int i = 0; i < 3; ++i )
			CHECK( w.createShape( h, b, cube( static_cast<float>( i ) * 2.0f * kHalf ) ) );
		float m3 = 0, c[3] = {}, in[3] = {};
		CHECK( w.getMassDataByHandle( h, m3, c, in ) );
		// The middle one goes: two pieces left, centre between 0 and 1.
		CHECK( w.destroyShapeRangesByHandle( h, { { 1, 1 } } ) == 1 );
		w.applyMassFromShapes( h );
		float m2 = 0;
		CHECK( w.shapeCountByHandle( h ) == 2 && w.getMassDataByHandle( h, m2, c, in ) );
		CHECK( near( m2, m3 * 2.0f / 3.0f, 1e-4 * m3 ) && near( c[0], 0.5, 1e-4 ) );
		// Then the first of those (position 0): what stays is the piece at x = 1.
		CHECK( w.destroyShapeRangesByHandle( h, { { 0, 1 } } ) == 1 );
		w.applyMassFromShapes( h );
		CHECK( w.shapeCountByHandle( h ) == 1 && w.getMassDataByHandle( h, m2, c, in ) );
		CHECK( near( c[0], 1.0, 1e-4 ) );
		// Out of range and an empty list destroy nothing.
		CHECK( w.destroyShapeRangesByHandle( h, { { 5, 2 }, { -3, 2 } } ) == 0 );
		CHECK( w.destroyShapeRangesByHandle( h, {} ) == 0 && w.destroyShapeRangesByHandle( 0, { { 0, 1 } } ) == 0 );
	}
	{
		// Three cubes moving as one rigid body; one leaves. The others still move
		// as that body, with v + w x (new centre - old centre).
		const float m = 2.0f, I = m * 0.5f / 12.0f;
		std::vector<RigidPiece> three( 3 );
		for ( size_t i = 0; i < 3; ++i )
		{
			three[i].pos[0] = ( static_cast<double>( i ) - 1.0 ) * 0.5;
			three[i].mass = m;
			three[i].inertia[0] = three[i].inertia[1] = three[i].inertia[2] = I;
		}
		three[2].lin[1] = 3.0f;
		three[0].lin[2] = -1.0f;
		const MergedBody whole = mergePieces( three );
		CHECK( whole.ok );
		for ( RigidPiece& p : three )
			pieceVelocity( whole, p.pos, p.lin, p.ang );
		const MergedBody rest = mergePieces( { three[0], three[2] } );
		CHECK( rest.ok );
		float lin[3] = {}, ang[3] = {};
		pieceVelocity( whole, rest.com, lin, ang );
		for ( int i = 0; i < 3; ++i )
		{
			CHECK( near( rest.lin[i], lin[i], 1e-4 ) );
			CHECK( near( rest.ang[i], whole.ang[i], 1e-4 ) );
		}
	}

	// ---- components of the glue graph ----
	{
		auto bond = []( int a, int b ) {
			GlueBond g;
			g.a = a;
			g.b = b;
			return g;
		};
		std::vector<GlueBond> bonds = { bond( 0, 1 ), bond( 1, 2 ), bond( 4, 5 ),
										bond( 2, 99 ) }; // the last is out of range
		GlueComponents c = glueComponents( 6, bonds );
		CHECK( c.count == 3 && c.of.size() == 6 );
		CHECK( c.of[0] == 0 && c.of[1] == 0 && c.of[2] == 0 && c.of[3] == 1 && c.of[4] == 2 && c.of[5] == 2 );
		CHECK( c.size == std::vector<int>( { 3, 1, 2 } ) );
		// The same groups and numbers whatever the order of the bonds.
		std::vector<GlueBond> reversed( bonds.rbegin(), bonds.rend() );
		const GlueComponents d = glueComponents( 6, reversed );
		CHECK( d.of == c.of && d.count == c.count && d.size == c.size );
		CHECK( glueComponents( 0, {} ).count == 0 );
	}

	// ---- group numbers that stay while the groups change ----
	{
		int last = 0;
		// Two groups and a node alone.
		const std::vector<int> first = stableGroupNumbers( { 0, 0, 0, 0, 1, 1, 2 }, std::vector<int>( 7, 0 ), last );
		CHECK( first == std::vector<int>( { 1, 1, 1, 1, 2, 2, 0 } ) && last == 2 );
		// The first splits 1 + 3: the larger part keeps the number, the node alone
		// has none, and the second keeps its own though its component moved.
		const std::vector<int> split = stableGroupNumbers( { 0, 1, 1, 1, 2, 2, 3 }, first, last );
		CHECK( split == std::vector<int>( { 0, 1, 1, 1, 2, 2, 0 } ) && last == 2 );
		// A split into two pairs: one keeps the number, the other gets a new one.
		const std::vector<int> halves = stableGroupNumbers( { 0, 0, 1, 1, 2, 2, 3 }, first, last );
		CHECK( halves == std::vector<int>( { 1, 1, 3, 3, 2, 2, 0 } ) && last == 3 );
		// Groups that join take the number of the larger one.
		const std::vector<int> joined = stableGroupNumbers( { 0, 0, 0, 0, 0, 0, 1 }, first, last );
		CHECK( joined == std::vector<int>( { 1, 1, 1, 1, 1, 1, 0 } ) && last == 3 );
	}

	// ---- bodies with one no-collide number pass through each other ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		const BodyHandle floor = staticBox( w, 0, -0.5, 10, 0.5 );
		BodySettings b;
		const auto drop = [&]( double x, double y ) {
			const double p[3] = { x, y, 0 };
			const BodyHandle h = w.createBody( b, p, kQid );
			CHECK( w.createShape( h, b, cube( 0.0f ) ) );
			return h;
		};
		const auto run = [&]( int steps ) {
			for ( int i = 0; i < steps; ++i )
				w.step( kDt );
		};
		const BodyHandle under = drop( 0, 0.25 ), over = drop( 0, 0.76 );
		const BodyHandle otherUnder = drop( 3, 0.25 ), otherOver = drop( 3, 0.76 );
		w.setNoCollideGroups( { { under, 1 }, { over, 1 }, { otherUnder, 1 }, { otherOver, 2 } } );
		CHECK( w.noCollideBodyCount() == 4 && w.noCollideGroupByHandle( over ) == 1 );
		run( 60 );
		CHECK( near( bodyY( w, over ), 0.25, 0.02 ) ); // through it, onto the floor
		CHECK( near( bodyY( w, otherOver ), 0.75, 0.02 ) );

		// Changing numbers leaves the contacts with other bodies alone: no touch
		// with the floor ends or begins.
		const auto floorEvents = [&] {
			std::vector<TouchEvent> events;
			w.getTouchEvents( events, false );
			return std::count_if( events.begin(), events.end(),
								  [&]( const TouchEvent& t ) { return t.a == floor || t.b == floor; } );
		};
		const BodyHandle left = drop( -5, 0.25 ), right = drop( -5.52, 0.25 );
		w.setNoCollideGroups(
			{ { under, 1 }, { over, 1 }, { otherUnder, 1 }, { otherOver, 2 }, { left, 3 }, { right, 3 } } );
		run( 20 );
		w.setNoCollideGroups( { { under, 1 }, { over, 1 }, { otherUnder, 1 }, { otherOver, 2 } } );
		run( 1 );
		CHECK( floorEvents() == 0 );

		// A resting contact goes when the two get the same number...
		w.setNoCollideGroups( { { under, 1 }, { over, 1 }, { otherUnder, 1 }, { otherOver, 1 } } );
		run( 60 );
		CHECK( near( bodyY( w, otherOver ), 0.25, 0.02 ) );
		// ...and one starts when they no longer have it, without anything moving
		// them: the overlapping pair is pushed apart.
		w.setNoCollideGroups( { { under, 1 } } );
		CHECK( w.noCollideBodyCount() == 1 && w.noCollideGroupByHandle( over ) == 0 );
		w.wakeByHandle( over );
		w.wakeByHandle( under );
		run( 120 );
		double pa[3], pb[3];
		float rot[4];
		CHECK( w.getTransformByHandle( under, pa, rot ) && w.getTransformByHandle( over, pb, rot ) );
		CHECK( std::hypot( pa[0] - pb[0], pa[1] - pb[1], pa[2] - pb[2] ) > 0.45 );

		// A destroyed body's index, used again, has no number.
		w.setNoCollideGroups( { { under, 1 } } );
		w.destroyBody( under );
		const BodyHandle reused = drop( 6, 2 );
		CHECK( w.noCollideGroupByHandle( reused ) == 0 );
		w.setNoCollideGroups( {} );
		CHECK( w.noCollideBodyCount() == 0 );
		CHECK( floor != 0 );

		// Updating some bodies keeps the others' numbers: a resting pair that gets
		// one number passes through, and a body at a destroyed body's index takes
		// its place in the list.
		const BodyHandle low = drop( 9, 0.25 ), high = drop( 9, 0.76 );
		w.setNoCollideGroups( { { otherUnder, 4 }, { otherOver, 4 }, { over, 5 } } );
		w.updateNoCollideGroups( { { low, 6 } } );
		CHECK( w.noCollideBodyCount() == 4 && w.noCollideGroupByHandle( otherOver ) == 4 );
		run( 30 );
		w.updateNoCollideGroups( { { high, 6 }, { over, 0 } } ); // 0 is skipped
		CHECK( w.noCollideGroupByHandle( high ) == 6 && w.noCollideGroupByHandle( over ) == 5 );
		w.wakeByHandle( high );
		run( 60 );
		CHECK( near( bodyY( w, high ), 0.25, 0.02 ) );
		w.destroyBody( low );
		const BodyHandle again = drop( 12, 2 );
		CHECK( bodySlot( again ) == bodySlot( low ) );
		w.updateNoCollideGroups( { { again, 7 } } );
		CHECK( w.noCollideBodyCount() == 5 ); // in low's place, not added
		CHECK( w.noCollideGroupByHandle( again ) == 7 && w.noCollideGroupByHandle( high ) == 6 );
		// A body listed twice ends with its last number and keeps one place in the
		// list, whether that number is the one it had or a new one.
		w.updateNoCollideGroups( { { high, 8 }, { high, 6 } } );
		CHECK( w.noCollideGroupByHandle( high ) == 6 && w.noCollideBodyCount() == 5 );
		w.updateNoCollideGroups( { { again, 9 }, { again, 10 } } );
		CHECK( w.noCollideGroupByHandle( again ) == 10 && w.noCollideBodyCount() == 5 );
	}

	// ---- many groups: 2500 chains of 4 pieces, numbered interleaved so that a
	// group's nodes are far apart, bonds in reverse order ----
	{
		const int groups = 2500, per = 4;
		std::vector<GlueBond> bonds;
		for ( int k = per - 2; k >= 0; --k )
			for ( int g = groups - 1; g >= 0; --g )
			{
				GlueBond bond;
				bond.a = g + ( k + 1 ) * groups;
				bond.b = g + k * groups;
				bonds.push_back( bond );
			}
		const auto t0 = std::chrono::steady_clock::now();
		const GlueComponents c = glueComponents( static_cast<size_t>( groups ) * static_cast<size_t>( per ), bonds );
		const double componentsMs =
			std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t0 ).count();
		CHECK( c.count == groups );
		bool sizesOk = c.size.size() == static_cast<size_t>( groups );
		for ( const int nodes : c.size )
			sizesOk = sizesOk && nodes == per;
		CHECK( sizesOk );
		// The members of a group share its number (counted in order of each
		// group's first node, which is node g), and no other group has it.
		bool membersOk = true;
		for ( int g = 0; g < groups; ++g )
			for ( int k = 0; k < per; ++k )
				membersOk = membersOk && c.of[static_cast<size_t>( g + k * groups )] == g;
		CHECK( membersOk );

		// Each group merged into one body: the mass is the sum, the centre the
		// mean, and every group is its own (here on a row y = g).
		const auto t1 = std::chrono::steady_clock::now();
		bool mergedOk = true;
		for ( int g = 0; g < groups; ++g )
		{
			std::vector<RigidPiece> pieces( per );
			for ( int k = 0; k < per; ++k )
			{
				pieces[static_cast<size_t>( k )].pos[0] = k;
				pieces[static_cast<size_t>( k )].pos[1] = g;
				pieces[static_cast<size_t>( k )].mass = 2.0f;
				for ( float& moment : pieces[static_cast<size_t>( k )].inertia )
					moment = 1.0f;
			}
			const MergedBody body = mergePieces( pieces );
			mergedOk = mergedOk && body.ok && near( body.mass, 8.0, 1e-4 ) && near( body.com[0], 1.5, 1e-6 ) &&
					   near( body.com[1], g, 1e-6 );
		}
		const double mergeMs =
			std::chrono::duration<double, std::milli>( std::chrono::steady_clock::now() - t1 ).count();
		CHECK( mergedOk );
		std::printf( "%d groups of %d: components %.3f ms, merging every group "
					 "%.3f ms\n",
					 groups, per, componentsMs, mergeMs );
		// Far inside what a frame can spare (these were about a millisecond or less
		// each): a quadratic search over the groups would be seconds.
		CHECK( componentsMs < 250.0 && mergeMs < 250.0 );
	}

	// ---- merging pieces keeps their momentum ----
	{
		// Two cubes of side 0.5 and mass 2 side by side; the right one moves up at
		// 2. About the centre (0, 0, 0): v = (0, 1, 0), and L = 0.5 m about z over
		// I = 0.2083 m gives w = 2.4, so the pieces end up at 0.4 and 1.6.
		const float m = 2.0f, I = m * 0.5f / 12.0f;
		std::vector<RigidPiece> pieces( 2 );
		pieces[0].pos[0] = -0.25;
		pieces[1].pos[0] = 0.25;
		for ( RigidPiece& p : pieces )
		{
			p.mass = m;
			p.inertia[0] = p.inertia[1] = p.inertia[2] = I;
		}
		pieces[1].lin[1] = 2.0f;
		const MergedBody body = mergePieces( pieces );
		CHECK( body.ok && near( body.mass, 4.0, 1e-5 ) );
		CHECK( near( body.com[0], 0.0 ) && near( body.lin[1], 1.0, 1e-5 ) && near( body.ang[2], 2.4, 1e-4 ) &&
			   near( body.ang[0], 0.0, 1e-6 ) );
		float lin[3] = {}, ang[3] = {};
		pieceVelocity( body, pieces[0].pos, lin, ang );
		CHECK( near( lin[1], 0.4, 1e-4 ) && near( ang[2], 2.4, 1e-4 ) );
		pieceVelocity( body, pieces[1].pos, lin, ang );
		CHECK( near( lin[1], 1.6, 1e-4 ) );
		// Merging the pieces again as they now move gives the same body.
		for ( RigidPiece& p : pieces )
			pieceVelocity( body, p.pos, p.lin, p.ang );
		const MergedBody again = mergePieces( pieces );
		CHECK( again.ok && near( again.lin[1], 1.0, 1e-5 ) && near( again.ang[2], 2.4, 1e-4 ) );

		// Pieces that already move as one rigid body keep that motion: v =
		// (1, 2, 3), w = (0, 0, 1) about the centre.
		std::vector<RigidPiece> rigid = pieces;
		rigid[0].lin[0] = rigid[1].lin[0] = 1.0f;
		rigid[0].lin[1] = 1.75f;
		rigid[1].lin[1] = 2.25f;
		rigid[0].lin[2] = rigid[1].lin[2] = 3.0f;
		for ( RigidPiece& p : rigid )
			p.ang[0] = p.ang[1] = 0.0f, p.ang[2] = 1.0f;
		const MergedBody same = mergePieces( rigid );
		CHECK( same.ok && near( same.lin[0], 1.0, 1e-5 ) && near( same.lin[1], 2.0, 1e-5 ) &&
			   near( same.lin[2], 3.0, 1e-5 ) && near( same.ang[2], 1.0, 1e-5 ) );

		// Rotated pieces: the same two cubes turned 90 degrees about x give the
		// same inertia for cubes, so the answer does not change.
		std::vector<RigidPiece> turned( 2 );
		for ( size_t i = 0; i < 2; ++i )
		{
			turned[i].pos[0] = pieces[i].pos[0];
			turned[i].mass = pieces[i].mass;
			turned[i].inertia[0] = turned[i].inertia[1] = turned[i].inertia[2] = pieces[i].inertia[0];
			turned[i].rot[0] = turned[i].rot[3] = 0.70710678f;
		}
		turned[1].lin[1] = 2.0f;
		const MergedBody t = mergePieces( turned );
		CHECK( t.ok && near( t.ang[2], 2.4, 1e-4 ) );

		// Unusable input: no pieces, no mass.
		CHECK( !mergePieces( {} ).ok );
		pieces[0].mass = 0.0f;
		CHECK( !mergePieces( pieces ).ok );
	}

	// ---- how a compound reads and takes velocity and force (no gravity) ----
	{
		WorldSettings zero = ws;
		zero.gravity[0] = zero.gravity[1] = zero.gravity[2] = 0.0f;
		Box3DWorld w;
		CHECK( w.create( zero ) );
		BodySettings b;
		// Two cubes side by side: the centre of mass is half a cube from the
		// origin.
		auto pair = [&]( double y ) {
			const double p[3] = { 0, y, 0 };
			const BodyHandle h = w.createBody( b, p, kQid );
			CHECK( w.createShape( h, b, cube( 0.0f ), false ) );
			CHECK( w.createShape( h, b, cube( 2.0f * kHalf ), false ) );
			w.applyMassFromShapes( h );
			return h;
		};

		// Angular velocity turns the body about its centre of mass: the origin,
		// half a cube from it, swings round it, and the centre stays where it was.
		const BodyHandle spun = pair( 0.0 );
		const float none[3] = { 0, 0, 0 }, spin[3] = { 0, 0, 2.0f };
		CHECK( w.setVelocityByHandle( spun, none, spin ) );
		w.step( kDt );
		double pos[3];
		float rot[4] = {}, lin[3] = {}, ang[3] = {};
		CHECK( w.getTransformByHandle( spun, pos, rot ) );
		const double theta = 2.0 * kDt;
		CHECK( near( pos[1], -kHalf * std::sin( theta ), 2e-4 ) );
		CHECK( near( pos[0], kHalf - kHalf * std::cos( theta ), 2e-4 ) );
		CHECK( w.getVelocityByHandle( spun, lin, ang ) );
		CHECK( near( lin[0], 0.0, 1e-3 ) && near( lin[1], 0.0, 1e-3 ) );

		// The linear velocity is the centre's, so a spin-free body moves its origin
		// at the same speed.
		const BodyHandle slid = pair( 10.0 );
		const float push[3] = { 1.0f, 0, 0 };
		CHECK( w.setVelocityByHandle( slid, push, none ) );
		w.step( kDt );
		CHECK( w.getTransformByHandle( slid, pos, rot ) );
		CHECK( near( pos[0], kDt, 1e-4 ) );

		// Forces add up within a step: two calls move a body twice as fast as one.
		const BodyHandle once = pair( 20.0 ), twice = pair( 30.0 );
		const float up[3] = { 0, 50.0f, 0 };
		w.applyForceByHandle( once, up, none, false );
		w.applyForceByHandle( twice, up, none, false );
		w.applyForceByHandle( twice, up, none, false );
		w.step( kDt );
		float v1[3], v2[3];
		CHECK( w.getVelocityByHandle( once, v1, ang ) && w.getVelocityByHandle( twice, v2, ang ) );
		CHECK( v1[1] > 1e-3f && near( v2[1], 2.0 * v1[1], 1e-3 * v1[1] ) );
	}

	// ---- a disabled (parked) body's joints: enabling one piece leaves it free
	// ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		BodySettings b;
		const double pa[3] = { 0, 5, 0 }, pb[3] = { 1, 5, 0 };
		const BodyHandle a = w.createBody( b, pa, kQid );
		const BodyHandle bb = w.createBody( b, pb, kQid );
		CHECK( w.createShape( a, b, cube( 0.0f ) ) );
		CHECK( w.createShape( bb, b, cube( 0.0f ) ) );
		CHECK( w.createJoint( JointType::Weld, a, bb, frameAt( 0.5, 5 ), frameAt( 0.5, 5 ),
							  Box3DWorld::defaultJointSettings( JointType::Weld ) ) != 0 );
		w.setEnabledByHandle( a, false );
		w.setEnabledByHandle( bb, false );
		for ( int i = 0; i < 30; ++i )
			w.step( kDt );
		// Parked: nothing moves.
		CHECK( near( bodyY( w, a ), 5.0, 1e-4 ) && near( bodyY( w, bb ), 5.0, 1e-4 ) );
		// One enabled again: it falls as a free body, not held by the weld.
		w.setEnabledByHandle( a, true );
		for ( int i = 0; i < 30; ++i )
			w.step( kDt );
		const double fall = 0.5 * 9.80665 * 0.5 * 0.5; // after half a second
		CHECK( near( 5.0 - bodyY( w, a ), fall, 0.1 * fall ) );
		CHECK( near( bodyY( w, bb ), 5.0, 1e-4 ) );
	}

	// ---- collideMarked: the contacts of marked bodies before the step, with how
	// fast they close (Glue's hits) ----
	{
		Box3DWorld w;
		CHECK( w.create( ws ) );
		staticBox( w, 0, -0.5, 5, 0.5 ); // ground, top at y 0
		BodySettings b;
		const double at[3] = { 0, kHalf, 0 };
		const BodyHandle resting = w.createBody( b, at, kQid );
		CHECK( w.createShape( resting, b, cube( 0.0f ) ) );
		for ( int i = 0; i < 10; ++i ) // settled, not yet asleep
			w.step( kDt );
		CHECK( w.isAwakeByHandle( resting ) );
		w.setPreCollideByHandle( resting, true );
		// A cube made just above the ground (within Box3D's speculative distance),
		// falling: no step has seen it yet.
		const double above[3] = { 2, kHalf + 0.01, 0 };
		const BodyHandle falling = w.createBody( b, above, kQid );
		CHECK( w.createShape( falling, b, cube( 0.0f ) ) );
		const float down[3] = { 0, -3, 0 }, still[3] = { 0, 0, 0 };
		CHECK( w.setVelocityByHandle( falling, down, still ) );
		w.collideMarked( kDt );
		const double g = 9.80665 * kDt;
		std::vector<ClosingPoint> points;
		// Resting: the ground closes on it at one frame of gravity.
		CHECK( w.closingPointsByHandle( resting, kDt, points ) >= 4 );
		for ( const ClosingPoint& p : points )
			CHECK( near( p.approach, g, 0.02 * g ) && p.normal[1] < -0.99f && p.other != resting );
		// Not marked: its new contact was made but not updated.
		points.clear();
		CHECK( w.closingPointsByHandle( falling, kDt, points ) == 0 );
		w.setPreCollideByHandle( falling, true );
		w.collideMarked( kDt );
		CHECK( w.closingPointsByHandle( falling, kDt, points ) >= 4 );
		for ( const ClosingPoint& p : points )
			CHECK( near( p.approach, 3.0 + g, 1e-3 ) && near( p.separation, 0.01, 2e-3 ) );
		// The steps keep the contacts: the cube lands as one never marked does.
		const double twin[3] = { -2, kHalf + 0.01, 0 };
		const BodyHandle plain = w.createBody( b, twin, kQid );
		CHECK( w.createShape( plain, b, cube( 0.0f ) ) );
		CHECK( w.setVelocityByHandle( plain, down, still ) );
		for ( int i = 0; i < 10; ++i )
		{
			w.collideMarked( kDt );
			w.step( kDt );
		}
		CHECK( near( bodyY( w, falling ), bodyY( w, plain ), 1e-4 ) );
		CHECK( near( bodyY( w, falling ), kHalf, 0.01 ) );
	}

	// ---- collideMarked looks ahead a time step: a fast cube that reaches a
	// marked one within it is in its closing points before the step; the step
	// then lets it sink into the marked cube as an unmarked one would ----
	{
		const float frame = 1.0f / 24.0f;
		Box3DWorld w;
		CHECK( w.create( ws ) );
		staticBox( w, 0, -0.5, 5, 0.5 );
		BodySettings b;
		const double at[3] = { 0, kHalf, 0 };
		const BodyHandle resting = w.createBody( b, at, kQid );
		CHECK( w.createShape( resting, b, cube( 0.0f ) ) );
		for ( int i = 0; i < 5; ++i )
			w.step( frame );
		w.setPreCollideByHandle( resting, true );
		// 0.3 above its top, falling at 12 m/s: 0.5 a frame.
		const double above[3] = { 0, 3 * kHalf + 0.3, 0 };
		const BodyHandle fast = w.createBody( b, above, kQid );
		CHECK( w.createShape( fast, b, cube( 0.0f ) ) );
		const float down[3] = { 0, -12, 0 }, still[3] = { 0, 0, 0 };
		CHECK( w.setVelocityByHandle( fast, down, still ) );
		w.collideMarked( frame );
		std::vector<ClosingPoint> points;
		int fromFast = 0;
		w.closingPointsByHandle( resting, frame, points );
		for ( const ClosingPoint& p : points )
			if ( p.other == fast )
			{
				++fromFast;
				CHECK( near( p.separation, 0.3, 0.02 ) && p.normal[1] > 0.99f );
				CHECK( near( p.approach, 12.0, 0.01 ) && p.separation < p.approach * frame );
				// each body's own point: the fast cube's is where it is now
				CHECK( near( p.otherPos[1] - p.pos[1], 0.3, 0.02 ) );
			}
		CHECK( fromFast >= 4 );
		w.step( frame );
		CHECK( bodyY( w, fast ) < 3 * kHalf - 0.1 );
	}

	// ---- a marked body bounces as high as an unmarked one: the look-ahead
	// leaves the step's contacts as they would be ----
	{
		const float frame = 1.0f / 24.0f;
		double peak[2] = { 0, 0 };
		for ( int marked = 0; marked < 2; ++marked )
		{
			Box3DWorld w;
			CHECK( w.create( ws ) );
			staticBox( w, 0, -0.5, 5, 0.5 );
			BodySettings b;
			b.props.restitution = 0.65f;
			const double at[3] = { 0, kHalf + 2.0, 0 };
			const BodyHandle box = w.createBody( b, at, kQid );
			CHECK( w.createShape( box, b, cube( 0.0f ) ) );
			w.setPreCollideByHandle( box, marked != 0 );
			bool rising = false;
			double last = bodyY( w, box );
			for ( int i = 0; i < 48; ++i )
			{
				w.collideMarked( frame );
				w.step( frame );
				const double y = bodyY( w, box );
				rising = rising || y > last + 1e-5;
				if ( rising )
					peak[marked] = std::max( peak[marked], y - kHalf );
				last = y;
			}
		}
		CHECK( peak[0] > 0.5 && near( peak[1], peak[0], 1e-3 * peak[0] ) );
	}

	// ---- glancing hits past a marked body: a fast cube passing 0.02 beside
	// it, and one clipping its top edge, move as they do when it is unmarked
	// (the look-ahead's longer reach stops nothing) ----
	{
		const float frame = 1.0f / 24.0f;
		// Beside: the gap along z. Clipping: 0.05 into its top edge along y and z.
		const double offsets[2][2] = { { kHalf, 2 * kHalf + 0.02 }, { 3 * kHalf - 0.05, 2 * kHalf - 0.05 } };
		for ( int c = 0; c < 2; ++c )
		{
			double pos[2][3] = {}, restY[2] = {};
			float vel[2][3] = {};
			for ( int marked = 0; marked < 2; ++marked )
			{
				Box3DWorld w;
				CHECK( w.create( ws ) );
				staticBox( w, 0, -0.5, 5, 0.5 );
				BodySettings b;
				const double at[3] = { 0, kHalf, 0 };
				const BodyHandle resting = w.createBody( b, at, kQid );
				CHECK( w.createShape( resting, b, cube( 0.0f ) ) );
				for ( int i = 0; i < 5; ++i )
					w.step( frame );
				w.setPreCollideByHandle( resting, marked != 0 );
				// From 2 to the side along x at 20 m/s, no gravity: past it in 4 frames.
				BodySettings f = b;
				f.props.gravityScale = 0.0f;
				const double from[3] = { -2.0, offsets[c][0] + 1e-3, offsets[c][1] };
				const BodyHandle fast = w.createBody( f, from, kQid );
				CHECK( w.createShape( fast, f, cube( 0.0f ) ) );
				const float along[3] = { 20, 0, 0 }, still[3] = { 0, 0, 0 };
				CHECK( w.setVelocityByHandle( fast, along, still ) );
				for ( int i = 0; i < 6; ++i )
				{
					w.collideMarked( frame );
					w.step( frame );
				}
				float rot[4], spin[3];
				CHECK( w.getTransformByHandle( fast, pos[marked], rot ) );
				CHECK( w.getVelocityByHandle( fast, vel[marked], spin ) );
				restY[marked] = bodyY( w, resting );
			}
			for ( int k = 0; k < 3; ++k )
				CHECK( near( pos[1][k], pos[0][k], 1e-3 ) && near( vel[1][k], vel[0][k], 1e-3 ) );
			CHECK( near( restY[1], restY[0], 1e-3 ) );
			// Beside, it keeps its speed; clipping, it touches (it moves 0.83 a
			// frame, so it mostly passes through, as without the mark).
			CHECK( c == 1 ? vel[0][0] < 20.0f - 1e-3f : near( vel[0][0], 20.0, 1e-4 ) );
		}
	}

	if ( fails )
	{
		std::printf( "%d check(s) failed\n", fails );
		return 1;
	}
	std::printf( "OK\n" );
	return 0;
}
