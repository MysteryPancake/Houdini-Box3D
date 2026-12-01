// Baked compounds (Box3DWorld::createCompoundShape): many children as one
// shape on a static body. Balls land on a hull, a box, a sphere, a capsule, a
// cylinder and a mesh child and rest there, bad input and dynamic bodies are
// refused, a changed child is a rebuilt compound, and storage goes with the body.
#include "KeyedWorld.h"
#include "TestUtil.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace
{

using namespace b3dop;

// A ball dropped at (x, 3, z): the y it rests at after 3 seconds.
double dropBall( KeyedWorld& w, double x, double z, const BodySettings& dyn = BodySettings() )
{
	const float qid[4] = { 0, 0, 0, 1 };
	const double at[3] = { x, 3.0, z };
	const BodyHandle ball = w.createBody( dyn, at, qid );
	ShapeSpec s;
	s.type = ShapeType::Sphere;
	s.radius = 0.25f;
	w.createShape( ball, dyn, s );
	for ( int i = 0; i < 180; ++i )
		w.step( 1.0f / 60.0f );
	double p[3];
	float q[4];
	w.getTransformByHandle( ball, p, q );
	w.destroyBody( ball );
	return p[1];
}

// A ball dropped at (x, 3, z) with `restitution`: how far it rises after it first lands.
double bounceRise( KeyedWorld& w, double x, double z, float restitution )
{
	const float qid[4] = { 0, 0, 0, 1 };
	BodySettings dyn;
	dyn.props.restitution = restitution;
	const double at[3] = { x, 3.0, z };
	const BodyHandle ball = w.createBody( dyn, at, qid );
	ShapeSpec s;
	s.type = ShapeType::Sphere;
	s.radius = 0.25f;
	w.createShape( ball, dyn, s );
	std::vector<double> ys;
	for ( int i = 0; i < 240; ++i )
	{
		w.step( 1.0f / 60.0f );
		double p[3];
		float q[4];
		w.getTransformByHandle( ball, p, q );
		ys.push_back( p[1] );
	}
	w.destroyBody( ball );
	size_t land = 1;
	while ( land < ys.size() && !( ys[land] > ys[land - 1] + 1e-4 ) )
		++land;
	double peak = ys[land - 1];
	for ( size_t i = land; i < ys.size() && i < land + 90; ++i )
		peak = std::max( peak, ys[i] );
	return peak - ys[land - 1];
}

// A 4 x 1 x 4 box child whose top is y = 0, centred on (x, z).
CompoundChild slab( float x, float z )
{
	CompoundChild c;
	c.spec.type = ShapeType::Box;
	c.spec.halfExtents[0] = c.spec.halfExtents[2] = 2.0f;
	c.spec.halfExtents[1] = 0.5f;
	c.spec.center[0] = x;
	c.spec.center[1] = -0.5f;
	c.spec.center[2] = z;
	return c;
}

} // namespace

int main()
{
	KeyedWorld w;
	CHECK( w.create( WorldSettings() ) );
	const float qid[4] = { 0, 0, 0, 1 };
	const double origin[3] = { 0, 0, 0 };
	BodySettings st;
	st.type = BodySettings::Type::Static;

	// A unit cube's points as a hull, and a one-quad mesh floor at y = 0.5.
	const float cube[] = { -1, -1, -1, 1, -1, -1, 1, 1, -1, -1, 1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1, 1 };
	const HullId hull = w.createHull( cube, 8 );
	CHECK( hull != 0 );
	const float quad[] = { -1, 0.5f, -1, 1, 0.5f, -1, 1, 0.5f, 1, -1, 0.5f, 1 };
	const int32_t tris[] = { 0, 2, 1, 0, 3, 2 };

	// Children spaced 6 m apart along x: a hull (top at y 1), a box (top at 2), a
	// sphere (top at 1.5), a capsule (top at 1.75), a cylinder (top at 1.2) and a
	// mesh (surface at 0.5).
	std::vector<CompoundChild> children( 6 );
	children[0].kind = CompoundChild::Kind::Hull;
	children[0].hull = hull; // cube points are body-local: centred on x = 0
	children[1].spec.type = ShapeType::Box;
	children[1].spec.halfExtents[0] = children[1].spec.halfExtents[1] = children[1].spec.halfExtents[2] = 1.0f;
	children[1].spec.center[0] = 6.0f;
	children[1].spec.center[1] = 1.0f;
	children[2].spec.type = ShapeType::Sphere;
	children[2].spec.radius = 1.0f;
	children[2].spec.center[0] = 12.0f;
	children[2].spec.center[1] = 0.5f;
	children[3].spec.type = ShapeType::Capsule;
	children[3].spec.radius = 0.5f;
	children[3].spec.halfLength = 0.75f;
	children[3].spec.center[0] = 18.0f;
	children[3].spec.center[1] = 0.5f;
	children[4].spec.type = ShapeType::Cylinder;
	children[4].spec.radius = 1.0f;
	children[4].spec.halfLength = 0.6f;
	children[4].spec.center[0] = 24.0f;
	children[4].spec.center[1] = 0.6f;
	children[5].kind = CompoundChild::Kind::Mesh;
	children[5].mesh.xyz = quad;
	children[5].mesh.vertexCount = 4;
	children[5].mesh.triangles = tris;
	children[5].mesh.triangleCount = 2;
	// The mesh sits at x = 30: shift its points.
	std::vector<float> shifted( quad, quad + 12 );
	for ( int i = 0; i < 4; ++i )
		shifted[static_cast<size_t>( 3 * i )] += 30.0f;
	children[5].mesh.xyz = shifted.data();

	const BodyHandle ground = w.createBody( st, origin, qid );
	CHECK( ground != 0 );
	CHECK( w.createCompoundShape( ground, st, children.data(), static_cast<int>( children.size() ) ) );
	CHECK( w.shapeCountByHandle( ground ) == 1 ); // one shape, six children

	struct Case
	{
		const char* name;
		double x, top;
	};
	const Case cases[] = { { "hull", 0, 1.0 },		{ "box", 6, 2.0 },		 { "sphere", 12, 1.5 },
						   { "capsule", 18, 1.75 }, { "cylinder", 24, 1.2 }, { "mesh", 30, 0.5 } };
	for ( const Case& c : cases )
	{
		const double y = dropBall( w, c.x, 0.0 );
		std::printf( "ball on %-8s y=%.4f (expect %.4f)\n", c.name, y, c.top + 0.25 );
		CHECK( std::fabs( y - ( c.top + 0.25 ) ) < 0.05 );
	}
	// Between the children there is nothing: the ball falls past them.
	CHECK( dropBall( w, 3.0, 0.0 ) < -5.0 );

	// A compound's materials are baked in: the body setters leave it alone (no Box3D assert), and the ball rests as
	// before.
	w.setMaterialByHandle( ground, 0.1f, 0.9f );
	const float tangent[3] = { 1.0f, 0.0f, 0.0f };
	w.setSurfaceByHandle( ground, 0.2f, tangent );
	CHECK( std::fabs( dropBall( w, 6.0, 0.0 ) - 2.25 ) < 0.05 );

	// The guide geometry: one outline per child.
	std::vector<Box3DWorld::ShapeOutline> outlines;
	CHECK( w.bodyShapeOutlines( ground, outlines ) );
	CHECK( outlines.size() == children.size() );

	// Refused: a dynamic body, no children, a hull that does not exist, a bad mesh.
	BodySettings dyn;
	const BodyHandle d = w.createBody( dyn, origin, qid );
	CHECK( !w.createCompoundShape( d, dyn, children.data(), 1 ) );
	CHECK( !w.createCompoundShape( ground, st, children.data(), 0 ) );
	CompoundChild missing;
	missing.kind = CompoundChild::Kind::Hull;
	missing.hull = 12345;
	CHECK( !w.createCompoundShape( ground, st, &missing, 1 ) );
	CompoundChild bad;
	bad.kind = CompoundChild::Kind::Mesh;
	bad.mesh.xyz = quad;
	bad.mesh.vertexCount = 4;
	const int32_t badTris[] = { 0, 1, 9 };
	bad.mesh.triangles = badTris;
	bad.mesh.triangleCount = 1;
	CHECK( !w.createCompoundShape( ground, st, &bad, 1 ) );
	CHECK( w.shapeCountByHandle( ground ) == 1 );
	w.destroyBody( d );

	// A compound is rebuilt, not edited: destroying the shapes frees it, and a
	// body can take a second one.
	w.destroyShapesByHandle( ground );
	CHECK( w.shapeCountByHandle( ground ) == 0 );
	CHECK( w.createCompoundShape( ground, st, children.data(), 2 ) );
	CHECK( std::fabs( dropBall( w, 6.0, 0.0 ) - 2.25 ) < 0.05 );
	CHECK( w.estimatedBytes() > 0 );

	// Many children (a floor of tiles) in one shape, and a second body sharing the
	// same hull.
	std::vector<CompoundChild> tiles( 2500 );
	for ( size_t i = 0; i < tiles.size(); ++i )
	{
		const size_t row = i / 50;
		tiles[i].spec.type = ShapeType::Box;
		tiles[i].spec.halfExtents[0] = tiles[i].spec.halfExtents[2] = 1.0f;
		tiles[i].spec.halfExtents[1] = 0.5f;
		tiles[i].spec.center[0] = 2.0f * static_cast<float>( i % 50 );
		tiles[i].spec.center[1] = -0.5f;
		tiles[i].spec.center[2] = 2.0f * static_cast<float>( row );
	}
	const BodyHandle floorBody = w.createBody( st, origin, qid );
	CHECK( w.createCompoundShape( floorBody, st, tiles.data(), static_cast<int>( tiles.size() ) ) );
	CHECK( w.shapeCountByHandle( floorBody ) == 1 );
	CHECK( std::fabs( dropBall( w, 41.0, 41.0 ) - 0.25 ) < 0.05 );

	// A Plane child puts its top through the body origin (as createShape's ground does), not its middle.
	{
		const BodyHandle b = w.createBody( st, origin, qid );
		CompoundChild plane;
		plane.spec.type = ShapeType::Plane;
		plane.spec.halfExtents[0] = plane.spec.halfExtents[2] = 5.0f;
		plane.spec.halfExtents[1] = 1.0f;
		CHECK( w.createCompoundShape( b, st, &plane, 1 ) );
		CHECK( std::fabs( dropBall( w, -4.0, -4.0 ) - 0.25 ) < 0.05 );
		w.destroyBody( b );
	}

	// Bad children are refused before anything is made: a zero radius, a negative half extent, a NaN centre.
	{
		const BodyHandle b = w.createBody( st, origin, qid );
		CompoundChild refused;
		refused.spec.type = ShapeType::Sphere;
		refused.spec.radius = 0.0f;
		CHECK( !w.createCompoundShape( b, st, &refused, 1 ) );
		refused = slab( 0.0f, 0.0f );
		refused.spec.halfExtents[1] = -0.5f;
		CHECK( !w.createCompoundShape( b, st, &refused, 1 ) );
		refused = slab( NAN, 0.0f );
		CHECK( !w.createCompoundShape( b, st, &refused, 1 ) );
		CHECK( w.shapeCountByHandle( b ) == 0 );
		w.destroyBody( b );
	}

	// Two compounds on one body with their own filters (category 2 and 4): a ball that does not collide with
	// category 4 rests on the first and falls through the second. The body's filter reaches what a compound
	// does not pin (its mask), so a mask of 0 lets the ball through both, and it rests on the first again after.
	{
		const BodyHandle b = w.createBody( st, origin, qid );
		CompoundChild first = slab( -60.0f, 60.0f ), second = slab( -70.0f, 60.0f );
		ShapeOverrides cat2, cat4;
		cat2.set = cat4.set = ShapeOverrides::Category;
		cat2.filter.category = 2;
		cat4.filter.category = 4;
		CHECK( w.createCompoundShape( b, st, &first, 1, &cat2 ) );
		CHECK( w.createCompoundShape( b, st, &second, 1, &cat4 ) );
		CHECK( w.shapeCountByHandle( b ) == 2 );
		BodySettings ball;
		ball.props.filter.mask = ~static_cast<uint64_t>( 4 );
		CHECK( std::fabs( dropBall( w, -60.0, 60.0, ball ) - 0.25 ) < 0.05 );
		CHECK( dropBall( w, -70.0, 60.0, ball ) < -5.0 );
		CollisionFilter nothing;
		nothing.mask = 0;
		w.setFilterByHandle( b, nothing );
		CHECK( dropBall( w, -60.0, 60.0, ball ) < -5.0 );
		w.setFilterByHandle( b, CollisionFilter() );
		CHECK( std::fabs( dropBall( w, -60.0, 60.0, ball ) - 0.25 ) < 0.05 );
		w.destroyBody( b );
	}

	// A child's own restitution in place of its body's (0): a ball bounces higher off it than off its neighbour.
	{
		const BodyHandle b = w.createBody( st, origin, qid );
		CompoundChild kids[2] = { slab( -60.0f, -60.0f ), slab( -70.0f, -60.0f ) };
		ShapeOverrides bouncy;
		bouncy.set = ShapeOverrides::Restitution;
		bouncy.restitution = 0.9f;
		kids[0].overrides = &bouncy;
		CHECK( w.createCompoundShape( b, st, kids, 2 ) );
		const double over = bounceRise( w, -60.0, -60.0, 0.5f ), plain = bounceRise( w, -70.0, -60.0, 0.5f );
		std::printf( "bounce rise: own restitution %.3f, body's %.3f\n", over, plain );
		CHECK( over > plain + 0.5 );
		w.destroyBody( b );
	}

	// Past kMaxCompoundOutlineChildren the guide gets every Nth child and the compound's bounds as one more outline.
	{
		const BodyHandle b = w.createBody( st, origin, qid );
		std::vector<CompoundChild> many( kMaxCompoundOutlineChildren + 1 );
		for ( size_t i = 0; i < many.size(); ++i )
		{
			const size_t row = i / 100;
			many[i] = slab( 4.0f * static_cast<float>( i % 100 ) + 200.0f, 4.0f * static_cast<float>( row ) + 200.0f );
		}
		CHECK( w.createCompoundShape( b, st, many.data(), static_cast<int>( many.size() ) ) );
		std::vector<Box3DWorld::ShapeOutline> thinned;
		CHECK( w.bodyShapeOutlines( b, thinned ) );
		CHECK( thinned.size() < many.size() );
		float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
		for ( const Box3DWorld::ShapeOutline& o : thinned )
			for ( size_t v = 0; v + 2 < o.verts.size(); v += 3 )
				for ( size_t k = 0; k < 3; ++k )
				{
					lo[k] = std::min( lo[k], o.verts[v + k] );
					hi[k] = std::max( hi[k], o.verts[v + k] );
				}
		double blo[3], bhi[3];
		CHECK( w.boundsByHandle( b, blo, bhi ) );
		CHECK( lo[0] <= blo[0] + 0.1 && hi[0] >= bhi[0] - 0.1 && lo[2] <= blo[2] + 0.1 && hi[2] >= bhi[2] - 0.1 );
		w.destroyBody( b );
	}

	w.destroyBody( floorBody );
	w.destroyBody( ground );
	w.destroy();
	std::printf( fails ? "FAILED (%d)\n" : "OK\n", fails );
	return fails ? 1 : 0;
}
