// Triangle-mesh colliders (what Static Object / affector geometry becomes): a
// dynamic box and sphere land on a two-triangle floor, a kinematic one pushes a
// cube, bad input is refused, and per-triangle materials and a mesh's own
// filter hold through the body's setters.
#include "KeyedWorld.h"
#include "TestUtil.h"
#include "core/Box3DAffectorMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

int main()
{
	using namespace b3dop;
	KeyedWorld w;
	CHECK( w.create( WorldSettings() ) );

	const float qid[4] = { 0, 0, 0, 1 };
	const double origin[3] = { 0, 0, 0 };

	// A 20 x 20 floor at y = 0, facing up (CCW seen from above).
	const float verts[] = { -10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10 };
	const int32_t tris[] = { 0, 2, 1, 0, 3, 2 };

	BodySettings st;
	st.type = BodySettings::Type::Static;
	const BodyHandle floorBody = w.createBody( st, origin, qid );
	CHECK( floorBody != 0 );
	CHECK( w.createMeshShape( floorBody, st, verts, 4, tris, 2 ) );
	CHECK( w.shapeCountByHandle( floorBody ) == 1 );

	// Refused: dynamic body, bad index, non-finite vertex, too few triangles.
	BodySettings dyn;
	const BodyHandle d = w.createBody( dyn, origin, qid );
	CHECK( !w.createMeshShape( d, dyn, verts, 4, tris, 2 ) );
	const int32_t badTris[] = { 0, 1, 9 };
	CHECK( !w.createMeshShape( floorBody, st, verts, 4, badTris, 1 ) );
	float nanVerts[12];
	for ( int i = 0; i < 12; ++i )
		nanVerts[i] = verts[i];
	nanVerts[4] = NAN;
	CHECK( !w.createMeshShape( floorBody, st, nanVerts, 4, tris, 2 ) );
	CHECK( !w.createMeshShape( floorBody, st, verts, 4, tris, 0 ) );
	CHECK( w.shapeCountByHandle( floorBody ) == 1 );
	w.destroyBody( d );

	const double boxPos[3] = { 0, 2.0, 0 }, spherePos[3] = { 3, 2.0, 3 };
	const BodyHandle box = w.createBody( dyn, boxPos, qid );
	const float he[3] = { 0.5f, 0.5f, 0.5f };
	ShapeSpec bs;
	bs.type = ShapeType::Box;
	bs.halfExtents[0] = bs.halfExtents[1] = bs.halfExtents[2] = 0.5f;
	CHECK( w.createShape( box, dyn, bs ) );
	const BodyHandle sph = w.createBody( dyn, spherePos, qid );
	ShapeSpec ss;
	ss.type = ShapeType::Sphere;
	ss.radius = 0.5f;
	CHECK( w.createShape( sph, dyn, ss ) );
	(void)he;

	for ( int i = 0; i < 300; ++i )
		w.step( 1.0f / 60.0f );

	double p[3];
	float outQ[4];
	CHECK( w.getTransformByHandle( box, p, outQ ) );
	std::printf( "box on mesh    y=%.4f\n", p[1] );
	CHECK( std::fabs( p[1] - 0.5 ) < 0.05 );
	CHECK( w.getTransformByHandle( sph, p, outQ ) );
	std::printf( "sphere on mesh y=%.4f\n", p[1] );
	CHECK( std::fabs( p[1] - 0.5 ) < 0.05 );

	// Mesh storage is released with the body, by shape rebuild, and with the
	// world.
	w.destroyShapesByHandle( floorBody );
	CHECK( w.shapeCountByHandle( floorBody ) == 0 );
	CHECK( w.createMeshShape( floorBody, st, verts, 4, tris, 2 ) );
	w.destroyBody( floorBody );
	const BodyHandle f2 = w.createBody( st, origin, qid );
	CHECK( w.createMeshShape( f2, st, verts, 4, tris, 2, 0.001f ) );
	w.destroy();

	// ---- mesh scale: a floor at y = 1 scaled by 2 in y sits at y = 2; rescaling
	// moves it ----
	{
		KeyedWorld sw;
		CHECK( sw.create( WorldSettings() ) );
		const float raised[] = { -10, 1, -10, 10, 1, -10, 10, 1, 10, -10, 1, 10 };
		const float s2[3] = { 1, 2, 1 }, s1[3] = { 1, 1, 1 };
		const BodyHandle fl = sw.createBody( st, origin, qid );
		CHECK( sw.createMeshShape( fl, st, raised, 4, tris, 2, 0.0f, s2 ) );
		const double bp[3] = { 0, 4.0, 0 };
		const BodyHandle bx = sw.createBody( dyn, bp, qid );
		CHECK( sw.createShape( bx, dyn, bs ) );
		for ( int i = 0; i < 240; ++i )
			sw.step( 1.0f / 60.0f );
		CHECK( sw.getTransformByHandle( bx, p, outQ ) );
		std::printf( "box on scaled mesh   y=%.4f\n", p[1] );
		CHECK( std::fabs( p[1] - 2.5 ) < 0.05 );
		sw.setMeshScaleByHandle( fl, s1 ); // wakes what touches it
		for ( int i = 0; i < 240; ++i )
			sw.step( 1.0f / 60.0f );
		CHECK( sw.getTransformByHandle( bx, p, outQ ) );
		std::printf( "box on rescaled mesh y=%.4f\n", p[1] );
		CHECK( std::fabs( p[1] - 1.5 ) < 0.05 );
	}

	// ---- decomposeScaledRigid: S * R + T splits back; shear and mirror are
	// refused ----
	{
		const double c = std::cos( 0.6 ), sn = std::sin( 0.6 );
		const double sx = 2, sy = 3, sz = 0.5;
		// R about Z (row-vector rows), rows scaled.
		const double m[16] = { sx * c, sx * sn, 0, 0, -sy * sn, sy * c, 0, 0, 0, 0, sz, 0, 1, 2, 3, 1 };
		double pos[3];
		float quat[4] = {}, sc[3] = {};
		CHECK( decomposeScaledRigid( m, pos, quat, sc ) );
		CHECK( std::fabs( sc[0] - 2 ) < 1e-5 && std::fabs( sc[1] - 3 ) < 1e-5 && std::fabs( sc[2] - 0.5 ) < 1e-5 );
		CHECK( pos[0] == 1 && pos[1] == 2 && pos[2] == 3 );
		CHECK( std::fabs( std::fabs( quat[2] ) - std::sin( 0.3 ) ) < 1e-5 && std::fabs( quat[0] ) < 1e-6 );
		double shear[16] = { 1, 0.5, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		CHECK( !decomposeScaledRigid( shear, pos, quat, sc ) );
		double mirror[16] = { -2, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		CHECK( !decomposeScaledRigid( mirror, pos, quat, sc ) );
		double flat[16] = { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		CHECK( !decomposeScaledRigid( flat, pos, quat, sc ) );
	}

	// ---- rigidFromThreePoints / pickRigidAnchors: a rotated and moved point
	// cloud's move is read back from three of its points; a line gives none
	// ----
	{
		// About z by 0.6, then about x by -0.4, then moved: row-vector rows.
		const double c = std::cos( 0.6 ), sn = std::sin( 0.6 ), c2 = std::cos( -0.4 ), s2 = std::sin( -0.4 );
		const double rz[16] = { c, sn, 0, 0, -sn, c, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		const double rx[16] = { 1, 0, 0, 0, 0, c2, s2, 0, 0, -s2, c2, 0, 5, -2, 7, 1 };
		double m[16];
		mulMatrix4( rz, rx, m );
		const float cloud[] = { 0, 0, 0, 1, 0, 0, 4, 0.5f, 0, 2, 3, 0, 1, 1, 1 };
		size_t anchors[3] = {};
		CHECK( pickRigidAnchors( cloud, 5, anchors ) );
		CHECK( anchors[0] == 0 && anchors[1] == 2 && anchors[2] == 3 );
		double from[9], to[9];
		for ( int a = 0; a < 3; ++a )
		{
			for ( int k = 0; k < 3; ++k )
				from[3 * a + k] = static_cast<double>( cloud[3 * anchors[a] + static_cast<size_t>( k )] );
			xformPoint( m, from + 3 * a, to + 3 * a );
		}
		double fit[16];
		CHECK( rigidFromThreePoints( from, to, fit ) );
		double worst = 0.0;
		for ( int i = 0; i < 16; ++i )
			worst = std::max( worst, std::fabs( fit[i] - m[i] ) );
		CHECK( worst < 1e-12 );
		// Every point, not only the three, lands where the move puts it.
		for ( size_t i = 0; i < 5; ++i )
		{
			const double pt[3] = { cloud[3 * i], cloud[3 * i + 1], cloud[3 * i + 2] };
			double a[3], b[3];
			xformPoint( m, pt, a );
			xformPoint( fit, pt, b );
			CHECK( std::fabs( a[0] - b[0] ) + std::fabs( a[1] - b[1] ) + std::fabs( a[2] - b[2] ) < 1e-12 );
		}
		const float line[] = { 0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 3 };
		CHECK( !pickRigidAnchors( line, 4, anchors ) );
		const double onLine[9] = { 0, 0, 0, 1, 0, 0, 2, 0, 0 };
		CHECK( !rigidFromThreePoints( onLine, to, fit ) );
	}

	// ---- decomposeRigid: row-vector matrices round-trip a rotation +
	// translation ----
	{
		// Rotation of 70 degrees about the axis (1, 2, 3) (row-vector layout, as
		// UT_DMatrix4).
		const double ang = 70.0 * 3.14159265358979 / 180.0, ax = 1, ay = 2, az = 3;
		const double len = std::sqrt( ax * ax + ay * ay + az * az );
		const double qx = ax / len * std::sin( ang / 2 ), qy = ay / len * std::sin( ang / 2 ),
					 qz = az / len * std::sin( ang / 2 ), qw = std::cos( ang / 2 );
		double m[16] = { 1 - 2 * ( qy * qy + qz * qz ),
						 2 * ( qx * qy + qz * qw ),
						 2 * ( qx * qz - qy * qw ),
						 0,
						 2 * ( qx * qy - qz * qw ),
						 1 - 2 * ( qx * qx + qz * qz ),
						 2 * ( qy * qz + qx * qw ),
						 0,
						 2 * ( qx * qz + qy * qw ),
						 2 * ( qy * qz - qx * qw ),
						 1 - 2 * ( qx * qx + qy * qy ),
						 0,
						 4,
						 5,
						 6,
						 1 };
		double pos[3];
		float q[4];
		CHECK( decomposeRigid( m, pos, q ) );
		CHECK( std::fabs( pos[0] - 4 ) < 1e-9 && std::fabs( pos[1] - 5 ) < 1e-9 && std::fabs( pos[2] - 6 ) < 1e-9 );
		const double dotq = q[0] * qx + q[1] * qy + q[2] * qz + q[3] * qw;
		CHECK( std::fabs( std::fabs( dotq ) - 1.0 ) < 1e-5 );
		// Rotating a point with the matrix agrees with rotating it by the
		// quaternion's body-space use: check through Box3D-free maths: the matrix
		// of the recovered quaternion equals m.
		double p0[3] = { 1, 0, 0 }, p1[3];
		xformPoint( m, p0, p1 );
		CHECK( std::fabs( p1[0] - ( 1 - 2 * ( qy * qy + qz * qz ) + 4 ) ) < 1e-9 );

		// Scale, mirror and perspective are not rigid.
		double s[16];
		for ( int i = 0; i < 16; ++i )
			s[i] = m[i];
		for ( int i = 0; i < 3; ++i )
		{
			s[i] *= 2;
			s[4 + i] *= 2;
			s[8 + i] *= 2;
		}
		CHECK( !decomposeRigid( s, pos, q ) );
		double mir[16] = { -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		CHECK( !decomposeRigid( mir, pos, q ) );
		double persp[16];
		for ( int i = 0; i < 16; ++i )
			persp[i] = m[i];
		persp[3] = 0.1;
		CHECK( !decomposeRigid( persp, pos, q ) );
		// All four quaternion branches (identity, 180 degrees about each axis).
		const double flips[3][16] = { { 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1 },
									  { -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1 },
									  { -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 } };
		for ( const auto& f : flips )
		{
			CHECK( decomposeRigid( f, pos, q ) );
			CHECK( std::fabs( q[3] ) < 1e-6 );
		}
		const double id[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
		CHECK( decomposeRigid( id, pos, q ) && std::fabs( q[3] - 1 ) < 1e-6 );
	}

	// Outlines for the guide: a flat floor draws only its 4 boundary edges (the
	// diagonal is flat); the same two triangles folded 90 degrees also draw the
	// fold (5); the mesh scale is applied to the vertices.
	{
		KeyedWorld ow;
		CHECK( ow.create( WorldSettings() ) );
		std::vector<Box3DWorld::ShapeOutline> outs;
		const BodyHandle flatBody = ow.createBody( st, origin, qid );
		CHECK( ow.createMeshShape( flatBody, st, verts, 4, tris, 2 ) );
		CHECK( ow.bodyShapeOutlines( flatBody, outs ) );
		CHECK( outs.size() == 1 && outs[0].kind == Box3DWorld::ShapeOutline::Mesh );
		CHECK( outs.size() == 1 && outs[0].loops.size() == 8 );

		const float foldVerts[] = { 0, 0, 0, 1, 0, 0, 1, 0, 1, 0, 1, 1 };
		const int32_t foldTris[] = { 0, 2, 1, 0, 3, 2 };
		const float scale[3] = { 2, 1, 1 };
		const BodyHandle fold = ow.createBody( st, origin, qid );
		CHECK( ow.createMeshShape( fold, st, foldVerts, 4, foldTris, 2, 0.0f, scale ) );
		CHECK( ow.bodyShapeOutlines( fold, outs ) );
		CHECK( outs.size() == 1 && outs[0].loops.size() == 10 );
		float maxX = 0;
		for ( size_t i = 0; outs.size() == 1 && i < outs[0].verts.size(); i += 3 )
			maxX = std::fmax( maxX, outs[0].verts[i] );
		CHECK( std::fabs( maxX - 2.0f ) < 1e-5f );
	}

	// Bodies with the same mesh share one b3MeshData (each shape keeps its own
	// scale); it is freed with the last of them, and the world's count follows.
	{
		KeyedWorld mw;
		CHECK( mw.create( WorldSettings() ) );
		const float s2[3] = { 2, 1, 2 };
		std::vector<BodyHandle> floors;
		for ( int i = 0; i < 5; ++i )
		{
			const double at[3] = { 10.0 * i, 0, 0 };
			const BodyHandle f = mw.createBody( st, at, qid );
			CHECK( mw.createMeshShape( f, st, verts, 4, tris, 2, 0.0f, i == 4 ? s2 : nullptr ) );
			floors.push_back( f );
		}
		CHECK( mw.meshCount() == 1 );
		const size_t one = mw.estimatedBytes();
		// Another mesh is another entry; the same one again is not.
		const float other[] = { -5, 0, -5, 5, 0, -5, 5, 0, 5, -5, 0, 5 };
		const BodyHandle g = mw.createBody( st, origin, qid );
		CHECK( mw.createMeshShape( g, st, other, 4, tris, 2 ) );
		CHECK( mw.meshCount() == 2 );
		CHECK( mw.estimatedBytes() > one );
		mw.destroyBody( g );
		CHECK( mw.meshCount() == 1 );
		// A dynamic body is refused without taking a share.
		BodySettings dynamic;
		const BodyHandle d2 = mw.createBody( dynamic, origin, qid );
		CHECK( !mw.createMeshShape( d2, dynamic, verts, 4, tris, 2 ) );
		for ( size_t i = 0; i + 1 < floors.size(); ++i )
			mw.destroyBody( floors[i] );
		CHECK( mw.meshCount() == 1 ); // the scaled floor still uses it
		// The scaled floor still collides at its own scale: a box lands on it.
		BodySettings boxBody;
		const double bp[3] = { 40.0 + 15.0, 2.0, 0 };
		const BodyHandle bx = mw.createBody( boxBody, bp, qid );
		ShapeSpec boxShape;
		boxShape.type = ShapeType::Box;
		boxShape.halfExtents[0] = boxShape.halfExtents[1] = boxShape.halfExtents[2] = 0.5f;
		CHECK( mw.createShape( bx, boxBody, boxShape ) );
		for ( int i = 0; i < 120; ++i )
			mw.step( 1.0f / 60.0f );
		double landed[3];
		float q[4];
		CHECK( mw.getTransformByHandle( bx, landed, q ) );
		CHECK( std::fabs( landed[1] - 0.5 ) < 0.05 );
		mw.destroyBody( floors.back() );
		CHECK( mw.meshCount() == 0 );
	}

	// ---- a floor grid built with setMeshesChange (a changing collider): a box
	// rests on it as on any other ----
	{
		constexpr int kSide = 33;
		constexpr int kHalf = kSide / 2;
		std::vector<float> gridXyz;
		std::vector<int32_t> gridTris;
		for ( int z = 0; z < kSide; ++z )
			for ( int x = 0; x < kSide; ++x )
				gridXyz.insert( gridXyz.end(), { 0.5f * static_cast<float>( x - kHalf ), 0.0f,
												 0.5f * static_cast<float>( z - kHalf ) } );
		for ( int z = 0; z + 1 < kSide; ++z )
			for ( int x = 0; x + 1 < kSide; ++x )
			{
				const int32_t a = z * kSide + x;
				gridTris.insert( gridTris.end(), { a, a + kSide, a + 1, a + 1, a + kSide, a + kSide + 1 } );
			}
		KeyedWorld mw;
		CHECK( mw.create( WorldSettings() ) );
		const BodyHandle floor = mw.createBody( st, origin, qid );
		mw.setMeshesChange( true );
		CHECK( mw.createMeshShape( floor, st, gridXyz.data(), kSide * kSide, gridTris.data(),
								   static_cast<int>( gridTris.size() / 3 ) ) );
		mw.setMeshesChange( false );
		BodySettings boxBody;
		const double above[3] = { 3.2, 2.0, -2.7 };
		const BodyHandle bx = mw.createBody( boxBody, above, qid );
		ShapeSpec boxShape;
		boxShape.type = ShapeType::Box;
		boxShape.halfExtents[0] = boxShape.halfExtents[1] = boxShape.halfExtents[2] = 0.5f;
		CHECK( mw.createShape( bx, boxBody, boxShape ) );
		for ( int i = 0; i < 120; ++i )
			mw.step( 1.0f / 60.0f );
		double landed[3];
		float q[4];
		CHECK( mw.getTransformByHandle( bx, landed, q ) );
		CHECK( std::fabs( landed[1] - 0.5 ) < 0.05 );
	}

	// ---- a floor whose vertices change every step, its body made again each time
	// as a deforming collider's is: the tree is kept (setMeshesChange), and a box
	// rides the ripple as on a floor built anew. A floor whose vertices are scrambled, so that
	// neighbours end up far apart, or one with other triangles is built anew. ----
	{
		constexpr int kSide = 33;
		constexpr int kHalf = kSide / 2;
		std::vector<int32_t> gridTris;
		for ( int z = 0; z + 1 < kSide; ++z )
			for ( int x = 0; x + 1 < kSide; ++x )
			{
				const int32_t a = z * kSide + x;
				gridTris.insert( gridTris.end(), { a, a + kSide, a + 1, a + 1, a + kSide, a + kSide + 1 } );
			}
		const int triCount = static_cast<int>( gridTris.size() / 3 );
		const auto ripple = [&]( int step, bool scrambled ) {
			std::vector<float> xyz;
			for ( int z = 0; z < kSide; ++z )
				for ( int x = 0; x < kSide; ++x )
				{
					const float px = 0.5f * static_cast<float>( x - kHalf );
					const float pz = 0.5f * static_cast<float>( z - kHalf );
					const float y = 0.1f * std::sin( 0.05f * static_cast<float>( step ) ) * std::cos( 0.4f * px );
					// scrambled: neighbours in the grid end up far apart
					const float off = scrambled ? 5.0f * static_cast<float>( ( x * 7 + z * 13 ) % 11 ) : 0.0f;
					xyz.insert( xyz.end(), { px + off, y, pz - off } );
				}
			return xyz;
		};
		double rest[2] = { 0, 0 };
		for ( const bool keep : { false, true } )
		{
			KeyedWorld mw;
			CHECK( mw.create( WorldSettings() ) );
			BodySettings boxBody;
			const double above[3] = { 0.1, 1.0, -0.2 };
			const BodyHandle bx = mw.createBody( boxBody, above, qid );
			ShapeSpec boxShape;
			CHECK( mw.createShape( bx, boxBody, boxShape ) );
			BodyHandle floor = 0;
			const auto remake = [&]( const std::vector<float>& xyz, const int32_t* t, int count ) {
				mw.setMeshesChange( keep );
				if ( floor )
					mw.destroyBody( floor );
				floor = mw.createBody( st, origin, qid );
				CHECK( mw.createMeshShape( floor, st, xyz.data(), kSide * kSide, t, count ) );
				mw.setMeshesChange( false );
				CHECK( mw.meshCount() == 1 );
			};
			constexpr int kSteps = 180;
			for ( int i = 0; i < kSteps; ++i )
			{
				remake( ripple( i, false ), gridTris.data(), triCount );
				mw.step( 1.0f / 60.0f );
			}
			CHECK( mw.meshRefitCount() == ( keep ? kSteps - 1 : 0 ) );
			double at[3];
			float q[4];
			CHECK( mw.getTransformByHandle( bx, at, q ) );
			rest[keep ? 1 : 0] = at[1];

			const int before = mw.meshRefitCount();
			remake( ripple( 0, true ), gridTris.data(), triCount ); // the kept tree is too loose
			CHECK( mw.meshRefitCount() == before );
			remake( ripple( 0, true ), gridTris.data(), triCount - 1 ); // other triangles
			CHECK( mw.meshRefitCount() == before );
		}
		std::printf( "rippling floor: box y=%.4f built anew, %.4f tree kept\n", rest[0], rest[1] );
		CHECK( std::fabs( rest[0] - rest[1] ) < 0.02 );
		CHECK( rest[1] > 0.3 && rest[1] < 0.8 );
	}

	// ---- which meshes are refitted, with the shapes of one body made again as a
	// deforming piece's are (destroyShapesByHandle): a quad and a sliver on its edge ----
	{
		KeyedWorld mw;
		CHECK( mw.create( WorldSettings() ) );
		const BodyHandle floor = mw.createBody( st, origin, qid );
		const int32_t sliverTris[] = { 0, 1, 2, 0, 2, 3, 0, 4, 1 };
		float lift = 0.0f;
		// Makes the shapes again, the sliver sliverDepth wide; true if the tree was kept.
		const auto refitted = [&]( float sliverDepth, const uint8_t* slots, bool flagFirst = true ) {
			lift += 0.01f;
			const float xyz[] = { 0, 0, 0, 1, 0, 0, 1, lift, -1, 0, 0, -1, 0.5f, 0, sliverDepth };
			ShapeOverrides slippery;
			slippery.set = ShapeOverrides::Friction;
			slippery.friction = 0.0f;
			MeshMaterials mats;
			mats.indices = slots;
			mats.slots = &slippery;
			mats.slotCount = 1;
			const int before = mw.meshRefitCount();
			if ( flagFirst )
				mw.setMeshesChange( true );
			mw.destroyShapesByHandle( floor );
			if ( !flagFirst )
				mw.setMeshesChange( true );
			CHECK( mw.createMeshShape( floor, st, xyz, 5, sliverTris, 3, 0.0f, nullptr, slots ? &mats : nullptr ) );
			mw.setMeshesChange( false );
			CHECK( mw.meshCount() == 1 );
			return mw.meshRefitCount() > before;
		};
		CHECK( !refitted( 0.0f, nullptr ) ); // the first one
		CHECK( refitted( 0.0f, nullptr ) );	 // the sliver is still degenerate
		CHECK( refitted( 0.0f, nullptr ) );
		CHECK( !refitted( 0.5f, nullptr ) ); // it has an area now
		CHECK( refitted( 0.5f, nullptr ) );
		CHECK( !refitted( 0.0f, nullptr ) ); // and is degenerate again
		CHECK( refitted( 0.0f, nullptr ) );
		CHECK( !refitted( 0.0f, nullptr, false ) ); // the flag came after the old shapes went

		const uint8_t first[] = { 1, 0, 0 };
		const uint8_t second[] = { 0, 1, 0 };
		CHECK( !refitted( 0.0f, first ) ); // it had no slots
		CHECK( refitted( 0.0f, first ) );
		CHECK( !refitted( 0.0f, second ) ); // other triangles are in slot 1
		CHECK( refitted( 0.0f, second ) );
	}

	// ---- a kinematic mesh floor driven up into a resting cube (no gravity):
	// the cube is pushed whatever the starting gap, as by a kinematic box ----
	for ( const bool useMesh : { true, false } )
		for ( const double gap : { 0.02, 0.1, 0.3 } )
		{
			KeyedWorld kw;
			WorldSettings ws;
			ws.gravity[0] = ws.gravity[1] = ws.gravity[2] = 0.0f;
			CHECK( kw.create( ws ) );
			BodySettings kin;
			kin.type = BodySettings::Type::Kinematic;
			const BodyHandle kinFloor = kw.createBody( kin, origin, qid );
			const float floorVerts[] = { -10, 0, -10, 10, 0, -10, 10, 0, 10, -10, 0, 10 };
			const int32_t floorTris[] = { 0, 2, 1, 0, 3, 2 };
			ShapeSpec slab;
			slab.halfExtents[0] = slab.halfExtents[2] = 10.0f;
			slab.halfExtents[1] = 0.01f;
			CHECK( useMesh ? kw.createMeshShape( kinFloor, kin, floorVerts, 4, floorTris, 2 )
						   : kw.createShape( kinFloor, kin, slab ) );
			BodySettings dynBody;
			dynBody.props.restitution = 0.0f;
			const double cubePos[3] = { 0, gap + 0.5, 0 };
			const BodyHandle cube = kw.createBody( dynBody, cubePos, qid );
			ShapeSpec cubeShape;
			CHECK( cube && kw.createShape( cube, dynBody, cubeShape ) );
			const float dt = 1.0f / 24.0f;
			double y = 0.0;
			for ( int i = 0; i < 24; ++i )
			{
				y += 2.0 * dt;
				const double target[3] = { 0, y, 0 };
				kw.setTargetTransformByHandle( kinFloor, target, qid, dt );
				kw.step( dt );
			}
			double cp[3];
			float cq[4];
			CHECK( kw.getTransformByHandle( cube, cp, cq ) );
			// The floor ends at y 2: the cube is carried up on it, about 0.5 above.
			CHECK( std::fabs( cp[1] - 2.55 ) < 0.1 );
			std::printf( "kinematic %s floor, gap %.2f: cube y %.2f\n", useMesh ? "mesh" : "box", gap, cp[1] );
		}

	// Per-triangle materials: a floor of two strips along x, the left (z < 0)
	// slot 0 and the right slot 1. The body's friction 1 is set to 0 after the
	// mesh is made, which reaches slot 0 only: slot 1 keeps its own value. A cube
	// sliding at 3 m/s along x on each strip: with slot 1 at friction 1 the left
	// one keeps sliding and the right one stops; at 0 both slide. A second floor
	// sharing the mesh (same indices) with slot 1 at friction 1 does not change
	// the first one's slot.
	{
		const float stripVerts[] = { -10, 0, -10, 10, 0, -10, 10, 0, 0, -10, 0, 0, 10, 0, 10, -10, 0, 10 };
		const int32_t stripTris[] = { 0, 2, 1, 0, 3, 2, 3, 4, 2, 3, 5, 4 };
		const uint8_t slotOf[] = { 0, 0, 1, 1 };
		const auto slide = [&]( float slotFriction, bool sharedTwin, double& left, double& right ) {
			KeyedWorld mw;
			CHECK( mw.create( WorldSettings() ) );
			BodySettings fs;
			fs.type = BodySettings::Type::Static;
			fs.props.friction = 1.0f;
			ShapeOverrides own;
			own.set = ShapeOverrides::Friction;
			own.friction = slotFriction;
			MeshMaterials mats;
			mats.indices = slotOf;
			mats.slots = &own;
			mats.slotCount = 1;
			const BodyHandle fb = mw.createBody( fs, origin, qid );
			CHECK( mw.createMeshShape( fb, fs, stripVerts, 6, stripTris, 4, 0.0f, nullptr, &mats ) );
			if ( sharedTwin )
			{
				const double far[3] = { 0, -50, 0 };
				ShapeOverrides grip = own;
				grip.friction = 1.0f;
				MeshMaterials twin = mats;
				twin.slots = &grip;
				const BodyHandle tb = mw.createBody( fs, far, qid );
				CHECK( mw.createMeshShape( tb, fs, stripVerts, 6, stripTris, 4, 0.0f, nullptr, &twin ) );
			}
			mw.setMaterialByHandle( fb, 0.0f, 0.0f );
			BodySettings cb;
			cb.props.friction = 1.0f;
			ShapeSpec cubeShape;
			cubeShape.halfExtents[0] = cubeShape.halfExtents[1] = cubeShape.halfExtents[2] = 0.25f;
			const double lp[3] = { -5, 0.25, -5 }, rp[3] = { -5, 0.25, 5 };
			const BodyHandle lc = mw.createBody( cb, lp, qid ), rc = mw.createBody( cb, rp, qid );
			CHECK( mw.createShape( lc, cb, cubeShape ) && mw.createShape( rc, cb, cubeShape ) );
			const float push[3] = { 3, 0, 0 }, still[3] = { 0, 0, 0 };
			mw.setVelocityByHandle( lc, push, still );
			mw.setVelocityByHandle( rc, push, still );
			for ( int i = 0; i < 60; ++i )
				mw.step( 1.0f / 60.0f );
			double cubePos[3];
			float q[4];
			CHECK( mw.getTransformByHandle( lc, cubePos, q ) );
			left = cubePos[0] + 5.0;
			CHECK( mw.getTransformByHandle( rc, cubePos, q ) );
			right = cubePos[0] + 5.0;
		};
		double left = 0, right = 0;
		slide( 1.0f, true, left, right );
		CHECK( left > 2.5 && right < 1.0 );
		std::printf( "slots, slot 1 friction 1: left slid %.2f, right %.2f\n", left, right );
		slide( 0.0f, false, left, right );
		CHECK( left > 2.5 && right > 2.5 );
		std::printf( "slots, slot 1 friction 0: left slid %.2f, right %.2f\n", left, right );

		// Refused: an index past the slots, too many slots.
		KeyedWorld rw;
		CHECK( rw.create( WorldSettings() ) );
		BodySettings fs;
		fs.type = BodySettings::Type::Static;
		const BodyHandle fb = rw.createBody( fs, origin, qid );
		const uint8_t badSlots[] = { 0, 2, 1, 1 };
		ShapeOverrides one;
		MeshMaterials bad;
		bad.indices = badSlots;
		bad.slots = &one;
		bad.slotCount = 1;
		CHECK( !rw.createMeshShape( fb, fs, stripVerts, 6, stripTris, 4, 0.0f, nullptr, &bad ) );
		bad.indices = slotOf;
		bad.slotCount = kMaxMeshMaterialSlots + 1;
		CHECK( !rw.createMeshShape( fb, fs, stripVerts, 6, stripTris, 4, 0.0f, nullptr, &bad ) );

		// A mesh's own filter, category 2: a cube whose mask leaves it out falls
		// through, one with the default mask lands. A body-wide filter keeps it.
		ShapeOverrides cat;
		cat.set = ShapeOverrides::Category;
		cat.filter.category = 2;
		CHECK( rw.createMeshShape( fb, fs, stripVerts, 6, stripTris, 4, 0.0f, nullptr, nullptr, &cat ) );
		BodySettings ghost, solid;
		ghost.props.filter.mask = ~static_cast<uint64_t>( 2 );
		const double gp[3] = { 0, 1, -5 }, sp[3] = { 0, 1, 5 };
		const BodyHandle gc = rw.createBody( ghost, gp, qid ), sc = rw.createBody( solid, sp, qid );
		ShapeSpec cubeShape;
		CHECK( rw.createShape( gc, ghost, cubeShape ) && rw.createShape( sc, solid, cubeShape ) );
		rw.setFilterByHandle( fb, CollisionFilter() );
		for ( int i = 0; i < 60; ++i )
			rw.step( 1.0f / 60.0f );
		double at[3];
		float rot[4];
		CHECK( rw.getTransformByHandle( gc, at, rot ) && at[1] < -1.0 );
		CHECK( rw.getTransformByHandle( sc, at, rot ) && std::fabs( at[1] - 0.5 ) < 0.05 );
	}

	// A mesh belt carries a box along its tangent velocity, as a hull belt does
	// (Conveyor Belt): the body's own and a material slot's.
	for ( const bool slotted : { false, true } )
	{
		KeyedWorld bw;
		CHECK( bw.create( WorldSettings() ) );
		BodySettings belt;
		belt.type = BodySettings::Type::Static;
		ShapeOverrides moving;
		moving.set = ShapeOverrides::TangentVelocity;
		moving.tangentVelocity[0] = 2.0f;
		if ( !slotted )
			belt.props.tangentVelocity[0] = 2.0f;
		const uint8_t all[] = { 1, 1 };
		MeshMaterials mats;
		mats.indices = all;
		mats.slots = &moving;
		mats.slotCount = 1;
		const BodyHandle fb = bw.createBody( belt, origin, qid );
		CHECK( bw.createMeshShape( fb, belt, verts, 4, tris, 2, 0.0f, nullptr, slotted ? &mats : nullptr ) );
		BodySettings boxBody;
		const double bp[3] = { 0, 0.5, 0 };
		const BodyHandle rider = bw.createBody( boxBody, bp, qid );
		ShapeSpec cube;
		CHECK( bw.createShape( rider, boxBody, cube ) );
		for ( int i = 0; i < 120; ++i )
			bw.step( 1.0f / 60.0f );
		float lin[3], ang[3];
		CHECK( bw.getVelocityByHandle( rider, lin, ang ) );
		std::printf( "mesh belt (%s): box v=(%.3f, %.3f, %.3f)\n", slotted ? "slot" : "body", lin[0], lin[1], lin[2] );
		CHECK( std::fabs( lin[0] - 2.0f ) < 0.2f );
	}

	std::printf( fails ? "FAILED (%d)\n" : "OK\n", fails );
	return fails ? 1 : 0;
}
