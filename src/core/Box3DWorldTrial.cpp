// Box3DWorldTrial.cpp
//
// Box3DWorld::trialContacts: the trial step RBD Bullet Solver breaks Glue on.
// Before its step Bullet moves every glued body a whole step on with its
// velocity and gravity and collides it there (SIM_BulletState::preBreakGlue),
// so a fast landing sinks into what it lands on and every piece that would
// reach it has points. This moves the bodies the same way and collides the
// glued structure's shapes with Box3D's own manifold functions.
#include "Box3DMath.h"
#include "Box3DWorldInternal.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace b3dop
{

namespace
{

// Above this many shapes near the structure, they are put in a tree of their
// own instead of being tried against each of its shapes.
constexpr size_t kTrialBruteOthers = 32;

// The most points one triangle's manifold is given room for.
constexpr int kTrianglePoints = 32;

// A body as the trial step leaves it.
struct TrialBody
{
	b3WorldTransform xf{};		 // its origin and rotation after the step
	double com[3] = { 0, 0, 0 }; // its centre of mass after the step
	b3Vec3 lin{}, ang{};		 // its velocities over the step
	b3Vec3 fall{};				 // the part of `lin` the step's gravity gave it
	bool moves = false;			 // awake and not static: the step moved it
};

// The rotation vector `r` (axis times angle, radians) as a quaternion.
b3Quat rotationOf( b3Vec3 r )
{
	b3Quat q;
	const float angle = b3Length( r );
	if ( !( angle > 1e-9f ) || !std::isfinite( angle ) )
	{
		q.v = b3Vec3{ 0.0f, 0.0f, 0.0f };
		q.s = 1.0f;
		return q;
	}
	const float s = std::sin( 0.5f * angle ) / angle;
	q.v = b3Vec3{ r.x * s, r.y * s, r.z * s };
	q.s = std::cos( 0.5f * angle );
	return q;
}

bool finiteVec( b3Vec3 v )
{
	return std::isfinite( v.x ) && std::isfinite( v.y ) && std::isfinite( v.z );
}

// Where the trial step leaves body `id`: an awake dynamic body moves with its
// velocity plus its gravity over `dt` and turns about its centre of mass, an
// awake kinematic one with its velocity; the rest stay.
TrialBody trialBody( b3BodyId id, float dt, b3Vec3 gravity )
{
	TrialBody t;
	t.xf = b3Body_GetTransform( id );
	const b3BodyType type = b3Body_GetType( id );
	const b3Vec3 centre = b3Body_GetMassData( id ).center;
	double origin[3];
	storePos( t.xf.p, origin );
	const b3Vec3 rc = b3RotateVector( t.xf.q, centre );
	t.com[0] = origin[0] + static_cast<double>( rc.x );
	t.com[1] = origin[1] + static_cast<double>( rc.y );
	t.com[2] = origin[2] + static_cast<double>( rc.z );
	if ( type == b3_staticBody || !b3Body_IsAwake( id ) )
		return t;
	t.lin = b3Body_GetLinearVelocity( id );
	t.ang = b3Body_GetAngularVelocity( id );
	if ( type == b3_dynamicBody )
	{
		t.fall = b3MulSV( dt * b3Body_GetGravityScale( id ), gravity );
		t.lin = b3Add( t.lin, t.fall );
	}
	if ( !finiteVec( t.lin ) || !finiteVec( t.ang ) || !finiteVec( t.fall ) )
	{
		t.lin = b3Vec3{ 0.0f, 0.0f, 0.0f };
		t.ang = b3Vec3{ 0.0f, 0.0f, 0.0f };
		t.fall = b3Vec3{ 0.0f, 0.0f, 0.0f };
		return t;
	}
	t.moves = true;
	t.xf.q = b3NormalizeQuat( b3MulQuat( rotationOf( b3MulSV( dt, t.ang ) ), t.xf.q ) );
	t.com[0] += static_cast<double>( t.lin.x ) * dt;
	t.com[1] += static_cast<double>( t.lin.y ) * dt;
	t.com[2] += static_cast<double>( t.lin.z ) * dt;
	const b3Vec3 rc2 = b3RotateVector( t.xf.q, centre );
	const double p[3] = { t.com[0] - static_cast<double>( rc2.x ), t.com[1] - static_cast<double>( rc2.y ),
						  t.com[2] - static_cast<double>( rc2.z ) };
	t.xf.p = makePos( p );
	return t;
}

// The velocity of body `b` at world point `p` in the trial step.
b3Vec3 velocityAt( const TrialBody& b, const double p[3] )
{
	const b3Vec3 r{ static_cast<float>( p[0] - b.com[0] ), static_cast<float>( p[1] - b.com[1] ),
					static_cast<float>( p[2] - b.com[2] ) };
	return b3Add( b.lin, b3Cross( b.ang, r ) );
}

// The most any point of `box` (where the trial leaves it) can move at in body
// `b`, the step's gravity left out.
float speedBound( const TrialBody& b, const b3AABB& box )
{
	const b3Vec3 c = b3AABB_Center( box );
	const b3Vec3 off{ static_cast<float>( static_cast<double>( c.x ) - b.com[0] ),
					  static_cast<float>( static_cast<double>( c.y ) - b.com[1] ),
					  static_cast<float>( static_cast<double>( c.z ) - b.com[2] ) };
	const float reach = b3Length( off ) + b3Length( b3AABB_Extents( box ) );
	return b3Length( b3Sub( b.lin, b.fall ) ) + b3Length( b.ang ) * reach;
}

// A shape that has a manifold function here: a sphere (rank 0), a capsule (1)
// or a hull (2); rank -1 for any other.
struct Convex
{
	int rank = -1;
	b3Sphere sphere{};
	b3Capsule capsule{};
	const b3HullData* hull = nullptr;
};

Convex convexOf( b3ShapeId s )
{
	Convex c;
	switch ( b3Shape_GetType( s ) )
	{
		case b3_sphereShape:
			c.rank = 0;
			c.sphere = b3Shape_GetSphere( s );
			break;
		case b3_capsuleShape:
			c.rank = 1;
			c.capsule = b3Shape_GetCapsule( s );
			break;
		case b3_hullShape:
			c.hull = b3Shape_GetHull( s );
			c.rank = c.hull ? 2 : -1;
			break;
		default:
			break;
	}
	return c;
}

// The world transform as Box3D's float bounds functions take it.
b3Transform floatTransform( const b3WorldTransform& xf )
{
	b3Transform t;
	t.p = b3Vec3{ static_cast<float>( xf.p.x ), static_cast<float>( xf.p.y ), static_cast<float>( xf.p.z ) };
	t.q = xf.q;
	return t;
}

b3AABB convexBox( const Convex& c, const b3WorldTransform& xf )
{
	const b3Transform t = floatTransform( xf );
	if ( c.rank == 0 )
		return b3ComputeSphereAABB( &c.sphere, t );
	if ( c.rank == 1 )
		return b3ComputeCapsuleAABB( &c.capsule, t );
	return b3ComputeHullAABB( c.hull, t );
}

bool finiteBox( const b3AABB& b )
{
	return finiteVec( b.lowerBound ) && finiteVec( b.upperBound );
}

// Whether two shapes' filters let them collide, as Box3D's b3ShouldShapesCollide.
bool filtersCollide( const b3Filter& a, const b3Filter& b )
{
	if ( a.groupIndex == b.groupIndex && a.groupIndex != 0 )
		return a.groupIndex > 0;
	return ( a.maskBits & b.categoryBits ) != 0 && ( a.categoryBits & b.maskBits ) != 0;
}

// `local` (in the frame of `xf`) in world space.
void toWorld( const b3WorldTransform& xf, b3Vec3 local, double out[3] )
{
	storePos( xf.p, out );
	const b3Vec3 r = b3RotateVector( xf.q, local );
	out[0] += static_cast<double>( r.x );
	out[1] += static_cast<double>( r.y );
	out[2] += static_cast<double>( r.z );
}

// Collides `a` (at xfA) with `b` (at xfB) and calls emit( pos, normal,
// separation ) for each point that sinks in, in world space with the normal from
// a into b.
template <class Emit>
void collideConvex( const Convex& a, const b3WorldTransform& xfA, const Convex& b, const b3WorldTransform& xfB,
					const Emit& emit )
{
	double pos[3];
	// Box3D's functions take the higher rank first.
	const bool flip = a.rank < b.rank;
	const Convex& first = flip ? b : a;
	const Convex& second = flip ? a : b;
	const b3WorldTransform& xf1 = flip ? xfB : xfA;
	const b3WorldTransform& xf2 = flip ? xfA : xfB;
	const b3Transform t = b3InvMulWorldTransforms( xf1, xf2 );
	b3LocalManifoldPoint points[B3_MAX_MANIFOLD_POINTS];
	b3LocalManifold m{};
	m.points = points;
	b3SimplexCache simplex{};
	b3SATCache sat{};
	const int cap = B3_MAX_MANIFOLD_POINTS;
	if ( first.rank == 0 )
		b3CollideSpheres( &m, cap, &first.sphere, &second.sphere, t );
	else if ( first.rank == 1 && second.rank == 0 )
		b3CollideCapsuleAndSphere( &m, cap, &first.capsule, &second.sphere, t );
	else if ( first.rank == 1 )
		b3CollideCapsules( &m, cap, &first.capsule, &second.capsule, t );
	else if ( second.rank == 0 )
		b3CollideHullAndSphere( &m, cap, first.hull, &second.sphere, t, &simplex );
	else if ( second.rank == 1 )
		b3CollideHullAndCapsule( &m, cap, first.hull, &second.capsule, t, &simplex );
	else
		b3CollideHulls( &m, cap, first.hull, second.hull, t, &sat );
	b3Vec3 n = b3RotateVector( xf1.q, m.normal );
	if ( flip )
		n = b3Neg( n );
	for ( int k = 0; k < m.pointCount && k < cap; ++k )
	{
		if ( !( points[k].separation < 0.0f ) )
			continue;
		toWorld( xf1, points[k].point, pos );
		emit( pos, n, points[k].separation );
	}
}

// The bounds of `a` (at xfA) in the frame of xfB.
b3AABB boxIn( const Convex& a, const b3WorldTransform& xfA, const b3WorldTransform& xfB )
{
	return b3AABB_Transform( b3InvMulWorldTransforms( xfB, xfA ), convexBox( a, b3WorldTransform_identity ) );
}

bool collectTriangle( b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, int /*triangleIndex*/, void* context )
{
	std::vector<b3Vec3>& out = *static_cast<std::vector<b3Vec3>*>( context );
	out.push_back( v1 );
	out.push_back( v2 );
	out.push_back( v3 );
	return true;
}

// Collides `a` (at xfA) with triangles (three points each, in the frame of
// xfB), as collideConvex. Each triangle alone: no ghost edges are left out.
template <class Emit>
void collideTriangles( const Convex& a, const b3WorldTransform& xfA, const std::vector<b3Vec3>& triangles,
					   const b3WorldTransform& xfB, const Emit& emit )
{
	double pos[3];
	const b3Transform toA = b3InvMulWorldTransforms( xfA, xfB );
	b3LocalManifoldPoint points[kTrianglePoints];
	for ( size_t i = 0; i + 2 < triangles.size(); i += 3 )
	{
		const b3Vec3 v[3] = { b3TransformPoint( toA, triangles[i] ), b3TransformPoint( toA, triangles[i + 1] ),
							  b3TransformPoint( toA, triangles[i + 2] ) };
		b3LocalManifold m{};
		m.points = points;
		b3SimplexCache simplex{};
		b3SATCache sat{};
		if ( a.rank == 0 )
			b3CollideTriangleAndSphere( &m, kTrianglePoints, v, &a.sphere );
		else if ( a.rank == 1 )
			b3CollideTriangleAndCapsule( &m, kTrianglePoints, v, &a.capsule, &simplex );
		else
			b3CollideTriangleAndHull( &m, kTrianglePoints, v[0], v[1], v[2], a.hull, &sat, false );
		// The normal points from the triangle into `a`.
		const b3Vec3 n = b3Neg( b3RotateVector( xfA.q, m.normal ) );
		for ( int k = 0; k < m.pointCount && k < kTrianglePoints; ++k )
		{
			if ( !( points[k].separation < 0.0f ) )
				continue;
			toWorld( xfA, points[k].point, pos );
			emit( pos, n, points[k].separation );
		}
	}
}

// Collides `a` (at xfA) with `mesh` (at xfB), as collideConvex.
template <class Emit>
void collideMesh( const Convex& a, const b3WorldTransform& xfA, const b3Mesh& mesh, const b3WorldTransform& xfB,
				  const Emit& emit )
{
	if ( a.rank == 1 )
	{
		// Box3D has no mesh function for a capsule: its triangles one by one.
		std::vector<b3Vec3> triangles;
		b3QueryMesh( &mesh, boxIn( a, xfA, xfB ), collectTriangle, &triangles );
		collideTriangles( a, xfA, triangles, xfB, emit );
		return;
	}
	double pos[3];
	const b3Transform aToMesh = b3InvMulWorldTransforms( xfB, xfA );
	b3Manifold manifolds[B3_MAX_MANIFOLDS];
	const int count =
		a.rank == 2 ? b3CollideMeshAndHull( manifolds, B3_MAX_MANIFOLDS, &mesh, a.hull, aToMesh, false, true )
					: b3CollideMeshAndSphere( manifolds, B3_MAX_MANIFOLDS, &mesh, &a.sphere, aToMesh, false, true );
	for ( int m = 0; m < count; ++m )
	{
		const b3Manifold& mf = manifolds[m];
		// The normal points from the mesh into `a`.
		const b3Vec3 n = b3Neg( b3RotateVector( xfB.q, mf.normal ) );
		for ( int k = 0; k < mf.pointCount && k < B3_MAX_MANIFOLD_POINTS; ++k )
		{
			const b3ManifoldPoint& p = mf.points[k];
			if ( !( p.separation < 0.0f ) )
				continue;
			toWorld( xfB, p.anchorA, pos );
			emit( pos, n, p.separation );
		}
	}
}

bool collectChild( const b3CompoundData* /*compound*/, int childIndex, void* context )
{
	static_cast<std::vector<int>*>( context )->push_back( childIndex );
	return true;
}

// Collides `a` (at xfA) with shape `sb` (at xfB), as collideConvex. False when no
// function here takes the pair.
template <class Emit>
bool collidePair( const Convex& a, const b3WorldTransform& xfA, b3ShapeId sb, const b3WorldTransform& xfB,
				  const Emit& emit )
{
	switch ( b3Shape_GetType( sb ) )
	{
		case b3_meshShape:
			collideMesh( a, xfA, b3Shape_GetMesh( sb ), xfB, emit );
			return true;
		case b3_heightShape:
		{
			const b3HeightFieldData* field = b3Shape_GetHeightField( sb );
			if ( !field )
				return false;
			std::vector<b3Vec3> triangles;
			b3QueryHeightField( field, boxIn( a, xfA, xfB ), collectTriangle, &triangles );
			collideTriangles( a, xfA, triangles, xfB, emit );
			return true;
		}
		case b3_compoundShape:
		{
			const b3CompoundData* compound = b3Shape_GetCompound( sb );
			if ( !compound )
				return false;
			std::vector<int> children;
			b3QueryCompound( compound, boxIn( a, xfA, xfB ), collectChild, &children );
			for ( const int i : children )
			{
				const b3ChildShape child = b3GetCompoundChild( compound, i );
				const b3WorldTransform xfChild = b3MulWorldTransforms( xfB, child.transform );
				Convex c;
				switch ( child.type )
				{
					case b3_sphereShape:
						c.rank = 0;
						c.sphere = child.sphere;
						break;
					case b3_capsuleShape:
						c.rank = 1;
						c.capsule = child.capsule;
						break;
					case b3_hullShape:
						c.hull = child.hull;
						c.rank = c.hull ? 2 : -1;
						break;
					case b3_meshShape:
						collideMesh( a, xfA, child.mesh, xfChild, emit );
						break;
					default:
						break;
				}
				if ( c.rank >= 0 )
					collideConvex( a, xfA, c, xfChild, emit );
			}
			return true;
		}
		default:
			break;
	}
	const Convex b = convexOf( sb );
	if ( b.rank < 0 )
		return false;
	collideConvex( a, xfA, b, xfB, emit );
	return true;
}

bool collectShape( b3ShapeId shape, void* context )
{
	static_cast<std::vector<b3ShapeId>*>( context )->push_back( shape );
	return true;
}

bool collectProxy( int /*proxyId*/, uint64_t userData, void* context )
{
	static_cast<std::vector<size_t>*>( context )->push_back( static_cast<size_t>( userData ) );
	return true;
}

} // namespace

float Box3DWorld::hitSpeedThreshold() const
{
	const float s = settings().impactMinSpeed;
	return s > 0.0f ? s : b3DefaultWorldDef().hitEventThreshold;
}

int Box3DWorld::trialContacts( const std::vector<BodyHandle>& bodies, float dt, float margin,
							   std::vector<TrialContact>& out, float minApproach ) const
{
	if ( !isValid() || bodies.empty() || !( dt > 0.0f ) || !std::isfinite( dt ) )
		return 0;
	const size_t before = out.size();
	const b3WorldId world = myImpl->worldId;
	const b3Vec3 gravity = b3World_GetGravity( world );
	std::vector<BodyHandle> mine( bodies );
	std::sort( mine.begin(), mine.end() );
	mine.erase( std::unique( mine.begin(), mine.end() ), mine.end() );
	const auto isMine = [&mine]( BodyHandle h ) { return std::binary_search( mine.begin(), mine.end(), h ); };
	std::unordered_map<BodyHandle, TrialBody> trial;
	const auto trialOf = [&]( b3BodyId id, BodyHandle h ) -> const TrialBody& {
		auto it = trial.find( h );
		if ( it == trial.end() )
			it = trial.emplace( h, trialBody( id, dt, gravity ) ).first;
		return it->second;
	};

	// The structure's shapes where the trial leaves them; `all` holds them there
	// and where they are now.
	struct Moved
	{
		b3ShapeId shape;
		BodyHandle body;
		Convex convex;
		b3AABB box;
		float speed; // speedBound
	};
	std::vector<Moved> moved;
	std::vector<b3ShapeId> shapes;
	std::vector<b3JointId> joints;
	// Each body of the structure's joints that turn collision off: the body at
	// their other end.
	std::vector<std::pair<BodyHandle, BodyHandle>> unjoined;
	b3AABB all{};
	bool anyMoves = false;
	for ( const BodyHandle h : mine )
	{
		const b3BodyId id = b3LoadBodyId( h );
		if ( !h || !b3Body_IsValid( id ) || !b3Body_IsEnabled( id ) )
			continue;
		const TrialBody& tb = trialOf( id, h );
		anyMoves = anyMoves || tb.moves;
		joints.resize( static_cast<size_t>( std::max( b3Body_GetJointCount( id ), 0 ) ) );
		const int jointCount =
			joints.empty() ? 0 : b3Body_GetJoints( id, joints.data(), static_cast<int>( joints.size() ) );
		for ( int i = 0; i < jointCount; ++i )
		{
			const b3JointId j = joints[static_cast<size_t>( i )];
			if ( b3Joint_GetCollideConnected( j ) )
				continue;
			const BodyHandle a = b3StoreBodyId( b3Joint_GetBodyA( j ) ), b = b3StoreBodyId( b3Joint_GetBodyB( j ) );
			unjoined.emplace_back( h, a == h ? b : a );
		}
		const int n = bodyShapes( id, shapes );
		for ( int i = 0; i < n; ++i )
		{
			const b3ShapeId s = shapes[static_cast<size_t>( i )];
			if ( b3Shape_IsSensor( s ) )
				continue;
			const Convex c = convexOf( s );
			if ( c.rank < 0 )
				continue;
			const b3AABB box = convexBox( c, tb.xf );
			if ( !finiteBox( box ) )
				continue;
			const b3AABB both = b3AABB_Union( box, b3Shape_GetAABB( s ) );
			all = moved.empty() ? both : b3AABB_Union( all, both );
			moved.push_back( { s, h, c, box, speedBound( tb, box ) } );
		}
	}
	if ( moved.empty() )
		return 0;
	std::sort( unjoined.begin(), unjoined.end() );
	const float grow = std::isfinite( margin ) ? std::max( margin, 0.0f ) : 0.0f;
	all.lowerBound = b3Sub( all.lowerBound, b3Vec3{ grow, grow, grow } );
	all.upperBound = b3Add( all.upperBound, b3Vec3{ grow, grow, grow } );
	if ( !finiteBox( all ) )
		return 0;

	// The other shapes near it, where the trial leaves them.
	struct Other
	{
		b3ShapeId shape;
		BodyHandle body;
		b3AABB box;
		float speed; // speedBound
	};
	std::vector<Other> others;
	std::vector<b3ShapeId> found;
	b3World_OverlapAABB( world, all, b3DefaultQueryFilter(), collectShape, &found );
	bool otherMoves = false;
	for ( const b3ShapeId s : found )
	{
		const b3BodyId body = b3Shape_GetBody( s );
		const BodyHandle h = b3StoreBodyId( body );
		if ( isMine( h ) || b3Shape_IsSensor( s ) )
			continue;
		const b3ShapeType type = b3Shape_GetType( s );
		const TrialBody& tb = trialOf( body, h );
		otherMoves = otherMoves || tb.moves;
		// Height fields and compounds are only on static bodies, which stay.
		b3AABB box = b3Shape_GetAABB( s );
		if ( tb.moves )
		{
			if ( type == b3_meshShape )
			{
				const b3Mesh mesh = b3Shape_GetMesh( s );
				box = b3ComputeMeshAABB( mesh.data, floatTransform( tb.xf ), mesh.scale );
			}
			else if ( const Convex c = convexOf( s ); c.rank >= 0 )
				box = convexBox( c, tb.xf );
		}
		if ( finiteBox( box ) )
			others.push_back( { s, h, box, speedBound( tb, box ) } );
	}
	// Nothing moves: the step changes nothing between them.
	if ( others.empty() || ( !anyMoves && !otherMoves ) )
		return 0;

	const std::vector<NoCollideEntry>& noCollide = myImpl->noCollide;
	const bool slowOut = minApproach > 0.0f;
	const auto tryPair = [&]( const Moved& a, const Other& b ) {
		// No point of the pair can close as fast as asked.
		if ( slowOut && !( a.speed + b.speed > minApproach ) )
			return;
		if ( !b3AABB_Overlaps( a.box, b.box ) ||
			 !filtersCollide( b3Shape_GetFilter( a.shape ), b3Shape_GetFilter( b.shape ) ) )
			return;
		const int group = noCollideGroupOf( noCollide, a.body );
		if ( group != 0 && group == noCollideGroupOf( noCollide, b.body ) )
			return;
		// Joined by a joint that turns their collision off, as Box3D's own pairs.
		if ( std::binary_search( unjoined.begin(), unjoined.end(), std::make_pair( a.body, b.body ) ) )
			return;
		const TrialBody& ta = trial.at( a.body );
		const TrialBody& tbody = trial.at( b.body );
		// Neither moves (asleep or static): the step changes nothing between them.
		if ( !ta.moves && !tbody.moves )
			return;
		const b3BodyId otherId = b3LoadBodyId( b.body );
		collidePair( a.convex, ta.xf, b.shape, tbody.xf, [&]( const double pos[3], b3Vec3 n, float separation ) {
			TrialContact c;
			c.body = a.body;
			c.other = b.body;
			c.shape = b3StoreShapeId( a.shape );
			c.otherShape = b3StoreShapeId( b.shape );
			c.otherUserData = b3Body_GetUserData( otherId );
			for ( int k = 0; k < 3; ++k )
				c.pos[k] = pos[k];
			storeVec3( n, c.normal );
			c.separation = separation;
			c.approach = b3Dot( b3Sub( velocityAt( ta, pos ), velocityAt( tbody, pos ) ), n );
			c.ownApproach = c.approach - b3Dot( b3Sub( ta.fall, tbody.fall ), n );
			if ( slowOut && !( c.ownApproach > minApproach ) )
				return;
			out.push_back( c );
		} );
	};
	if ( others.size() <= kTrialBruteOthers )
	{
		for ( const Moved& a : moved )
			for ( const Other& b : others )
				tryPair( a, b );
	}
	else
	{
		b3DynamicTree tree = b3DynamicTree_Create( static_cast<int>( others.size() ) );
		for ( size_t i = 0; i < others.size(); ++i )
			b3DynamicTree_CreateProxy( &tree, others[i].box, B3_DEFAULT_CATEGORY_BITS, static_cast<uint64_t>( i ) );
		std::vector<size_t> near;
		for ( const Moved& a : moved )
		{
			near.clear();
			b3DynamicTree_Query( &tree, a.box, B3_DEFAULT_MASK_BITS, false, collectProxy, &near );
			// The tree's order is its own: the points go in the others' order.
			std::sort( near.begin(), near.end() );
			for ( const size_t i : near )
				tryPair( a, others[i] );
		}
		b3DynamicTree_Destroy( &tree );
	}
	return static_cast<int>( out.size() - before );
}

} // namespace b3dop
