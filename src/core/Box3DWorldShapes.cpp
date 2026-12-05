// Box3DWorldShapes.cpp
//
// Box3DWorld's shapes: creating them on a body (box, sphere, capsule, cylinder,
// hull, mesh, height field), copying and destroying them, their outlines,
// filters and bounds.
#include "Box3DDebug.h"
#include "Box3DShapes.h"
#include "Box3DWorldHulls.h"
#include "Box3DWorldInternal.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace b3dop
{

namespace
{

// Where copyShapesByHandle puts a shape on its new body.
b3Transform copiedShapeTransform( const float center[3], const float rotXYZW[4] )
{
	float rot[4] = { rotXYZW[0], rotXYZW[1], rotXYZW[2], rotXYZW[3] };
	sanitizeQuat( rot ); // Box3D asserts on a non-unit quaternion
	b3Transform local;
	local.p = makeVec3( center );
	local.q = makeQuat( rot );
	return local;
}

// Scratch for a body's shapes (reused, so a call does not allocate).
thread_local std::vector<b3ShapeId> tShapes;
} // namespace

namespace
{

// Null, or a rotation within float noise of identity (qx, qy, qz ~ 0, w ~ +-1).
bool isIdentityRotation( const float q[4] )
{
	return !q || ( std::fabs( q[0] ) < 1e-6f && std::fabs( q[1] ) < 1e-6f && std::fabs( q[2] ) < 1e-6f );
}

// A capsule along the shape's Y, turned by `rotationXYZW` and moved by `center`
// (either may be null).
b3Capsule makeCapsule( float radius, float halfLength, const float center[3], const float rotationXYZW[4] )
{
	const float c[3] = { center ? center[0] : 0.0f, center ? center[1] : 0.0f, center ? center[2] : 0.0f };
	float axis[3] = { 0.0f, 1.0f, 0.0f };
	if ( !isIdentityRotation( rotationXYZW ) )
	{
		const b3Vec3 up = { 0.0f, 1.0f, 0.0f };
		const b3Vec3 r = b3RotateVector( cleanQuat( rotationXYZW ), up );
		axis[0] = r.x;
		axis[1] = r.y;
		axis[2] = r.z;
	}
	b3Capsule capsule;
	capsule.center1.x = c[0] - halfLength * axis[0];
	capsule.center1.y = c[1] - halfLength * axis[1];
	capsule.center1.z = c[2] - halfLength * axis[2];
	capsule.center2.x = c[0] + halfLength * axis[0];
	capsule.center2.y = c[1] + halfLength * axis[1];
	capsule.center2.z = c[2] + halfLength * axis[2];
	capsule.radius = radius;
	return capsule;
}

b3Filter toB3Filter( const CollisionFilter& f )
{
	b3Filter out = b3DefaultFilter();
	out.categoryBits = f.category;
	out.maskBits = f.mask;
	out.groupIndex = f.group;
	return out;
}

// The body's settings, with an interned override's (Impl::internOverrides) in
// place of the fields it sets.
b3ShapeDef shapeDefFor( const BodySettings& b, bool updateMass, const ShapeOverrides* o = nullptr )
{
	const BodyProps& p = b.props;
	float tangent[3];
	b3ShapeDef def = b3DefaultShapeDef();
	def.updateBodyMass = updateMass; // false: the caller applies the mass afterwards
	def.density = p.density * ( o ? o->densityScale : 1.0f );
	// Box3D's user data is not const; it is only read back (shapeOverrides).
	def.userData = const_cast<ShapeOverrides*>( o );
	def.baseMaterial.friction = o && o->has( ShapeOverrides::Friction ) ? o->friction : p.friction;
	def.baseMaterial.restitution = o && o->has( ShapeOverrides::Restitution ) ? o->restitution : p.restitution;
	def.baseMaterial.rollingResistance =
		o && o->has( ShapeOverrides::RollingResistance ) ? o->rollingResistance : nonNegOr( p.rollingResistance );
	cleanTangent( o && o->has( ShapeOverrides::TangentVelocity ) ? o->tangentVelocity : p.tangentVelocity, tangent );
	def.baseMaterial.tangentVelocity = makeVec3( tangent );
	def.filter = toB3Filter( o ? o->filterOver( p.filter ) : p.filter );
	def.enableHitEvents = true; // for the Impacts speed filter; costs nothing without a threshold
	// Begin / end touch events (getTouchEvents): a push per contact that starts or stops touching. A contact has
	// them when either of its shapes does, so a static shape needs none.
	def.enableContactEvents = true;
	def.enableCustomFiltering = true; // setNoCollideGroups; a world without any has no callback
	return def;
}

// An override cleaned for Box3D, its unset fields at their defaults so equal
// sets compare and hash alike (+ 0.0f turns -0 into 0).
ShapeOverrides cleanOverrides( const ShapeOverrides& in )
{
	ShapeOverrides o;
	o.densityScale = ( std::isfinite( in.densityScale ) && in.densityScale >= 0.0f ? in.densityScale : 1.0f ) + 0.0f;
	const auto material = [&]( ShapeOverrides::Field f, float v, float& out ) {
		if ( in.has( f ) && std::isfinite( v ) )
		{
			out = std::max( v, 0.0f ) + 0.0f;
			o.set |= f;
		}
	};
	material( ShapeOverrides::Friction, in.friction, o.friction );
	material( ShapeOverrides::Restitution, in.restitution, o.restitution );
	material( ShapeOverrides::RollingResistance, in.rollingResistance, o.rollingResistance );
	if ( in.has( ShapeOverrides::TangentVelocity ) && finite3( in.tangentVelocity ) )
	{
		for ( int i = 0; i < 3; ++i )
			o.tangentVelocity[i] = in.tangentVelocity[i] + 0.0f;
		o.set |= ShapeOverrides::TangentVelocity;
	}
	o.set |= in.set & ( ShapeOverrides::Category | ShapeOverrides::Mask | ShapeOverrides::Group );
	o.filter = in.filterOver( CollisionFilter() );
	return o;
}

} // namespace

const ShapeOverrides* Box3DWorld::Impl::internOverrides( const ShapeOverrides* in )
{
	if ( !in )
		return nullptr;
	const ShapeOverrides o = cleanOverrides( *in );
	if ( o.set == 0 && o.densityScale == 1.0f )
		return nullptr;
	const uint64_t key = hashShapeOverrides( o );
	const auto range = shapeTags.equal_range( key );
	for ( auto it = range.first; it != range.second; ++it )
		if ( *it->second == o )
		{
			++it->second->users;
			return it->second.get();
		}
	auto pooled = std::make_unique<PooledOverrides>();
	static_cast<ShapeOverrides&>( *pooled ) = o;
	pooled->key = key;
	pooled->users = 1;
	return shapeTags.emplace( key, std::move( pooled ) )->second.get();
}

void Box3DWorld::Impl::retainOverrides( const ShapeOverrides* o )
{
	if ( !o )
		return;
	const auto range = shapeTags.equal_range( static_cast<const PooledOverrides*>( o )->key );
	for ( auto it = range.first; it != range.second; ++it )
		if ( it->second.get() == o )
		{
			++it->second->users;
			return;
		}
}

void Box3DWorld::Impl::releaseOverrides( const ShapeOverrides* o )
{
	if ( !o )
		return;
	const auto range = shapeTags.equal_range( static_cast<const PooledOverrides*>( o )->key );
	for ( auto it = range.first; it != range.second; ++it )
		if ( it->second.get() == o )
		{
			if ( --it->second->users <= 0 )
				shapeTags.erase( it );
			return;
		}
}

void Box3DWorld::Impl::releaseTag( const MeshTag& tag )
{
	releaseOverrides( tag.own );
	for ( const ShapeOverrides* slot : tag.slots )
		releaseOverrides( slot );
}

void Box3DWorld::Impl::releaseShapeOverrides( b3ShapeId s )
{
	if ( !shapeTags.empty() && b3Shape_GetType( s ) != b3_meshShape )
		releaseOverrides( shapeOverrides( s ) );
}

bool Box3DWorld::Impl::keptIfMade( b3ShapeId made, const ShapeOverrides* o )
{
	if ( !B3_IS_NULL( made ) )
		return true;
	releaseOverrides( o );
	return false;
}

int Box3DWorld::overrideSetCount() const
{
	return static_cast<int>( myImpl->shapeTags.size() );
}

bool Box3DWorld::createShape( BodyHandle h, const BodySettings& body, const ShapeSpec& shape, bool updateMass,
							  const ShapeOverrides* overrides )
{
	switch ( shape.type )
	{
		case ShapeType::Sphere:
			return sphereShape( h, body, shape.radius, shape.center, updateMass, overrides );
		case ShapeType::Capsule:
			return capsuleShape( h, body, shape.radius, shape.halfLength, shape.center, shape.rot, updateMass,
								 overrides );
		case ShapeType::Cylinder:
			return cylinderShape( h, body, shape.radius, shape.halfLength, shape.center, shape.rot, updateMass,
								  overrides );
		case ShapeType::Plane:
		{
			// A ground slab with its top through the body origin, facing its +Y
			// (static bodies only).
			if ( !h || b3Body_GetType( b3LoadBodyId( h ) ) != b3_staticBody )
				return false;
			// The spec's half extents are the ground's size (groundSpec); its top is
			// the body's y = 0.
			const float below[3] = { 0.0f, -shape.halfExtents[1], 0.0f };
			return boxShape( h, body, shape.halfExtents, below, nullptr, updateMass );
		}
		default:
			return boxShape( h, body, shape.halfExtents, shape.center, shape.rot, updateMass, overrides );
	}
}

bool Box3DWorld::createHullShape( BodyHandle h, const BodySettings& body, HullId hullId, bool updateMass,
								  const ShapeOverrides* overrides )
{
	const HullRef hull = h ? myImpl->heldHull( hullId ) : nullptr;
	if ( !hull )
		return false;
	const ShapeOverrides* o = myImpl->internOverrides( overrides );
	const b3ShapeDef def = shapeDefFor( body, updateMass, o );
	return myImpl->keptIfMade( b3CreateHullShape( b3LoadBodyId( h ), &def, hull->hull ),
							   o ); // added to the world's database
}

void BakedShapes::clear()
{
	for ( void* hull : myHulls )
		if ( hull )
			b3DestroyHull( static_cast<b3HullData*>( hull ) );
	myHulls.clear();
}

void Box3DWorld::bakeShapesByHandle( BodyHandle src, const float center[3], const float rotXYZW[4],
									 BakedShapes& out ) const
{
	out.clear();
	if ( !src || !center || !rotXYZW || !finite3( center ) || !finite3( rotXYZW ) || !std::isfinite( rotXYZW[3] ) )
		return;
	std::vector<b3ShapeId> shapes;
	const int got = bodyShapes( b3LoadBodyId( src ), shapes );
	const b3Transform local = copiedShapeTransform( center, rotXYZW );
	// Creation order, as copyShapesByHandle.
	for ( int i = got - 1; i >= 0; --i )
	{
		const b3ShapeId s = shapes[static_cast<size_t>( i )];
		out.myHulls.push_back( b3Shape_GetType( s ) == b3_hullShape
								   ? b3CloneAndTransformHull( b3Shape_GetHull( s ), local, b3Vec3_one )
								   : nullptr );
	}
}

int Box3DWorld::copyShapesByHandle( BodyHandle src, BodyHandle dst, const float center[3], const float rotXYZW[4],
									const BakedShapes* baked )
{
	if ( !src || !dst || src == dst || !center || !rotXYZW || !finite3( center ) || !finite3( rotXYZW ) ||
		 !std::isfinite( rotXYZW[3] ) )
		return -1;
	const b3BodyId from = b3LoadBodyId( src ), to = b3LoadBodyId( dst );
	std::vector<b3ShapeId> shapes;
	const int got = bodyShapes( from, shapes );
	// Box3D lists shapes newest first: copy in creation order.
	std::reverse( shapes.begin(), shapes.begin() + got );
	for ( int i = 0; i < got; ++i )
	{
		const b3ShapeType type = b3Shape_GetType( shapes[static_cast<size_t>( i )] );
		if ( type != b3_hullShape && type != b3_sphereShape && type != b3_capsuleShape )
			return -1; // meshes, planes...: nothing is copied
	}
	const b3Transform local = copiedShapeTransform( center, rotXYZW );
	int added = 0;
	for ( int i = 0; i < got; ++i )
	{
		const b3ShapeId s = shapes[static_cast<size_t>( i )];
		b3ShapeDef def = b3DefaultShapeDef();
		def.updateBodyMass = false; // the caller applies the mass once
		def.density = b3Shape_GetDensity( s );
		def.userData = b3Shape_GetUserData( s ); // its ShapeOverrides, shared
		def.baseMaterial = b3Shape_GetSurfaceMaterial( s );
		def.filter = b3Shape_GetFilter( s );
		def.enableHitEvents = true;
		def.enableContactEvents = true;
		def.enableCustomFiltering = true;
		b3ShapeId made = b3_nullShapeId;
		switch ( b3Shape_GetType( s ) )
		{
			case b3_hullShape:
			{
				const size_t k = static_cast<size_t>( i );
				const void* hull = baked && k < baked->myHulls.size() ? baked->myHulls[k] : nullptr;
				made = hull ? b3CreateHullShape( to, &def, static_cast<const b3HullData*>( hull ) )
							: b3CreateTransformedHullShape( to, &def, b3Shape_GetHull( s ), local, b3Vec3_one );
				break;
			}
			case b3_sphereShape:
			{
				b3Sphere sphere = b3Shape_GetSphere( s );
				sphere.center = b3Add( local.p, b3RotateVector( local.q, sphere.center ) );
				made = b3CreateSphereShape( to, &def, &sphere );
				break;
			}
			default:
			{
				b3Capsule capsule = b3Shape_GetCapsule( s );
				capsule.center1 = b3Add( local.p, b3RotateVector( local.q, capsule.center1 ) );
				capsule.center2 = b3Add( local.p, b3RotateVector( local.q, capsule.center2 ) );
				made = b3CreateCapsuleShape( to, &def, &capsule );
				break;
			}
		}
		if ( B3_IS_NULL( made ) )
			return -1; // the caller drops the partly built body
		myImpl->retainOverrides( shapeOverrides( s ) );
		++added;
	}
	return added;
}

// How much worse than at its best a kept tree may get before the mesh is built anew.
constexpr float kMaxRefitCostRatio = 1.5f;

bool Box3DWorld::Impl::refitRetiredMesh( const std::vector<b3Vec3>& verts, SharedMesh& made )
{
	const auto it = retiredMeshes.find( made.topologyKey );
	if ( it == retiredMeshes.end() || it->second.empty() )
		return false;
	SharedMesh& old = it->second.front();
	if ( old.xyz.size() != made.xyz.size() || old.tris != made.tris || old.slots != made.slots )
		return false;
	const float best = old.treeCost > 0.0f ? old.treeCost : b3GetMeshTreeCost( old.data );
	made.data =
		b3RefitMesh( old.data, verts.data(), static_cast<int>( verts.size() ), old.skipped.data(),
					 static_cast<int>( old.skipped.size() / 3 ), kMaxRefitCostRatio * best, old.topology.get() );
	if ( made.data )
	{
		made.treeCost = std::min( best, b3GetMeshTreeCost( made.data ) );
		made.skipped = std::move( old.skipped );
		// Found once a refit has worked, so a mesh whose refits fail never pays for it.
		made.topology =
			old.topology ? std::move( old.topology ) : decltype( made.topology )( b3CreateMeshTopology( made.data ) );
		++meshRefits;
	}
	b3DestroyMesh( old.data );
	it->second.pop_front();
	return made.data != nullptr;
}

bool Box3DWorld::Impl::buildMesh( std::vector<b3Vec3>& verts, SharedMesh& made ) const
{
	const size_t triangleCount = made.tris.size() / 3;
	std::vector<int> degenerate( triangleCount );
	b3MeshDef def = {};
	def.vertices = verts.data();
	def.stride = 0;
	def.indices = made.tris.data();
	def.materialIndices = made.slots.empty() ? nullptr : made.slots.data();
	def.vertexCount = static_cast<int>( verts.size() );
	def.triangleCount = static_cast<int>( triangleCount );
	def.weldVertices = made.weld > 0.0f;
	def.weldTolerance = made.weld;
	def.useMedianSplit = meshesChange; // a third less time to build, and a slightly worse tree
	def.identifyEdges = true;		   // smooth rolling over triangle edges (less ghost collisions)
	made.data = b3CreateMesh( &def, degenerate.data(), def.triangleCount );
	if ( !made.data )
		return false;
	degenerate.resize( static_cast<size_t>( made.data->degenerateCount ) );
	for ( const int t : degenerate )
	{
		const int32_t* tri = made.tris.data() + static_cast<size_t>( t ) * 3;
		made.skipped.insert( made.skipped.end(), tri, tri + 3 );
	}
	return true;
}

Box3DWorld::Impl::SharedMesh* Box3DWorld::Impl::acquireMesh( const float* xyz, int vertexCount,
															 const int32_t* triangles, int triangleCount,
															 float weldTolerance, const uint8_t* slotIndices,
															 uint64_t& keyOut )
{
	const size_t floatCount = static_cast<size_t>( vertexCount ) * 3;
	const size_t indexCount = static_cast<size_t>( triangleCount ) * 3;
	const size_t slotBytes = slotIndices ? static_cast<size_t>( triangleCount ) : 0;

	// The same mesh (vertices, indices, weld, material slots) on another body
	// shares one b3MeshData: Box3D only points at it, and the scale and the
	// slots' materials are the shape's own. A hash match is checked against the
	// mesh's own copy of what it was built from; a different mesh with the same
	// hash takes the next free key.
	const float weld = weldTolerance > 0.0f ? weldTolerance : 0.0f;
	uint64_t topologyKey = hashBytes( kHashSeed, triangles, indexCount * sizeof( int32_t ) );
	if ( slotBytes )
		topologyKey = hashBytes( mixHash( topologyKey, 0x5107ull ), slotIndices, slotBytes );
	uint64_t key = mixHash( hashFloats( xyz, floatCount ), topologyKey );
	key = mixHash( key, static_cast<uint64_t>( std::hash<float>()( weld ) ) );
	for ( ;; ++key )
	{
		const auto it = sharedMeshes.find( key );
		if ( it == sharedMeshes.end() )
			break;
		const SharedMesh& m = it->second;
		if ( m.weld == weld && m.xyz.size() == floatCount && m.tris.size() == indexCount &&
			 m.slots.size() == slotBytes && std::memcmp( m.xyz.data(), xyz, floatCount * sizeof( float ) ) == 0 &&
			 std::memcmp( m.tris.data(), triangles, indexCount * sizeof( int32_t ) ) == 0 &&
			 ( slotBytes == 0 || std::memcmp( m.slots.data(), slotIndices, slotBytes ) == 0 ) )
		{
			keyOut = key;
			return &sharedMeshes.find( key )->second;
		}
	}

	std::vector<b3Vec3> verts( static_cast<size_t>( vertexCount ) );
	for ( int i = 0; i < vertexCount; ++i )
		verts[static_cast<size_t>( i )] = makeVec3( xyz + 3 * i );
	SharedMesh made;
	made.xyz.assign( xyz, xyz + floatCount );
	made.tris.assign( triangles, triangles + indexCount );
	if ( slotBytes )
		made.slots.assign( slotIndices, slotIndices + slotBytes );
	made.weld = weld;
	made.topologyKey = topologyKey;
	if ( !( weld == 0.0f && refitRetiredMesh( verts, made ) ) && !buildMesh( verts, made ) )
		return nullptr;
	SharedMesh& shared = sharedMeshes[key];
	shared = std::move( made );
	keyOut = key;
	return &shared;
}

void Box3DWorld::Impl::dropUnusedMesh( uint64_t key )
{
	const auto it = sharedMeshes.find( key );
	if ( it != sharedMeshes.end() && it->second.users <= 0 )
	{
		b3DestroyMesh( it->second.data );
		sharedMeshes.erase( it );
	}
}

namespace
{

// The checks createMeshShape and createCompoundShape make of a mesh's input:
// Box3D asserts on non-finite vertices or out-of-range indices. Per-triangle
// slots: Box3D clamps an index past the table, but the setters walk the table,
// so refuse instead.
bool validMeshInput( const float* xyz, int vertexCount, const int32_t* triangles, int triangleCount,
					 const MeshMaterials* materials )
{
	if ( !xyz || !triangles || vertexCount < 3 || triangleCount < 1 )
		return false;
	const size_t indexCount = static_cast<size_t>( triangleCount ) * 3;
	for ( int i = 0; i < vertexCount; ++i )
		if ( !finite3( xyz + 3 * i ) )
			return false;
	for ( size_t i = 0; i < indexCount; ++i )
		if ( triangles[i] < 0 || triangles[i] >= vertexCount )
			return false;
	if ( materials && ( materials->slotCount < 0 || materials->slotCount > kMaxMeshMaterialSlots ||
						( materials->slotCount > 0 && !materials->slots ) ) )
		return false;
	if ( materials && materials->indices && materials->slotCount > 0 )
		for ( int t = 0; t < triangleCount; ++t )
			if ( materials->indices[t] > materials->slotCount )
				return false;
	return true;
}

} // namespace

bool Box3DWorld::createMeshShape( BodyHandle h, const BodySettings& body, const float* xyz, int vertexCount,
								  const int32_t* triangles, int triangleCount, float weldTolerance,
								  const float scale[3], const MeshMaterials* materials,
								  const ShapeOverrides* overrides )
{
	if ( !h || !validMeshInput( xyz, vertexCount, triangles, triangleCount, materials ) )
		return false;
	// Static or kinematic bodies only (a triangle mesh has no volume or mass):
	// refuse a dynamic one.
	if ( b3Body_GetType( b3LoadBodyId( h ) ) == b3_dynamicBody )
		return false;
	if ( scale && ( !finite3( scale ) || !( scale[0] > 0.0f ) || !( scale[1] > 0.0f ) || !( scale[2] > 0.0f ) ) )
		return false;
	const bool slotted = materials && materials->indices && materials->slotCount > 0;

	uint64_t key = 0;
	Impl::SharedMesh* shared = myImpl->acquireMesh( xyz, vertexCount, triangles, triangleCount, weldTolerance,
													slotted ? materials->indices : nullptr, key );
	if ( !shared )
		return false;
	b3MeshData* mesh = shared->data;

	// Slot 0 is the mesh's own material, slot k that with slot k's fields.
	std::unique_ptr<MeshTag> tag;
	const ShapeOverrides* own = myImpl->internOverrides( overrides );
	b3ShapeDef sdef = shapeDefFor( body, false, own );
	std::vector<b3SurfaceMaterial> table;
	if ( slotted || own )
	{
		tag = std::make_unique<MeshTag>();
		tag->own = own;
		sdef.userData = tag.get();
	}
	if ( slotted )
	{
		table.assign( static_cast<size_t>( materials->slotCount ) + 1, sdef.baseMaterial );
		for ( int k = 0; k < materials->slotCount; ++k )
		{
			const ShapeOverrides* slot = myImpl->internOverrides( &materials->slots[k] );
			tag->slots.push_back( slot );
			applySurface( slot, table[static_cast<size_t>( k ) + 1] );
		}
		sdef.materials = table.data();
		sdef.materialCount = static_cast<int>( table.size() );
	}
	const b3ShapeId shape = b3CreateMeshShape( b3LoadBodyId( h ), &sdef, mesh, scale ? makeVec3( scale ) : b3Vec3_one );
	if ( B3_IS_NULL( shape ) )
	{
		if ( tag )
			myImpl->releaseTag( *tag );
		myImpl->dropUnusedMesh( key );
		return false;
	}
	++shared->users;
	Impl::OwnedGeometry& owned = myImpl->bodyGeometry[h];
	owned.meshKeys.push_back( key );
	if ( tag )
		owned.meshTags.push_back( std::move( tag ) );
	return true;
}

namespace
{

// A compound child's box, sphere, capsule or cylinder: finite numbers, sizes above zero (a capsule's straight
// section may be zero).
bool validChildSpec( const ShapeSpec& s )
{
	if ( !finite3( s.center ) || !finite3( s.rot ) || !std::isfinite( s.rot[3] ) )
		return false;
	switch ( s.type )
	{
		case ShapeType::Sphere:
			return std::isfinite( s.radius ) && s.radius > 0.0f;
		case ShapeType::Capsule:
			return std::isfinite( s.radius ) && s.radius > 0.0f && std::isfinite( s.halfLength ) &&
				   s.halfLength >= 0.0f;
		case ShapeType::Cylinder:
			return std::isfinite( s.radius ) && s.radius > 0.0f && std::isfinite( s.halfLength ) && s.halfLength > 0.0f;
		case ShapeType::Box:
		case ShapeType::Plane:
			return finite3( s.halfExtents ) && s.halfExtents[0] > 0.0f && s.halfExtents[1] > 0.0f &&
				   s.halfExtents[2] > 0.0f;
		default:
			return false;
	}
}

} // namespace

bool Box3DWorld::createCompoundShape( BodyHandle h, const BodySettings& body, const CompoundChild* children,
									  int childCount, const ShapeOverrides* overrides )
{
	if ( !h || !children || childCount < 1 || childCount >= B3_MAX_CHILD_SHAPES )
		return false;
	const b3BodyId bodyId = b3LoadBodyId( h );
	if ( b3Body_GetType( bodyId ) != b3_staticBody )
		return false;
	// Box3D asserts on non-finite values and on zero or negative sizes: refuse such a child before anything is made.
	for ( int i = 0; i < childCount; ++i )
		if ( children[i].kind == CompoundChild::Kind::Shape && !validChildSpec( children[i].spec ) )
			return false;

	// The children's surfaces: the body's with each child's own fields in place.
	const b3SurfaceMaterial bodyMaterial = shapeDefFor( body, false ).baseMaterial;
	const auto surface = [&]( const ShapeOverrides* o ) {
		b3SurfaceMaterial m = bodyMaterial;
		if ( o )
		{
			const ShapeOverrides clean = cleanOverrides( *o );
			applySurface( &clean, m );
		}
		return m;
	};

	std::vector<b3CompoundCapsuleDef> capsules;
	std::vector<b3CompoundHullDef> hulls;
	std::vector<b3CompoundMeshDef> meshes;
	std::vector<b3CompoundSphereDef> spheres;
	std::vector<b3BoxHull> boxes; // reserved: the hull defs point into it
	std::vector<HullRef> held;	  // the cache's hulls, kept while the compound clones them
	std::vector<std::vector<b3SurfaceMaterial>> meshTables;
	std::vector<uint64_t> meshKeys;
	boxes.reserve( static_cast<size_t>( childCount ) );
	meshTables.reserve( static_cast<size_t>( childCount ) );
	const auto dropMeshes = [&]() {
		for ( const uint64_t key : meshKeys )
			myImpl->dropUnusedMesh( key );
	};

	for ( int i = 0; i < childCount; ++i )
	{
		const CompoundChild& c = children[i];
		const b3SurfaceMaterial material = surface( c.overrides );
		switch ( c.kind )
		{
			case CompoundChild::Kind::Hull:
			{
				HullRef ref = myImpl->heldHull( c.hull );
				if ( !ref )
				{
					dropMeshes();
					return false;
				}
				b3CompoundHullDef def = {};
				def.hull = ref->hull;
				def.transform = b3Transform_identity;
				def.material = material;
				hulls.push_back( def );
				held.push_back( std::move( ref ) );
				break;
			}
			case CompoundChild::Kind::Mesh:
			{
				const CompoundChild::MeshInput& m = c.mesh;
				const MeshMaterials* mats = m.materials;
				const bool slotted = mats && mats->indices && mats->slotCount > 0;
				uint64_t key = 0;
				Impl::SharedMesh* shared =
					validMeshInput( m.xyz, m.vertexCount, m.triangles, m.triangleCount, mats )
						? myImpl->acquireMesh( m.xyz, m.vertexCount, m.triangles, m.triangleCount, 0.0f,
											   slotted ? mats->indices : nullptr, key )
						: nullptr;
				if ( !shared )
				{
					dropMeshes();
					return false;
				}
				meshKeys.push_back( key ); // freed after the compound copies it
				// One material per slot the mesh's triangles use (its own count);
				// slot 0 is the child's, slot k that with slot k's fields.
				std::vector<b3SurfaceMaterial> table( static_cast<size_t>( std::max( shared->data->materialCount, 1 ) ),
													  material );
				for ( int k = 1; slotted && k < static_cast<int>( table.size() ) && k <= mats->slotCount; ++k )
				{
					const ShapeOverrides clean = cleanOverrides( mats->slots[k - 1] );
					applySurface( &clean, table[static_cast<size_t>( k )] );
				}
				meshTables.push_back( std::move( table ) );
				b3CompoundMeshDef def = {};
				def.meshData = shared->data;
				def.transform = b3Transform_identity;
				def.scale = b3Vec3_one;
				def.materials = meshTables.back().data();
				def.materialCount = static_cast<int>( meshTables.back().size() );
				meshes.push_back( def );
				break;
			}
			default:
			{
				const ShapeSpec& s = c.spec;
				if ( s.type == ShapeType::Sphere )
				{
					b3CompoundSphereDef def = {};
					def.sphere.center = makeVec3( s.center );
					def.sphere.radius = s.radius;
					def.material = material;
					spheres.push_back( def );
				}
				else if ( s.type == ShapeType::Capsule )
				{
					b3CompoundCapsuleDef def = {};
					def.capsule = makeCapsule( s.radius, s.halfLength, s.center, s.rot );
					def.material = material;
					capsules.push_back( def );
				}
				else if ( s.type == ShapeType::Cylinder )
				{
					const HullId id = cylinderHull( s.radius, s.halfLength, s.center, s.rot );
					HullRef ref = id ? myImpl->heldHull( id ) : nullptr;
					if ( !ref )
					{
						dropMeshes();
						return false;
					}
					b3CompoundHullDef def = {};
					def.hull = ref->hull;
					def.transform = b3Transform_identity;
					def.material = material;
					hulls.push_back( def );
					held.push_back( std::move( ref ) );
				}
				else if ( s.type == ShapeType::Box || s.type == ShapeType::Plane )
				{
					b3Transform local;
					const bool plane = s.type == ShapeType::Plane;
					const float below[3] = { 0.0f, -s.halfExtents[1], 0.0f }; // a ground's top is through the origin
					local.p = makeVec3( plane ? below : s.center );
					local.q = plane ? b3Quat_identity : cleanQuat( s.rot );
					boxes.push_back(
						b3MakeTransformedBoxHull( s.halfExtents[0], s.halfExtents[1], s.halfExtents[2], local ) );
					b3CompoundHullDef def = {};
					def.hull = &boxes.back().base;
					def.transform = b3Transform_identity;
					def.material = material;
					hulls.push_back( def );
				}
				else
				{
					dropMeshes();
					return false;
				}
				break;
			}
		}
	}

	b3CompoundDef def = {};
	def.capsules = capsules.data();
	def.capsuleCount = static_cast<int>( capsules.size() );
	def.hulls = hulls.data();
	def.hullCount = static_cast<int>( hulls.size() );
	def.meshes = meshes.data();
	def.meshCount = static_cast<int>( meshes.size() );
	def.spheres = spheres.data();
	def.sphereCount = static_cast<int>( spheres.size() );
	b3CompoundData* compound = b3CreateCompound( &def );
	if ( !compound )
	{
		dropMeshes();
		return false;
	}

	const ShapeOverrides* own = myImpl->internOverrides( overrides );
	b3ShapeDef sdef = shapeDefFor( body, false, own );
	const b3ShapeId shape = b3CreateBakedCompoundShape( bodyId, &sdef, compound );
	if ( B3_IS_NULL( shape ) )
	{
		myImpl->releaseOverrides( own );
		b3DestroyCompound( compound );
		dropMeshes();
		return false;
	}
	// The compound holds copies of its hulls and meshes: the meshes made for it
	// (not ones other bodies share) are freed now.
	dropMeshes();
	myImpl->bodyGeometry[h].compounds.push_back( compound );
	return true;
}

bool Box3DWorld::createHeightFieldShape( BodyHandle h, const BodySettings& body, const float* heights, int countX,
										 int countZ, const float scale[3], const uint8_t* holes )
{
	if ( !h || !heights || !scale || countX < 2 || countZ < 2 )
		return false;
	// Box3D indexes with int and asserts on these: refuse instead.
	if ( static_cast<int64_t>( countX ) * countZ > ( int64_t{ 1 } << 28 ) )
		return false;
	if ( !finite3( scale ) || !( scale[0] > 0.0f ) || !( scale[1] > 0.0f ) || !( scale[2] > 0.0f ) )
		return false;
	if ( b3Body_GetType( b3LoadBodyId( h ) ) != b3_staticBody )
		return false;

	const size_t count = static_cast<size_t>( countX ) * static_cast<size_t>( countZ );
	float lo = heights[0], hi = heights[0];
	for ( size_t i = 0; i < count; ++i )
	{
		const float v = heights[i];
		if ( !std::isfinite( v ) )
			return false;
		lo = std::min( lo, v );
		hi = std::max( hi, v );
	}

	const size_t cells = static_cast<size_t>( countX - 1 ) * static_cast<size_t>( countZ - 1 );
	std::vector<uint8_t> material( cells, 0 );
	if ( holes )
		for ( size_t i = 0; i < cells; ++i )
			if ( holes[i] )
				material[i] = B3_HEIGHT_FIELD_HOLE;

	b3HeightFieldDef def = {};
	// Box3D takes float* but only reads the heights (it quantises them into its
	// own data): no copy of a field that can be a gigabyte.
	def.heights = const_cast<float*>( heights );
	def.materialIndices = material.data();
	def.scale = makeVec3( scale );
	def.countX = countX;
	def.countZ = countZ;
	// Quantised to 16 bits between these (unscaled): the field's own range.
	def.globalMinimumHeight = lo;
	def.globalMaximumHeight = hi;
	def.clockwiseWinding = false; // triangles face +y

	b3HeightFieldData* hf = b3CreateHeightField( &def );
	if ( !hf )
		return false;
	const b3ShapeDef sdef = shapeDefFor( body, false );
	const b3ShapeId shape = b3CreateHeightFieldShape( b3LoadBodyId( h ), &sdef, hf );
	if ( B3_IS_NULL( shape ) )
	{
		b3DestroyHeightField( hf );
		return false;
	}
	myImpl->bodyGeometry[h].heightFields.push_back( hf );
	return true;
}

void Box3DWorld::applyMassFromShapes( BodyHandle h )
{
	if ( h )
		b3Body_ApplyMassFromShapes( b3LoadBodyId( h ) );
}

bool Box3DWorld::boxShape( BodyHandle h, const BodySettings& b, const float halfExtents[3], const float center[3],
						   const float rotationXYZW[4], bool updateMass, const ShapeOverrides* overrides )
{
	if ( !h )
		return false;

	const bool offset = center && ( center[0] != 0.0f || center[1] != 0.0f || center[2] != 0.0f );
	b3BoxHull hull;
	if ( !isIdentityRotation( rotationXYZW ) )
	{
		b3Transform local;
		local.p = makeVec3( center );
		local.q = cleanQuat( rotationXYZW );
		hull = b3MakeTransformedBoxHull( halfExtents[0], halfExtents[1], halfExtents[2], local );
	}
	else if ( offset )
	{
		hull = b3MakeOffsetBoxHull( halfExtents[0], halfExtents[1], halfExtents[2], makeVec3( center ) );
	}
	else
	{
		hull = b3MakeBoxHull( halfExtents[0], halfExtents[1], halfExtents[2] );
	}
	const ShapeOverrides* o = myImpl->internOverrides( overrides );
	const b3ShapeDef def = shapeDefFor( b, updateMass, o );
	return myImpl->keptIfMade( b3CreateHullShape( b3LoadBodyId( h ), &def, &hull.base ), o );
}

bool Box3DWorld::sphereShape( BodyHandle h, const BodySettings& b, float radius, const float center[3], bool updateMass,
							  const ShapeOverrides* overrides )
{
	if ( !h )
		return false;

	b3Sphere sphere;
	sphere.center = makeVec3( center );
	sphere.radius = radius;
	const ShapeOverrides* o = myImpl->internOverrides( overrides );
	const b3ShapeDef def = shapeDefFor( b, updateMass, o );
	return myImpl->keptIfMade( b3CreateSphereShape( b3LoadBodyId( h ), &def, &sphere ), o );
}

bool Box3DWorld::capsuleShape( BodyHandle h, const BodySettings& b, float radius, float halfLength,
							   const float center[3], const float rotationXYZW[4], bool updateMass,
							   const ShapeOverrides* overrides )
{
	if ( !h )
		return false;

	const b3Capsule capsule = makeCapsule( radius, halfLength, center, rotationXYZW );
	// Box3D turns a capsule that is too short into a sphere by itself.
	const ShapeOverrides* o = myImpl->internOverrides( overrides );
	const b3ShapeDef def = shapeDefFor( b, updateMass, o );
	return myImpl->keptIfMade( b3CreateCapsuleShape( b3LoadBodyId( h ), &def, &capsule ), o );
}

bool Box3DWorld::cylinderShape( BodyHandle h, const BodySettings& b, float radius, float halfLength,
								const float center[3], const float rotationXYZW[4], bool updateMass,
								const ShapeOverrides* overrides )
{
	if ( !h )
		return false;
	const HullId key = cylinderHull( radius, halfLength, center, rotationXYZW );
	return key && createHullShape( h, b, key, updateMass, overrides );
}

HullId Box3DWorld::cylinderHull( float radius, float halfLength, const float center[3], const float rotationXYZW[4] )
{
	if ( !std::isfinite( radius ) || !std::isfinite( halfLength ) )
		return 0;
	// b3CreateCylinder asserts on a zero or negative size.
	radius = std::max( radius, kMinExtent );
	halfLength = std::max( halfLength, kMinExtent );
	const float c[3] = { center ? center[0] : 0.0f, center ? center[1] : 0.0f, center ? center[2] : 0.0f };
	const bool turned = !isIdentityRotation( rotationXYZW );
	const b3Quat q = turned ? cleanQuat( rotationXYZW ) : b3Quat_identity;

	// One key per size and pose, so instances share the hull.
	const float keyData[] = { radius, halfLength, c[0],	 c[1], c[2],
							  q.v.x,  q.v.y,	  q.v.z, q.s,  static_cast<float>( kCylinderSides ) };
	HullId key = hashFloats( keyData, sizeof( keyData ) / sizeof( keyData[0] ) );
	key = mixHash( key, 0xc711d3ull );
	if ( key == 0 )
		key = 1;

	if ( !findHull( key ) )
	{
		// The cylinder is centred on its own origin: b3CreateCylinder starts at
		// yOffset and rises by the height.
		b3HullData* hull = b3CreateCylinder( 2.0f * halfLength, radius, -halfLength, kCylinderSides );
		if ( !hull )
			return 0;
		if ( turned || c[0] != 0.0f || c[1] != 0.0f || c[2] != 0.0f )
		{
			// Move the prism's points and hull them again.
			const b3Vec3* src = b3GetHullPoints( hull );
			std::vector<b3Vec3> pts( static_cast<size_t>( hull->vertexCount ) );
			for ( size_t i = 0; i < pts.size(); ++i )
			{
				const b3Vec3 r = b3RotateVector( q, src[i] );
				pts[i] = { r.x + c[0], r.y + c[1], r.z + c[2] };
			}
			b3DestroyHull( hull );
			hull = b3CreateHull( pts.data(), static_cast<int>( pts.size() ), B3_MAX_HULL_VERTICES );
			if ( !hull )
				return 0;
		}
		const HullRef ref = HullLibrary::instance().insert( key, hull );
		myImpl->hold( key, ref );
	}
	return key;
}

namespace
{

// A mesh's edges worth drawing: boundary edges and ones where the two
// triangles meet at more than ~20 degrees (a flat quad's diagonal is left out).
// More than kMaxMeshOutlineEdges are thinned evenly.
void meshOutline( const b3Mesh& mesh, Box3DWorld::ShapeOutline& o )
{
	const b3Vec3* v = b3GetMeshVertices( mesh.data );
	const b3MeshTriangle* t = b3GetMeshTriangles( mesh.data );
	const int vc = mesh.data->vertexCount, tc = mesh.data->triangleCount;
	if ( !v || !t || vc < 3 || tc < 1 )
		return;
	o.kind = Box3DWorld::ShapeOutline::Mesh;
	o.verts.resize( static_cast<size_t>( vc ) * 3 );
	for ( int k = 0; k < vc; ++k )
	{
		o.verts[3 * static_cast<size_t>( k )] = v[k].x * mesh.scale.x;
		o.verts[3 * static_cast<size_t>( k ) + 1] = v[k].y * mesh.scale.y;
		o.verts[3 * static_cast<size_t>( k ) + 2] = v[k].z * mesh.scale.z;
	}
	struct Edge
	{
		uint64_t key;
		b3Vec3 normal;
		int count;
	};
	std::vector<Edge> edges;
	edges.reserve( static_cast<size_t>( tc ) * 3 );
	for ( int k = 0; k < tc; ++k )
	{
		const int idx[3] = { t[k].index1, t[k].index2, t[k].index3 };
		if ( idx[0] < 0 || idx[1] < 0 || idx[2] < 0 || idx[0] >= vc || idx[1] >= vc || idx[2] >= vc )
			continue;
		const float* p[3];
		for ( int j = 0; j < 3; ++j )
			p[j] = &o.verts[3 * static_cast<size_t>( idx[j] )];
		const float a[3] = { p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2] };
		const float b[3] = { p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2] };
		b3Vec3 n = { a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0] };
		const float len = std::sqrt( n.x * n.x + n.y * n.y + n.z * n.z );
		if ( len > 0.0f )
		{
			n.x /= len;
			n.y /= len;
			n.z /= len;
		}
		for ( int j = 0; j < 3; ++j )
		{
			const uint64_t lo = static_cast<uint64_t>( std::min( idx[j], idx[( j + 1 ) % 3] ) );
			const uint64_t hi = static_cast<uint64_t>( std::max( idx[j], idx[( j + 1 ) % 3] ) );
			edges.push_back( { ( lo << 32 ) | hi, n, 1 } );
		}
	}
	std::sort( edges.begin(), edges.end(), []( const Edge& x, const Edge& y ) { return x.key < y.key; } );
	std::vector<uint64_t> keep;
	constexpr float kCreaseDot = 0.94f; // cos 20 degrees
	for ( size_t k = 0; k < edges.size(); )
	{
		size_t e = k + 1;
		while ( e < edges.size() && edges[e].key == edges[k].key )
			++e;
		bool draw = e - k != 2; // boundary or non-manifold
		if ( !draw )
		{
			const b3Vec3 &x = edges[k].normal, &y = edges[k + 1].normal;
			draw = x.x * y.x + x.y * y.y + x.z * y.z < kCreaseDot;
		}
		if ( draw )
			keep.push_back( edges[k].key );
		k = e;
	}
	const size_t stride = keep.size() / kMaxMeshOutlineEdges + 1;
	for ( size_t k = 0; k < keep.size(); k += stride )
	{
		o.loops.push_back( static_cast<int>( keep[k] >> 32 ) );
		o.loops.push_back( static_cast<int>( keep[k] & 0xffffffffu ) );
	}
}

} // namespace

namespace
{

void hullOutline( const b3HullData* hull, Box3DWorld::ShapeOutline& o, const b3Transform& at )
{
	const b3Vec3* pts = hull ? b3GetHullPoints( hull ) : nullptr;
	const b3HullFace* faces = hull ? b3GetHullFaces( hull ) : nullptr;
	const b3HullHalfEdge* edges = hull ? b3GetHullEdges( hull ) : nullptr;
	if ( !pts || !faces || !edges )
		return;
	o.kind = Box3DWorld::ShapeOutline::Hull;
	o.verts.resize( static_cast<size_t>( hull->vertexCount ) * 3 );
	for ( int v = 0; v < hull->vertexCount; ++v )
	{
		const b3Vec3 p = b3TransformPoint( at, pts[v] );
		o.verts[static_cast<size_t>( v ) * 3] = p.x;
		o.verts[static_cast<size_t>( v ) * 3 + 1] = p.y;
		o.verts[static_cast<size_t>( v ) * 3 + 2] = p.z;
	}
	for ( int f = 0; f < hull->faceCount; ++f )
	{
		const size_t countAt = o.loops.size();
		o.loops.push_back( 0 );
		const int first = faces[f].edge;
		int e = first;
		for ( int guard = 0; guard < hull->edgeCount; ++guard )
		{
			o.loops.push_back( edges[e].origin );
			++o.loops[countAt];
			e = edges[e].next;
			if ( e == first )
				break;
		}
	}
}

// A compound's children as outlines, each moved by its transform in the
// compound (identity for the ones createCompoundShape makes).
// The compound's bounds as one box hull, drawn and measured in place of the children left out.
void boundsOutline( const b3AABB& bounds, Box3DWorld::ShapeOutline& o )
{
	o.kind = Box3DWorld::ShapeOutline::Hull;
	for ( int i = 0; i < 8; ++i )
	{
		o.verts.push_back( static_cast<float>( ( i & 1 ) ? bounds.upperBound.x : bounds.lowerBound.x ) );
		o.verts.push_back( static_cast<float>( ( i & 2 ) ? bounds.upperBound.y : bounds.lowerBound.y ) );
		o.verts.push_back( static_cast<float>( ( i & 4 ) ? bounds.upperBound.z : bounds.lowerBound.z ) );
	}
	const int faces[6][4] = { { 0, 2, 3, 1 }, { 4, 5, 7, 6 }, { 0, 1, 5, 4 },
							  { 2, 6, 7, 3 }, { 0, 4, 6, 2 }, { 1, 3, 7, 5 } };
	for ( const auto& face : faces )
	{
		o.loops.push_back( 4 );
		o.loops.insert( o.loops.end(), face, face + 4 );
	}
}

void compoundOutlines( const b3CompoundData* compound, std::vector<Box3DWorld::ShapeOutline>& out )
{
	const int count = compound->capsuleCount + compound->hullCount + compound->meshCount + compound->sphereCount;
	const int stride = static_cast<int>( static_cast<size_t>( count ) / kMaxCompoundOutlineChildren ) + 1;
	if ( stride > 1 )
	{
		Box3DWorld::ShapeOutline box;
		boundsOutline( compound->bounds, box );
		out.push_back( std::move( box ) );
	}
	for ( int i = 0; i < count; i += stride )
	{
		const b3ChildShape child = b3GetCompoundChild( compound, i );
		Box3DWorld::ShapeOutline o;
		switch ( child.type )
		{
			case b3_sphereShape:
			{
				o.kind = Box3DWorld::ShapeOutline::Sphere;
				storeVec3( b3TransformPoint( child.transform, child.sphere.center ), o.c1 );
				o.radius = child.sphere.radius;
				break;
			}
			case b3_capsuleShape:
			{
				o.kind = Box3DWorld::ShapeOutline::Capsule;
				storeVec3( b3TransformPoint( child.transform, child.capsule.center1 ), o.c1 );
				storeVec3( b3TransformPoint( child.transform, child.capsule.center2 ), o.c2 );
				o.radius = child.capsule.radius;
				break;
			}
			case b3_hullShape:
				hullOutline( child.hull, o, child.transform );
				if ( o.verts.empty() )
					continue;
				break;
			case b3_meshShape:
			{
				if ( !child.mesh.data )
					continue;
				meshOutline( child.mesh, o );
				for ( size_t k = 0; k + 2 < o.verts.size(); k += 3 )
				{
					const b3Vec3 p =
						b3TransformPoint( child.transform, { o.verts[k], o.verts[k + 1], o.verts[k + 2] } );
					o.verts[k] = p.x;
					o.verts[k + 1] = p.y;
					o.verts[k + 2] = p.z;
				}
				break;
			}
			default:
				continue;
		}
		out.push_back( std::move( o ) );
	}
}

} // namespace

bool Box3DWorld::bodyShapeOutlines( BodyHandle h, std::vector<ShapeOutline>& out ) const
{
	out.clear();
	if ( !h )
		return false;
	const b3BodyId body = b3LoadBodyId( h );
	if ( !b3Body_IsValid( body ) )
		return false;
	std::vector<b3ShapeId> shapes;
	const int got = bodyShapes( body, shapes );
	auto put3 = []( float* dst, b3Vec3 v ) {
		dst[0] = static_cast<float>( v.x );
		dst[1] = static_cast<float>( v.y );
		dst[2] = static_cast<float>( v.z );
	};
	for ( int i = 0; i < got; ++i )
	{
		ShapeOutline o;
		switch ( b3Shape_GetType( shapes[static_cast<size_t>( i )] ) )
		{
			case b3_sphereShape:
			{
				const b3Sphere sp = b3Shape_GetSphere( shapes[static_cast<size_t>( i )] );
				o.kind = ShapeOutline::Sphere;
				put3( o.c1, sp.center );
				o.radius = sp.radius;
				break;
			}
			case b3_capsuleShape:
			{
				const b3Capsule c = b3Shape_GetCapsule( shapes[static_cast<size_t>( i )] );
				o.kind = ShapeOutline::Capsule;
				put3( o.c1, c.center1 );
				put3( o.c2, c.center2 );
				o.radius = c.radius;
				break;
			}
			case b3_hullShape:
				hullOutline( b3Shape_GetHull( shapes[static_cast<size_t>( i )] ), o, b3Transform_identity );
				if ( o.verts.empty() )
					continue;
				break;
			case b3_compoundShape:
				compoundOutlines( b3Shape_GetCompound( shapes[static_cast<size_t>( i )] ), out );
				continue;
			case b3_meshShape:
			{
				const b3Mesh mesh = b3Shape_GetMesh( shapes[static_cast<size_t>( i )] );
				if ( !mesh.data )
					continue;
				meshOutline( mesh, o );
				break;
			}
			default:
				continue; // height fields: not drawn
		}
		out.push_back( std::move( o ) );
	}
	return true;
}

void Box3DWorld::setMeshScaleByHandle( BodyHandle h, const float scale[3] )
{
	if ( !h || !scale || !finite3( scale ) )
		return;
	const b3Vec3 sc = makeVec3( scale );
	const int n = bodyShapes( b3LoadBodyId( h ), tShapes );
	for ( int i = 0; i < n; ++i )
	{
		const b3ShapeId sid = tShapes[static_cast<size_t>( i )];
		if ( b3Shape_GetType( sid ) != b3_meshShape )
			continue;
		const b3Mesh mesh = b3Shape_GetMesh( sid );
		if ( mesh.scale.x != sc.x || mesh.scale.y != sc.y || mesh.scale.z != sc.z )
			b3Shape_SetMesh( sid, mesh.data, sc );
	}
}

void Box3DWorld::destroyShapesByHandle( BodyHandle h )
{
	if ( !h )
		return;
	const b3BodyId id = b3LoadBodyId( h );
	const int n = bodyShapes( id, tShapes );
	for ( int i = 0; i < n; ++i )
	{
		const b3ShapeId s = tShapes[static_cast<size_t>( i )];
		myImpl->releaseShapeOverrides( s );
		b3DestroyShape( s, false ); // the caller applies the mass afterwards
	}
	myImpl->releaseBodyResources( h );
}

int Box3DWorld::destroyShapeRangesByHandle( BodyHandle h, const std::vector<std::pair<int, int>>& ranges )
{
	if ( !h )
		return 0;
	const b3BodyId id = b3LoadBodyId( h );
	const int n = bodyShapes( id, tShapes ); // newest first
	std::vector<int> doomed;				 // creation indices, each once (ranges may overlap)
	for ( const auto& r : ranges )
		for ( int i = r.first; i < r.first + r.second; ++i )
			if ( i >= 0 && i < n )
				doomed.push_back( i );
	std::sort( doomed.begin(), doomed.end() );
	doomed.erase( std::unique( doomed.begin(), doomed.end() ), doomed.end() );
	// Collect the ids before destroying any: tShapes is not touched by it, but
	// the list is read newest first.
	std::vector<b3ShapeId> ids;
	ids.reserve( doomed.size() );
	for ( const int i : doomed )
		ids.push_back( tShapes[static_cast<size_t>( n - 1 - i )] );
	for ( const b3ShapeId s : ids )
	{
		myImpl->releaseShapeOverrides( s );
		b3DestroyShape( s, false ); // the caller applies the mass afterwards
	}
	return static_cast<int>( ids.size() );
}

namespace
{

// A convex hull that is a box: six faces of four vertices, eight vertices, the
// faces' normals along three perpendicular axes.
bool isBoxOutline( const Box3DWorld::ShapeOutline& o )
{
	if ( o.kind != Box3DWorld::ShapeOutline::Hull || o.verts.size() != 8 * 3 )
		return false;
	float normals[6][3];
	int faces = 0;
	for ( size_t at = 0; at < o.loops.size(); )
	{
		const int n = o.loops[at];
		if ( n != 4 || faces >= 6 || at + 1 + static_cast<size_t>( n ) > o.loops.size() )
			return false;
		const float* p[3];
		for ( int k = 0; k < 3; ++k )
			p[k] = &o.verts[static_cast<size_t>( o.loops[at + 1 + static_cast<size_t>( k )] ) * 3];
		const float a[3] = { p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2] };
		const float b[3] = { p[2][0] - p[1][0], p[2][1] - p[1][1], p[2][2] - p[1][2] };
		cross3( a, b, normals[faces] );
		const float len = length3( normals[faces] );
		if ( !( len > 0.0f ) )
			return false;
		for ( float& c : normals[faces] )
			c /= len;
		++faces;
		at += 5;
	}
	if ( faces != 6 )
		return false;
	for ( int i = 0; i < 6; ++i )
		for ( int j = i + 1; j < 6; ++j )
		{
			const float d = std::fabs( dot3( normals[i], normals[j] ) );
			if ( d > 1e-3f && d < 1.0f - 1e-3f )
				return false;
		}
	return true;
}

} // namespace

bool Box3DWorld::boundsInertiaExtentsByHandle( BodyHandle h, const float* restRot, float pad, float extents[3] ) const
{
	std::vector<ShapeOutline> shapes;
	if ( !bodyShapeOutlines( h, shapes ) || shapes.empty() )
		return false;
	if ( shapes.size() == 1 && ( shapes[0].kind != ShapeOutline::Hull || isBoxOutline( shapes[0] ) ) )
		return false; // one sphere, capsule or box: its own inertia is exact
	float lo[3] = { FLT_MAX, FLT_MAX, FLT_MAX }, hi[3] = { -FLT_MAX, -FLT_MAX, -FLT_MAX };
	const auto add = [&]( const float p[3], float radius ) {
		float q[3] = { p[0], p[1], p[2] };
		if ( restRot )
			quatRotate( restRot, p, q );
		for ( int k = 0; k < 3; ++k )
		{
			lo[k] = std::min( lo[k], q[k] - radius );
			hi[k] = std::max( hi[k], q[k] + radius );
		}
	};
	for ( const ShapeOutline& o : shapes )
	{
		switch ( o.kind )
		{
			case ShapeOutline::Hull:
				for ( size_t i = 0; i + 2 < o.verts.size(); i += 3 )
					add( &o.verts[i], 0.0f );
				break;
			case ShapeOutline::Sphere:
				add( o.c1, o.radius );
				break;
			case ShapeOutline::Capsule:
				add( o.c1, o.radius );
				add( o.c2, o.radius );
				break;
			case ShapeOutline::Mesh:
				return false;
		}
	}
	for ( int k = 0; k < 3; ++k )
	{
		extents[k] = hi[k] - lo[k] + pad;
		if ( !( extents[k] > 0.0f ) || !std::isfinite( extents[k] ) )
			return false;
	}
	return true;
}

bool Box3DWorld::extentByHandle( BodyHandle h, float out[3] ) const
{
	if ( !h || b3Body_GetShapeCount( b3LoadBodyId( h ) ) == 0 )
		return false;
	freshenPose( h );
	const b3AABB box = b3Body_ComputeAABB( b3LoadBodyId( h ) );
	const b3Vec3 e = b3Sub( box.upperBound, box.lowerBound );
	out[0] = e.x;
	out[1] = e.y;
	out[2] = e.z;
	return finite3( out ) && out[0] >= 0.0f && out[1] >= 0.0f && out[2] >= 0.0f;
}

bool Box3DWorld::boundsByHandle( BodyHandle h, double lo[3], double hi[3] ) const
{
	if ( !h )
		return false;
	const b3BodyId id = b3LoadBodyId( h );
	if ( !b3Body_IsValid( id ) || b3Body_GetShapeCount( id ) == 0 )
		return false;
	const b3AABB box = b3Body_ComputeAABB( id );
	lo[0] = box.lowerBound.x;
	lo[1] = box.lowerBound.y;
	lo[2] = box.lowerBound.z;
	hi[0] = box.upperBound.x;
	hi[1] = box.upperBound.y;
	hi[2] = box.upperBound.z;
	return true;
}

void Box3DWorld::setFilterByHandle( BodyHandle h, const CollisionFilter& f )
{
	if ( !h )
		return;
	const b3Filter bf = toB3Filter( f );
	const int n = bodyShapes( b3LoadBodyId( h ), tShapes );
	for ( int i = 0; i < n; ++i )
	{
		const b3ShapeId s = tShapes[static_cast<size_t>( i )];
		const ShapeOverrides* o = shapeOverrides( s );
		b3Shape_SetFilter( s, o ? toB3Filter( o->filterOver( f ) ) : bf, true ); // no-op when unchanged
	}
}

namespace
{

using NoCollideTable = std::vector<NoCollideEntry>;

int noCollideGroupOf( const NoCollideTable& table, BodyHandle h )
{
	const size_t i = static_cast<size_t>( b3LoadBodyId( h ).index1 );
	return i < table.size() && table[i].body == h ? table[i].group : 0;
}

// Box3D's custom filter (setNoCollideGroups): called from its worker threads
// for pairs the other filters let through; the table does not change in a step.
bool filterNoCollide( b3ShapeId a, b3ShapeId b, void* context )
{
	const NoCollideTable& table = *static_cast<const NoCollideTable*>( context );
	const int group = noCollideGroupOf( table, b3StoreBodyId( b3Shape_GetBody( a ) ) );
	return group == 0 || group != noCollideGroupOf( table, b3StoreBodyId( b3Shape_GetBody( b ) ) );
}

// Drops the contacts between two bodies, or has Box3D look for their pairs again,
// and leaves their other contacts alone (resetting a shape's proxy drops them all,
// which wakes the bodies and shows as touches that ended). A joint that keeps its
// bodies from colliding does both, when made and when that is turned off.
void refilterPair( b3WorldId world, b3BodyId a, b3BodyId b, bool collide )
{
	b3FilterJointDef def = b3DefaultFilterJointDef();
	def.base.bodyIdA = a;
	def.base.bodyIdB = b;
	def.base.collideConnected = false;
	const b3JointId joint = b3CreateFilterJoint( world, &def );
	if ( B3_IS_NULL( joint ) )
		return;
	if ( collide )
		b3Joint_SetCollideConnected( joint, true );
	b3DestroyJoint( joint, !collide ); // bodies that rested on each other fall
}

bool collectNearBody( b3ShapeId shape, void* context )
{
	static_cast<std::vector<BodyHandle>*>( context )->push_back( b3StoreBodyId( b3Shape_GetBody( shape ) ) );
	return true;
}

// The pairs of body `h` whose no-collide numbers changed: their contacts are dropped, or Box3D looks for them
// again. `now` is the table as it is; `groupBefore( body )` each body's number before the change.
template <class Before>
void refilterNoCollide( b3WorldId world, const NoCollideTable& now, BodyHandle h, const Before& groupBefore,
						std::vector<BodyHandle>& near )
{
	const int before = groupBefore( h ), mine = noCollideGroupOf( now, h );
	const b3BodyId id = b3LoadBodyId( h );
	// A disabled body has no pairs, and one that had no number only loses
	// contacts: none to lose (a new body) is nothing to do.
	if ( before == mine || !b3Body_IsValid( id ) || !b3Body_IsEnabled( id ) || b3Body_GetShapeCount( id ) == 0 ||
		 ( before == 0 && b3Body_GetContactCapacity( id ) == 0 ) )
		return;
	// Pairs are of the enlarged bounds Box3D keeps, made where the body was up
	// to a margin ago.
	const float margin = 2.0f * B3_MAX_AABB_MARGIN + B3_SPECULATIVE_DISTANCE;
	const b3Vec3 grow = { margin, margin, margin };
	b3AABB box = b3Body_ComputeAABB( id );
	box.lowerBound = b3Sub( box.lowerBound, grow );
	box.upperBound = b3Add( box.upperBound, grow );
	near.clear();
	b3World_OverlapAABB( world, box, b3DefaultQueryFilter(), collectNearBody, &near );
	std::sort( near.begin(), near.end() );
	near.erase( std::unique( near.begin(), near.end() ), near.end() );
	for ( const BodyHandle other : near )
	{
		const int otherBefore = groupBefore( other );
		const int otherNow = noCollideGroupOf( now, other );
		const bool apartBefore = before != 0 && before == otherBefore;
		const bool apartNow = mine != 0 && mine == otherNow;
		const b3BodyId otherId = b3LoadBodyId( other );
		if ( other == h || apartBefore == apartNow ||
			 ( b3Body_GetType( id ) != b3_dynamicBody && b3Body_GetType( otherId ) != b3_dynamicBody ) )
			continue;
		// Both changed: once, from the lower handle, unless that one is skipped above.
		if ( otherBefore != otherNow && other < h && ( otherBefore != 0 || b3Body_GetContactCapacity( otherId ) > 0 ) )
			continue;
		refilterPair( world, id, otherId, apartBefore );
	}
}

} // namespace

void Box3DWorld::setNoCollideGroups( const std::vector<std::pair<BodyHandle, int>>& bodies )
{
	if ( !isValid() )
		return;
	NoCollideTable table;
	std::vector<BodyHandle> listed;
	listed.reserve( bodies.size() );
	for ( const auto& [h, group] : bodies )
	{
		if ( !h || group <= 0 || !b3Body_IsValid( b3LoadBodyId( h ) ) )
			continue;
		const size_t i = static_cast<size_t>( b3LoadBodyId( h ).index1 );
		if ( i >= table.size() )
			table.resize( std::max( i + 1, myImpl->noCollide.size() ) );
		if ( table[i].body != h )
		{
			table[i].listed = listed.size();
			listed.push_back( h );
		}
		table[i].body = h;
		table[i].group = group;
	}
	// What each body had is read from the old table, which then goes.
	table.swap( myImpl->noCollide );
	listed.swap( myImpl->noCollideBodies );
	b3World_SetCustomFilterCallback( myImpl->worldId, myImpl->noCollideBodies.empty() ? nullptr : &filterNoCollide,
									 &myImpl->noCollide );

	std::vector<BodyHandle> near;
	const auto before = [&table]( BodyHandle b ) { return noCollideGroupOf( table, b ); };
	for ( const BodyHandle h : listed ) // before: those left out now
		if ( noCollideGroupOf( myImpl->noCollide, h ) == 0 )
			refilterNoCollide( myImpl->worldId, myImpl->noCollide, h, before, near );
	for ( const BodyHandle h : myImpl->noCollideBodies )
		refilterNoCollide( myImpl->worldId, myImpl->noCollide, h, before, near );
}

void Box3DWorld::updateNoCollideGroups( const std::vector<std::pair<BodyHandle, int>>& bodies )
{
	if ( !isValid() )
		return;
	NoCollideTable& table = myImpl->noCollide;
	std::vector<BodyHandle>& list = myImpl->noCollideBodies;
	// The changed bodies' numbers before, by handle (in order, so the pairs are re-filtered the same way each run).
	// A body listed twice is in it twice, the first with the number it had.
	std::vector<std::pair<BodyHandle, int>> was;
	for ( const auto& [h, group] : bodies )
	{
		if ( !h || group <= 0 || !b3Body_IsValid( b3LoadBodyId( h ) ) )
			continue;
		const int old = noCollideGroupOf( table, h );
		if ( old == group )
			continue;
		was.emplace_back( h, old );
		const size_t i = static_cast<size_t>( b3LoadBodyId( h ).index1 );
		if ( i >= table.size() )
			table.resize( i + 1 );
		if ( table[i].body != h )
		{
			// A body gone from this index leaves its place in the list to the one that has it now.
			const size_t at = table[i].listed;
			if ( table[i].body && at < list.size() && list[at] == table[i].body )
				list[at] = h;
			else
			{
				table[i].listed = list.size();
				list.push_back( h );
			}
		}
		table[i].body = h;
		table[i].group = group;
	}
	if ( was.empty() )
		return;
	// Stable, by handle alone: the first of a body's entries (the number it had) is the one kept.
	std::stable_sort( was.begin(), was.end(), []( const auto& a, const auto& b ) { return a.first < b.first; } );
	was.erase( std::unique( was.begin(), was.end(), []( const auto& a, const auto& b ) { return a.first == b.first; } ),
			   was.end() );
	b3World_SetCustomFilterCallback( myImpl->worldId, &filterNoCollide, &myImpl->noCollide );

	std::vector<BodyHandle> near;
	const auto before = [&]( BodyHandle b ) {
		const auto it = std::lower_bound( was.begin(), was.end(), b,
										  []( const auto& e, BodyHandle key ) { return e.first < key; } );
		return it != was.end() && it->first == b ? it->second : noCollideGroupOf( table, b );
	};
	for ( const auto& kv : was )
		refilterNoCollide( myImpl->worldId, table, kv.first, before, near );
}

int Box3DWorld::noCollideGroupByHandle( BodyHandle h ) const
{
	return h ? noCollideGroupOf( myImpl->noCollide, h ) : 0;
}

size_t Box3DWorld::noCollideBodyCount() const
{
	return myImpl->noCollideBodies.size();
}

int Box3DWorld::shapeCountByHandle( BodyHandle h ) const
{
	return h ? b3Body_GetShapeCount( b3LoadBodyId( h ) ) : 0;
}

} // namespace b3dop
