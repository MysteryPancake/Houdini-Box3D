// Box3DAffectors.cpp
#include "solver/Box3DAffectors.h"

#include "core/Box3DAffectorMath.h"
#include "core/Box3DDebug.h"
#include "dop/SIM_Box3DData.h"
#include "dop/SIM_Box3DWorld.h"
#include "solver/Box3DHoudiniUtil.h"

#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GA/GA_Primitive.h>
#include <GA/GA_PrimitiveTypes.h>
#include <GEO/GEO_PrimVolume.h>
#include <GU/GU_Detail.h>
#include <SIM/SIM_DataFilter.h>
#include <SIM/SIM_Engine.h>
#include <SIM/SIM_Geometry.h>
#include <SIM/SIM_Names.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <SIM/SIM_Relationship.h>
#include <SIM/SIM_SDF.h>
#include <SIM/SIM_Time.h>
#include <SIM/SIM_Utils.h>
#include <UT/UT_Matrix3.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_PerfMonAutoEvent.h>
#include <UT/UT_String.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_VoxelArray.h>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <string_view>
#include <unordered_set>
#include <vector>

using box3dsolver::Warning;

namespace
{

// The relationship type name SIM_Object::getConstAffectors() matches (it is the
// data type name: SideFX's own hair solver passes "SIM_RelationshipSource" the
// same way).
const char* const kCollideRelationship = "SIM_RelationshipCollide";

// SIM_SDF's Mode menu index for Implicit Plane (the SDF Representation DOP's
// menu, which a Ground Plane DOP sets on its Volume data).
constexpr int kImplicitPlaneMode = 4;

// Triangles from the object's polygons (fan-triangulated; open curves, packed
// primitives and the like are ignored). Vertices are the object's points, in
// point order of first use.
struct TriMesh
{
	double origin[3] = { 0, 0, 0 }; // object space; xyz is relative to it
	std::vector<float> xyz;
	std::vector<int32_t> tris;
};

// ---- height fields
// --------------------------------------------------------------------
// Houdini's height fields are 2D float volumes: one voxel thick along one index
// axis, each voxel the terrain height at its centre, in world units along that
// thin axis (the volume's local z for every HeightField SOP orientation). The
// default height layer is the volume named "height"; masks and other layers
// are ignored.

// The affector's height layer: the float volume named "height", or, when no
// primitive is named, the first flat float volume. Null if there is none.
const GEO_PrimVolume* findHeightVolume( const GU_Detail* gdp )
{
	const GA_ROHandleS nameH( gdp, GA_ATTRIB_PRIMITIVE, "name" );
	const GEO_PrimVolume* unnamed = nullptr;
	for ( GA_Iterator it( gdp->getPrimitiveRange() ); !it.atEnd(); ++it )
	{
		const GA_Primitive* prim = gdp->getPrimitive( *it );
		if ( !prim || prim->getTypeId() != GA_PRIMVOLUME )
			continue;
		const auto* vol = static_cast<const GEO_PrimVolume*>( prim );
		if ( vol->getStorageType() != GEO_PrimVolume::VOLUME_TYPE_FLOAT )
			continue;
		int rx = 0, ry = 0, rz = 0;
		vol->getRes( rx, ry, rz );
		if ( rx != 1 && ry != 1 && rz != 1 )
			continue; // a 3D volume (fog, SDF): not a height field
		if ( nameH.isValid() )
		{
			const char* nm = static_cast<const char*>( nameH.get( *it ) );
			if ( nm && std::string_view( nm ) == "height" )
				return vol;
		}
		else if ( !unnamed )
			unnamed = vol;
	}
	return unnamed;
}

// Where the samples are, in the volume's (object) space: sample (i, j) sits
// at origin + i * e1 + j * e2, and its height h at that plus h * up.
struct HeightFrame
{
	int n1 = 0, n2 = 0;			  // samples along the two in-plane index axes
	int a1 = 0, a2 = 1, flat = 2; // which index axes those are, and the thin one
	UT_Vector3D origin, e1, e2;
	UT_Vector3D up; // unit
};

bool readHeightFrame( const GEO_PrimVolume* vol, HeightFrame& f )
{
	int r[3] = { 0, 0, 0 };
	vol->getRes( r[0], r[1], r[2] );
	f.flat = -1;
	for ( int k = 2; k >= 0; --k )
		if ( r[k] == 1 )
		{
			f.flat = k;
			break;
		}
	if ( f.flat < 0 )
		return false;
	f.a1 = f.flat == 0 ? 1 : 0;
	f.a2 = f.flat == 2 ? 1 : 2;
	f.n1 = r[f.a1];
	f.n2 = r[f.a2];
	if ( f.n1 < 2 || f.n2 < 2 )
		return false;

	exint i1[3] = { 0, 0, 0 }, i2[3] = { 0, 0, 0 };
	i1[f.a1] = 1;
	i2[f.a2] = 1;
	UT_Vector3D p1, p2;
	const exint zero = 0;
	vol->indexToPos( zero, zero, zero, f.origin );
	vol->indexToPos( i1[0], i1[1], i1[2], p1 );
	vol->indexToPos( i2[0], i2[1], i2[2], p2 );
	f.e1 = p1 - f.origin;
	f.e2 = p2 - f.origin;

	// Heights run along the thin axis of the volume's transform.
	const UT_Matrix3& x = vol->getTransform();
	const auto flat = static_cast<unsigned>( f.flat );
	f.up = UT_Vector3D( x( flat, 0 ), x( flat, 1 ), x( flat, 2 ) );
	if ( !( f.up.length() > 1e-12 ) )
		f.up = cross( f.e1, f.e2 );
	const double len = f.up.length();
	if ( !( len > 1e-12 ) || !( f.e1.length() > 1e-12 ) || !( f.e2.length() > 1e-12 ) )
		return false;
	f.up /= len;
	for ( const UT_Vector3D* v : { &f.origin, &f.e1, &f.e2, &f.up } )
		for ( int k = 0; k < 3; ++k )
			if ( !std::isfinite( ( *v )[k] ) )
				return false;
	return true;
}

// The heights, [i + j * n1]. False if any is not finite.
bool readHeights( const GEO_PrimVolume* vol, const HeightFrame& f, std::vector<float>& out )
{
	out.assign( static_cast<size_t>( f.n1 ) * static_cast<size_t>( f.n2 ), 0.0f );
	UT_VoxelArrayReadHandleF handle;
	handle = vol->getVoxelHandle();
	UT_VoxelArrayIteratorF vit;
	vit.setConstArray( &*handle );
	for ( vit.rewind(); !vit.atEnd(); vit.advance() )
	{
		const int idx[3] = { vit.x(), vit.y(), vit.z() };
		const float v = vit.getValue();
		if ( !std::isfinite( v ) )
			return false;
		out[static_cast<size_t>( idx[f.a1] ) + static_cast<size_t>( idx[f.a2] ) * static_cast<size_t>( f.n1 )] = v;
	}
	return true;
}

uint64_t hashFrame( uint64_t sig, const HeightFrame& f )
{
	sig = b3dop::mixHash( sig, static_cast<uint64_t>( f.n1 ) );
	sig = b3dop::mixHash( sig, static_cast<uint64_t>( f.n2 ) );
	for ( const UT_Vector3D* v : { &f.origin, &f.e1, &f.e2, &f.up } )
		for ( int k = 0; k < 3; ++k )
			sig = b3dop::mixDouble( sig, ( *v )[k] );
	return sig;
}

// The height field as triangles in object space, facing up (counter-clockwise
// seen from above): for a transform a Box3D height field cannot take (shear).
void buildHeightMesh( const GEO_PrimVolume* vol, const HeightFrame& f, const std::vector<float>& heights, TriMesh& out )
{
	out.xyz.clear();
	out.tris.clear();
	out.xyz.reserve( heights.size() * 3 );
	for ( int j = 0; j < f.n2; ++j )
		for ( int i = 0; i < f.n1; ++i )
		{
			exint idx[3] = { 0, 0, 0 };
			idx[f.a1] = i;
			idx[f.a2] = j;
			UT_Vector3D p;
			vol->indexToPos( idx[0], idx[1], idx[2], p ); // follows any taper
			p +=
				f.up * static_cast<double>(
						   heights[static_cast<size_t>( i ) + static_cast<size_t>( j ) * static_cast<size_t>( f.n1 )] );
			if ( out.xyz.empty() ) // relative to the first vertex: the volume may be far away
				for ( int k = 0; k < 3; ++k )
					out.origin[k] = p[k];
			for ( int k = 0; k < 3; ++k )
				out.xyz.push_back( static_cast<float>( p[k] - out.origin[k] ) );
		}
	// (e1, e2, up) right-handed: (i, j) -> (i+1, j) -> (i+1, j+1) turns
	// counter-clockwise seen from up.
	const bool ccw = dot( cross( f.e1, f.e2 ), f.up ) > 0.0;
	for ( int j = 0; j + 1 < f.n2; ++j )
		for ( int i = 0; i + 1 < f.n1; ++i )
		{
			const int32_t v00 = j * f.n1 + i, v10 = v00 + 1, v01 = v00 + f.n1, v11 = v01 + 1;
			const int32_t t[6] = { v00, v10, v11, v00, v11, v01 };
			for ( int k = 0; k < 6; k += 3 )
			{
				out.tris.push_back( t[k] );
				out.tris.push_back( ccw ? t[k + 1] : t[k + 2] );
				out.tris.push_back( ccw ? t[k + 2] : t[k + 1] );
			}
		}
}

void destroyAffector( Box3DSharedState& st, Box3DAffectorBody& ab )
{
	if ( ab.handle )
		st.world.destroyBody( ab.handle );
	ab.handle = 0;
	clearPointSpheres( st, ab );
}

// ---- gather: every affector of a solved object, once, that we do not solve
// ourselves ----
std::vector<const SIM_Object*> gatherAffectors( SIM_ObjectArray& objects )
{
	std::unordered_set<int> solved;
	for ( int i = 0; i < objects.entries(); ++i )
		solved.insert( objects( i )->getObjectId() );

	std::vector<const SIM_Object*> affectors;
	std::unordered_set<int> seen;
	// Each relationship once, for the affectors of the objects in it: asking
	// every object for its own (SIM_Object::getConstAffectors) walks the
	// relationship's whole group each time, which is quadratic in the objects
	// when thousands share one (30 ms a step for 2000 RBD Objects).
	const SIM_DataFilterByType collide( kCollideRelationship );
	std::unordered_set<const SIM_Relationship*> visited;
	for ( int i = 0; i < objects.entries(); ++i )
	{
		const SIM_Object* obj = objects( i );
		const int count = obj->getNumRelationships( true );
		for ( int r = 0; r < count; ++r )
		{
			const SIM_Relationship* rel = obj->getRelationship( true, r );
			if ( !rel || !visited.insert( rel ).second )
				continue;
			const SIM_Data* type = rel->getConstRelationshipTypeData();
			if ( !type || !collide.acceptData( type, "" ) )
				continue;
			for ( int j = 0; j < rel->getAffGroupEntries(); ++j )
			{
				const SIM_Object* a = rel->getAffGroupObject( j );
				if ( !a )
					continue;
				const int id = a->getObjectId();
				if ( solved.count( id ) || !seen.insert( id ).second )
					continue;
				affectors.push_back( a );
			}
		}
	}
	return affectors;
}

// An affector as one sync reads it: its transform (split into pose and scale),
// its material, and the signature of what its mesh shape depends on.
struct AffectorInput
{
	double m[16] = {}; // world transform, row-vector layout
	double pos[3] = {};
	float rot[4] = { 0, 0, 0, 1 };
	float scale[3] = { 1, 1, 1 };
	bool rigid = false; // pose + per-axis scale; else the matrix is baked
	b3dop::BodySettings body;
	uint64_t sig = 0;
	uint64_t meshSig = 0; // `sig` without the material

	// A height field (see prepareHeightField): `heightField` builds a Box3D
	// height field posed by pos / rot with `scale` as its grid spacing and
	// height scale; otherwise `volume` set means its triangles, as a mesh.
	const GEO_PrimVolume* volume = nullptr;
	HeightFrame frame;
	bool heightField = false;
	bool transposed = false; // grid columns along a2 (keeps the frame right-handed)

	// A ground (a Ground Plane DOP): a wide, deep box (groundBoxSpec) whose top
	// is the object's local y = 0, facing +y, posed by pos / rot. The geometry
	// and scale are ignored.
	bool plane = false;
};

// A Ground Plane DOP (or any object whose Volume representation is an Implicit
// Plane): its collision is the ground box, not the guide grid.
bool isGroundPlane( const SIM_Object& obj )
{
	const SIM_Geometry* geo = obj.getGeometry();
	if ( !geo )
		return false;
	const SIM_SDF* sdf = SIM_DATA_GETCONST( *geo, "Volume", SIM_SDF );
	return sdf && sdf->getMode() == kImplicitPlaneMode;
}

// The object's world transform (position + any scale). False if it is not
// finite.
bool readAffectorTransform( const SIM_Object& obj, AffectorInput& in )
{
	UT_DMatrix4 xf;
	SIMgetGeometryTransform( xf, obj );
	box3dToArray( xf, in.m );
	for ( double d : in.m )
		if ( !std::isfinite( d ) )
			return false;

	// Rotation + per-axis scale + translation: the body takes the pose and the
	// mesh shape the scale, so an animated transform never rebuilds the mesh.
	// Shear or mirroring: baked.
	in.rigid = b3dop::decomposeScaledRigid( in.m, in.pos, in.rot, in.scale );
	return true;
}

// Where a body sits whose shape is relative to `origin` (object space): that
// point through the object's transform. A rigid transform with a zero origin
// is its own position.
void meshBodyPosition( const AffectorInput& in, const double origin[3], double out[3] )
{
	if ( in.rigid && origin[0] == 0.0 && origin[1] == 0.0 && origin[2] == 0.0 )
		b3dop::copy3( out, in.pos );
	else
		b3dop::xformPoint( in.m, origin, out );
}

// Material (bodies are always static): a Box3D Data node on the affector sets
// friction and bounce; without one, the object's own Friction and Bounce
// (PhysicalParms: Static Object's and Ground Plane's Physical tab, as RBD
// Object's are read), else Box3D Data's defaults.
b3dop::BodySettings affectorBodySettings( const SIM_Object& obj )
{
	b3dop::BodySettings body = b3dop::nodeBodyDefaults();
	if ( const SIM_Box3DData* node = SIM_DATA_GETCONST( obj, kBox3DDataName, SIM_Box3DData ) )
		body = node->toBodySettings();
	else if ( const SIM_Data* phys = obj.getConstNamedSubData( "PhysicalParms" ) )
	{
		// Box3D asserts on negative material values: those keep the default.
		fpreal64 v = 0.0;
		if ( box3dDataOption( *phys, "friction", v ) && std::isfinite( v ) && v >= 0.0 )
			body.props.friction = static_cast<float>( v );
		if ( box3dDataOption( *phys, "bounce", v ) && std::isfinite( v ) && v >= 0.0 )
			body.props.restitution = static_cast<float>( v );
	}
	body.type = b3dop::BodySettings::Type::Static;
	return body;
}

// A mesh signature with `in`'s material on top.
uint64_t withMaterial( uint64_t meshSig, const AffectorInput& in )
{
	const float mat[2] = { in.body.props.friction, in.body.props.restitution };
	return b3dop::mixHash( meshSig, b3dop::hashFloats( mat, 2 ) );
}

// `sig`, and `meshSig` from what the geometry gives: the material on top.
void setSignature( AffectorInput& in, uint64_t meshSig )
{
	in.meshSig = meshSig;
	in.sig = withMaterial( meshSig, in );
}

// What the shape depends on: the points and polygons, the material, and (when
// it cannot be split into pose and scale) the whole matrix, which is baked into
// the vertices.
void setAffectorSignature( const GU_Detail* gdp, AffectorInput& in )
{
	uint64_t sig = geometryIdentity( gdp, /*withUniqueId=*/false );
	sig = b3dop::mixHash( sig, in.rigid ? 1 : 2 );
	if ( !in.rigid )
		for ( double d : in.m )
			sig = b3dop::mixDouble( sig, d );
	setSignature( in, sig );
}

// A ground depends only on its material and size: the pose is the body's.
uint64_t planeSignature( const AffectorInput& in, const b3dop::GroundSize& ground )
{
	const float mat[2] = { in.body.props.friction, in.body.props.restitution };
	return b3dop::mixHash( b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, 5 ), b3dop::hashFloats( mat, 2 ) ),
						   b3dop::hashFloats( ground.size, 3 ) );
}

// A height-field affector. The Box3D height field's frame (columns along x,
// heights up y, rows along z) is the volume's (e1, up, e2), or (e2, up, e1)
// when that one is mirrored; times the object's transform it must still be a
// rotation with a positive scale per axis. The pose then goes to the body and
// the scale into the height field (so a scale change rebuilds it). Anything
// else (shear, a scale along a slanted axis) falls back to its triangles.
// The heights are hashed only when the geometry changed (`ab` keeps the hash).
bool prepareHeightField( Box3DAffectorBody& ab, const GU_Detail* gdp, const GEO_PrimVolume* vol, AffectorInput& in,
						 std::vector<float>& heights, bool& heightsRead )
{
	heightsRead = false;
	if ( !readHeightFrame( vol, in.frame ) )
		return false;
	in.volume = vol;
	const HeightFrame& f = in.frame;

	const uint64_t source = geometryIdentity( gdp, /*withUniqueId=*/true );
	if ( !ab.heightsKnown || ab.heightSource != source )
	{
		if ( !readHeights( vol, f, heights ) )
			return false;
		heightsRead = true;
		ab.heightHash = b3dop::hashFloats( heights.data(), heights.size() );
		ab.heightSource = source;
		ab.heightsKnown = true;
	}

	const UT_Vector3D u1 = f.e1 / f.e1.length(), u2 = f.e2 / f.e2.length();
	for ( int attempt = 0; attempt < 2 && !in.heightField; ++attempt )
	{
		const bool transposed = attempt == 1;
		const UT_Vector3D &bx = transposed ? u2 : u1, &bz = transposed ? u1 : u2;
		const double local[16] = { bx[0], bx[1], bx[2], 0, f.up[0],		f.up[1],	 f.up[2],	  0,
								   bz[0], bz[1], bz[2], 0, f.origin[0], f.origin[1], f.origin[2], 1 };
		double world[16];
		for ( int r = 0; r < 4; ++r )
			for ( int c = 0; c < 4; ++c )
			{
				double v = 0.0;
				for ( int k = 0; k < 4; ++k )
					v += local[4 * r + k] * in.m[4 * k + c];
				world[4 * r + c] = v;
			}
		double pos[3];
		float rot[4], sc[3];
		if ( !b3dop::decomposeScaledRigid( world, pos, rot, sc ) )
			continue;
		const double stepX = ( transposed ? f.e2 : f.e1 ).length();
		const double stepZ = ( transposed ? f.e1 : f.e2 ).length();
		in.heightField = true;
		in.transposed = transposed;
		in.rigid = true; // the pose and scale above
		b3dop::copy3( in.pos, pos );
		b3dop::copy4( in.rot, rot );
		in.scale[0] = static_cast<float>( stepX * sc[0] );
		in.scale[1] = sc[1];
		in.scale[2] = static_cast<float>( stepZ * sc[2] );
	}

	// Heights, grid, material and mode; a height field also its scale, the
	// triangle fallback (like a mesh) its matrix when baked.
	uint64_t sig = b3dop::mixHash( b3dop::kHashSeed, ab.heightHash );
	sig = hashFrame( sig, f );
	if ( in.heightField )
	{
		sig = b3dop::mixHash( sig, in.transposed ? 3 : 4 );
		sig = b3dop::mixHash( sig, b3dop::hashFloats( in.scale, 3 ) );
	}
	else
	{
		sig = b3dop::mixHash( sig, in.rigid ? 1 : 2 );
		if ( !in.rigid )
			for ( double d : in.m )
				sig = b3dop::mixDouble( sig, d );
	}
	setSignature( in, sig );
	return true;
}

// ---- update: the same shape as last time
// A moved (animated) object only needs a new pose and / or mesh scale; a failed
// build (handle 0) stays failed until the signature changes.
void updateAffector( Box3DSharedState& st, Box3DAffectorBody& ab, const AffectorInput& in, Box3DAffectorCounts& counts )
{
	if ( !ab.handle )
	{
		st.diagnostics.add( Warning::AffectorNoGeometry );
		return;
	}

	// Rolling resistance and conveyor velocity are not in the signature: a change
	// (an animated belt speed) updates the shapes instead of rebuilding the mesh.
	const b3dop::BodyProps& props = in.body.props;
	if ( ab.rolling != props.rollingResistance || !std::equal( ab.tangent, ab.tangent + 3, props.tangentVelocity ) )
	{
		st.world.setSurface( ab.handle, props.rollingResistance, props.tangentVelocity );
		ab.rolling = props.rollingResistance;
		b3dop::copy3( ab.tangent, props.tangentVelocity );
	}
	if ( !in.rigid )
		return;

	double pos[3];
	meshBodyPosition( in, ab.meshOrigin, pos );
	const float* rot = in.rot;
	const bool samePose = std::fabs( ab.pos[0] - pos[0] ) < 1e-9 && std::fabs( ab.pos[1] - pos[1] ) < 1e-9 &&
						  std::fabs( ab.pos[2] - pos[2] ) < 1e-9 && std::fabs( ab.rot[0] - rot[0] ) < 1e-7f &&
						  std::fabs( ab.rot[1] - rot[1] ) < 1e-7f && std::fabs( ab.rot[2] - rot[2] ) < 1e-7f &&
						  std::fabs( ab.rot[3] - rot[3] ) < 1e-7f;
	const bool sameScale = ab.scale[0] == in.scale[0] && ab.scale[1] == in.scale[1] && ab.scale[2] == in.scale[2];
	if ( !samePose )
	{
		if ( ab.movable && st.options.stepDt > 0.0f )
		{
			// Reach the new pose within the step, so the body pushes what it touches.
			if ( ab.motion == Box3DColliderMotion::Static )
				st.world.setType( ab.handle, b3dop::BodySettings::Type::Kinematic );
			st.world.setTargetTransform( ab.handle, pos, rot, st.options.stepDt );
			ab.motion = Box3DColliderMotion::Driven;
		}
		else
			st.world.setTransform( ab.handle, pos, rot );
		b3dop::copy3( ab.pos, pos );
		b3dop::copy4( ab.rot, rot );
	}
	else if ( ab.motion == Box3DColliderMotion::Driven )
	{
		// Stopped: clear the velocity the last target left.
		const float zero[3] = { 0.0f, 0.0f, 0.0f };
		st.world.setVelocity( ab.handle, zero, zero );
		ab.motion = Box3DColliderMotion::Kinematic;
	}
	if ( !sameScale )
	{
		st.world.setMeshScale( ab.handle, in.scale );
		b3dop::copy3( ab.scale, in.scale );
	}
	if ( !samePose || !sameScale )
		++counts.moved;
}

// ---- rigid moves of the points: a Deforming collider moved by a Transform SOP
// ----
// The geometry's identity without P: the primitives, the vertices' points and
// the counts. Equal before and after, a change of P alone is left.
uint64_t meshTopology( const GU_Detail* gdp )
{
	using b3dop::mixHash;
	uint64_t h = mixHash( b3dop::kHashSeed, 7 );
	h = mixHash( h,
				 gdp->getNumPrimitives() > 0 ? static_cast<uint64_t>( gdp->getPrimitiveList().getDataId() ) : ~0ull );
	h = mixHash( h, static_cast<uint64_t>( gdp->getTopology().getDataId() ) );
	h = mixHash( h, static_cast<uint64_t>( gdp->getNumPoints() ) );
	h = mixHash( h, static_cast<uint64_t>( gdp->getNumVertices() ) );
	return mixHash( h, static_cast<uint64_t>( gdp->getNumPrimitives() ) );
}

// The object's polygons as triangles. A mesh whose points changed (`changing`)
// keeps its triangulation (Box3DAffectorBody::triangulation), and while the
// polygons stay the same (meshTopology) the next change reads only the new P.
void triangulate( const GU_Detail* gdp, Box3DAffectorBody& ab, bool changing, TriMesh& out )
{
	const uint64_t topology = changing ? meshTopology( gdp ) : 0;
	if ( changing && !ab.triangulationPoints.empty() && ab.triangulationTopology == topology &&
		 box3dGatherPoints( gdp, ab.triangulationPoints, out.xyz, out.origin ) )
	{
		out.tris = ab.triangulation;
		return;
	}
	std::vector<int32_t>().swap( ab.triangulation );
	std::vector<GA_Offset>().swap( ab.triangulationPoints );
	out.xyz.clear();
	out.tris.clear();
	// Houdini polygons wind clockwise seen from their front; Box3D wants
	// counter-clockwise front faces, and its meshes are one-sided.
	box3dTriangulate( gdp, gdp->getPrimitiveRange(), false, true, out.xyz, out.tris, out.origin, nullptr,
					  changing ? &ab.triangulationPoints : nullptr );
	if ( !changing )
		return;
	ab.triangulation = out.tris;
	ab.triangulationTopology = topology;
}

// The points of a mesh just built because its points changed, relative to its
// origin: a later change that only moves them rigidly is followed instead of
// built again (followRigidMove). Nothing is kept if they lie on a line.
void captureBuiltPoints( Box3DAffectorBody& ab, const GU_Detail* gdp )
{
	ab.builtPoints.clear();
	ab.builtTopology = 0;
	ab.builtPoints.reserve( static_cast<size_t>( gdp->getNumPoints() ) * 3 );
	for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it )
	{
		const UT_Vector3D p = gdp->getPos3D( *it );
		for ( int k = 0; k < 3; ++k )
			ab.builtPoints.push_back( static_cast<float>( p[k] - ab.meshOrigin[k] ) );
	}
	if ( !b3dop::pickRigidAnchors( ab.builtPoints.data(), ab.builtPoints.size() / 3, ab.builtAnchors ) )
	{
		ab.builtPoints.clear();
		ab.builtPoints.shrink_to_fit();
		return;
	}
	const float* a = &ab.builtPoints[3 * ab.builtAnchors[0]];
	const float* b = &ab.builtPoints[3 * ab.builtAnchors[1]];
	const double d[3] = { static_cast<double>( b[0] - a[0] ), static_cast<double>( b[1] - a[1] ),
						  static_cast<double>( b[2] - a[2] ) };
	ab.builtSize = b3dop::length3( d );
	ab.builtTopology = meshTopology( gdp );
}

// The points' move since the build, put before the object's transform: `in`
// takes the combined matrix and its pose and scale. False if that is not a
// pose and a scale (a scaled object turned by the move shears); `in` is then
// left as it was.
bool applyMeshMove( const Box3DAffectorBody& ab, AffectorInput& in )
{
	if ( !ab.meshMoved )
		return true;
	double m[16], pos[3];
	float rot[4], scale[3];
	b3dop::mulMatrix4( ab.meshMove, in.m, m );
	if ( !b3dop::decomposeScaledRigid( m, pos, rot, scale ) )
		return false;
	b3dop::copy3( in.pos, pos );
	b3dop::copy4( in.rot, rot );
	b3dop::copy3( in.scale, scale );
	std::copy( m, m + 16, in.m );
	return true;
}

// A mesh whose points only moved rigidly since it was built (the same
// primitives, every point where one rotation and translation of the built
// points puts it): the body follows them as it follows a moved object
// transform, driven so it pushes what it touches, instead of a new mesh being
// built. The move is kept for the steps after (`meshMove`). False: build again.
bool followRigidMove( Box3DSharedState& st, Box3DAffectorBody& ab, const GU_Detail* gdp, const AffectorInput& in,
					  Box3DAffectorCounts& counts )
{
	if ( !ab.handle || !ab.poseKnown || !ab.movable || !in.rigid || ab.builtPoints.empty() ||
		 withMaterial( ab.meshSignature, in ) != ab.signature ||
		 static_cast<size_t>( gdp->getNumPoints() ) * 3 != ab.builtPoints.size() ||
		 meshTopology( gdp ) != ab.builtTopology )
		return false;
	auto built = [&]( size_t i, double p[3] ) {
		for ( size_t k = 0; k < 3; ++k )
			p[k] = static_cast<double>( ab.builtPoints[3 * i + k] ) + ab.meshOrigin[k];
	};
	double from[9], to[9];
	for ( size_t a = 0; a < 3; ++a )
	{
		built( ab.builtAnchors[a], from + 3 * a );
		const UT_Vector3D p = gdp->getPos3D( gdp->pointOffset( static_cast<GA_Index>( ab.builtAnchors[a] ) ) );
		for ( int k = 0; k < 3; ++k )
			to[3 * a + static_cast<size_t>( k )] = p[k];
	}
	double move[16];
	if ( !b3dop::rigidFromThreePoints( from, to, move ) )
		return false;
	// The built points are floats: a still mesh reads back within float
	// rounding of its size, and a mesh that differs by less than this is not
	// worth a new tree.
	const double tol = 1e-5 * ab.builtSize + 1e-6;
	size_t i = 0;
	for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it, ++i )
	{
		double p[3], q[3];
		built( i, p );
		b3dop::xformPoint( move, p, q );
		const UT_Vector3D now = gdp->getPos3D( *it );
		const double d[3] = { q[0] - now[0], q[1] - now[1], q[2] - now[2] };
		if ( !( b3dop::dot3( d, d ) <= tol * tol ) )
			return false;
	}
	AffectorInput moved = in;
	double m[16];
	b3dop::mulMatrix4( move, in.m, m );
	if ( !b3dop::decomposeScaledRigid( m, moved.pos, moved.rot, moved.scale ) )
		return false;
	std::copy( m, m + 16, moved.m );
	std::copy( move, move + 16, ab.meshMove );
	ab.meshMoved = true;
	ab.signature = in.sig;
	ab.meshSignature = in.meshSig;
	updateAffector( st, ab, moved, counts );
	return true;
}

// ---- build
// ----------------------------------------------------------------------------------
// Shear or mirroring cannot be a body transform plus mesh scale: bake the
// matrix into the vertices (`baked`), relative to `bodyPos` where the body
// sits unturned. (Mirroring flips the winding, so flip the triangles back.)
void bakeTransform( const double m[16], TriMesh& mesh, const double bodyPos[3], std::vector<float>& baked )
{
	const size_t n = mesh.xyz.size() / 3;
	baked.resize( mesh.xyz.size() );
	for ( size_t i = 0; i < n; ++i )
	{
		double p[3];
		for ( size_t j = 0; j < 3; ++j )
			p[j] = static_cast<double>( mesh.xyz[3 * i + j] ) + mesh.origin[j];
		double q[3];
		b3dop::xformPoint( m, p, q );
		for ( int j = 0; j < 3; ++j )
			baked[3 * i + static_cast<size_t>( j )] = static_cast<float>( q[j] - bodyPos[j] );
	}
	double m3[9];
	b3dop::upper3x3( m, m3 );
	if ( b3dop::matrixDeterminant( m3 ) < 0.0 )
		for ( size_t t = 0; t + 2 < mesh.tris.size(); t += 3 )
			std::swap( mesh.tris[t + 1], mesh.tris[t + 2] );
}

// A Box3D height field from the volume: one static body at in.pos / in.rot.
bool buildHeightFieldBody( Box3DSharedState& st, Box3DAffectorBody& ab, const AffectorInput& in,
						   const std::vector<float>& heights, std::vector<float>& grid )
{
	const HeightFrame& f = in.frame;
	// Box3D's grid: [row * countX + column], columns along its x.
	const int countX = in.transposed ? f.n2 : f.n1;
	const int countZ = in.transposed ? f.n1 : f.n2;
	if ( !in.transposed )
		grid = heights; // [i + j * n1]: column i, row j
	else
	{
		grid.resize( heights.size() );
		for ( int j = 0; j < f.n2; ++j )
			for ( int i = 0; i < f.n1; ++i ) // column j, row i
				grid[static_cast<size_t>( i ) * static_cast<size_t>( countX ) + static_cast<size_t>( j )] =
					heights[static_cast<size_t>( i ) + static_cast<size_t>( j ) * static_cast<size_t>( f.n1 )];
	}
	const b3dop::BodySettings& body = in.body;
	const b3dop::BodyHandle h = st.world.createBody( body, in.pos, in.rot, nullptr );
	if ( !h )
		return false;
	if ( !st.world.createHeightFieldShape( h, body, grid.data(), countX, countZ, in.scale ) )
	{
		st.world.destroyBody( h );
		return false;
	}
	ab.handle = h;
	return true;
}

// (Re)build from scratch: one static body with one triangle mesh shape, or
// one height field. `mesh` holds the object-space triangles for a mesh.
void buildAffector( Box3DSharedState& st, Box3DAffectorBody& ab, int objectId, const AffectorInput& in, TriMesh& mesh,
					std::vector<float>& baked, const std::vector<float>& heights, Box3DAffectorCounts& counts )
{
	destroyAffector( st, ab );
	ab.signature = in.sig;
	ab.meshSignature = in.meshSig;
	ab.poseKnown = true;
	ab.meshOrigin[0] = ab.meshOrigin[1] = ab.meshOrigin[2] = 0.0;
	ab.movable = false;
	ab.motion = Box3DColliderMotion::Static;
	ab.meshMoved = false;
	ab.builtPoints.clear(); // (captureBuiltPoints keeps them again for a changing mesh)
	const b3dop::BodySettings& body = in.body;
	// Records the body just built and what it was given.
	auto built = [&]( b3dop::BodyHandle h, const double pos[3], const float rot[4], const float scale[3] ) {
		ab.handle = h;
		ab.rolling = body.props.rollingResistance;
		b3dop::copy3( ab.tangent, body.props.tangentVelocity );
		b3dop::copy3( ab.pos, pos );
		b3dop::copy4( ab.rot, rot );
		b3dop::copy3( ab.scale, scale );
		++counts.added;
	};

	if ( in.plane )
	{
		const b3dop::BodyHandle h = st.world.createBody( body, in.pos, in.rot, nullptr );
		if ( !h )
		{
			st.diagnostics.add( Warning::AffectorNoGeometry );
			return;
		}
		if ( !st.world.createShape( h, body, b3dop::groundSpec( st.world.settings().ground ) ) )
		{
			st.world.destroyBody( h );
			st.diagnostics.add( Warning::AffectorNoGeometry );
			return;
		}
		built( h, in.pos, in.rot, in.scale );
		++counts.planes;
		B3D_DEBUG_LOG( "  affector id=%d: static ground built", objectId );
		return;
	}

	if ( in.heightField )
	{
		if ( !buildHeightFieldBody( st, ab, in, heights, baked ) )
		{
			st.diagnostics.add( Warning::AffectorNoGeometry );
			return;
		}
		built( ab.handle, in.pos, in.rot, in.scale );
		++counts.heightFields;
		B3D_DEBUG_LOG( "  affector id=%d: static height field built, %d x %d", objectId, in.frame.n1, in.frame.n2 );
		return;
	}

	if ( mesh.tris.empty() )
	{
		st.diagnostics.add( Warning::AffectorNoGeometry );
		return;
	}
	const float* verts = mesh.xyz.data();
	// The body sits where the mesh's origin lands (its vertices are relative to
	// it), so a mesh far from the world origin keeps its precision.
	double bodyPos[3];
	meshBodyPosition( in, mesh.origin, bodyPos );
	b3dop::copy3( ab.meshOrigin, mesh.origin );
	float bodyRot[4] = { 0, 0, 0, 1 };
	float bodyScale[3] = { 1, 1, 1 };
	if ( in.rigid )
	{
		b3dop::copy4( bodyRot, in.rot );
		b3dop::copy3( bodyScale, in.scale );
	}
	else
	{
		bakeTransform( in.m, mesh, bodyPos, baked );
		verts = baked.data();
		++counts.baked;
	}

	const b3dop::BodyHandle h = st.world.createBody( body, bodyPos, bodyRot, nullptr );
	if ( !h )
	{
		st.diagnostics.add( Warning::AffectorNoGeometry );
		return;
	}
	if ( !st.world.createMeshShape( h, body, verts, static_cast<int>( mesh.xyz.size() / 3 ), mesh.tris.data(),
									static_cast<int>( mesh.tris.size() / 3 ), 0.0f, bodyScale ) )
	{
		st.world.destroyBody( h );
		st.diagnostics.add( Warning::AffectorNoGeometry );
		return;
	}
	built( h, bodyPos, bodyRot, bodyScale );
	ab.movable = in.rigid; // a baked transform keeps the body where it was built
	if ( in.volume )
		++counts.heightFields;
	B3D_DEBUG_LOG( "  affector id=%d: static mesh built, %d triangle(s)%s%s", objectId,
				   static_cast<int>( mesh.tris.size() / 3 ), in.volume ? " from a height field" : "",
				   in.rigid ? "" : " (transform baked)" );
}

// A collider seen for the first time (a rebuilt world has seen none) is built where it was before this step, then
// driven to where it is now, as in a world that had it all along: joints are made against the earlier pose
// (`current_P`), and it pushes what it touches. True if `in` now holds that earlier transform.
bool usePreviousPose( const SIM_Object& obj, AffectorInput& in )
{
	const SIM_Engine& engine = obj.getEngine();
	const SIM_Object* before = engine.getObjectAtTime( obj, engine.getSimulationTime() - engine.getTimeStep(), false );
	AffectorInput was = in;
	if ( !before || before == &obj || !readAffectorTransform( *before, was ) || !was.rigid )
		return false;
	in = was;
	return true;
}

// ---- remove: objects that are no longer affectors
// ---------------------------------------
void removeStaleAffectors( Box3DSharedState& st, Box3DAffectorCounts& counts )
{
	for ( auto it = st.affectors.begin(); it != st.affectors.end(); )
	{
		if ( it->second.stamp != st.syncStamp )
		{
			if ( it->second.handle )
				++counts.removed;
			counts.removed += static_cast<int>( it->second.spheres.size() );
			destroyAffector( st, it->second );
			it = st.affectors.erase( it );
		}
		else
			++it;
	}
}

} // namespace

void syncAffectorBodies( Box3DSharedState& st, SIM_ObjectArray& objects, Box3DAffectorCounts& counts,
						 const SIM_Solver* solver )
{
	const std::vector<const SIM_Object*> affectors = gatherAffectors( objects );
	counts.total = static_cast<int>( affectors.size() );

	TriMesh mesh;
	std::vector<float> baked, heights;
	for ( const SIM_Object* obj : affectors )
	{
		// A ground plane needs no geometry: its grid is only a guide.
		const bool plane = isGroundPlane( *obj );
		const SIM_Geometry* geo = obj->getGeometry();
		if ( !geo && !plane )
		{
			st.diagnostics.add( Warning::AffectorNoGeometry );
			continue;
		}
		// The lock and detail exist for the polygons and height fields only.
		std::unique_ptr<SIM_GeometryAutoReadLock> lock;
		const GU_Detail* gdp = nullptr;
		if ( !plane )
		{
			lock = std::make_unique<SIM_GeometryAutoReadLock>( geo );
			gdp = lock->getGdp();
			if ( !gdp )
			{
				st.diagnostics.add( Warning::AffectorNoGeometry );
				continue;
			}
		}

		Box3DAffectorBody& ab = st.affectors[obj->getObjectId()];
		ab.stamp = st.syncStamp;
		{
			const UT_String& nm = obj->getName();
			ab.name = nm.isstring() ? std::string( nm.buffer() ) : std::string();
		}

		AffectorInput in;
		if ( !readAffectorTransform( *obj, in ) )
		{
			st.diagnostics.add( Warning::AffectorNoGeometry );
			continue;
		}
		in.body = affectorBodySettings( *obj );

		if ( plane )
		{
			// Pose only: a scale on the object does not change the ground.
			if ( !in.rigid )
			{
				destroyAffector( st, ab );
				ab.poseKnown = false;
				st.diagnostics.add( Warning::AffectorNoGeometry );
				continue;
			}
			in.plane = true;
			in.scale[0] = in.scale[1] = in.scale[2] = 1.0f;
			in.sig = planeSignature( in, st.world.settings().ground );
			if ( ab.poseKnown && ab.signature == in.sig )
				updateAffector( st, ab, in, counts );
			else
				buildAffector( st, ab, obj->getObjectId(), in, mesh, baked, heights, counts );
			continue;
		}

		// Points and no primitives (particles): a sphere per point.
		if ( gdp->getNumPrimitives() == 0 && gdp->getNumPoints() > 0 )
		{
			if ( ab.handle )
			{ // it was a mesh before
				destroyAffector( st, ab );
				ab.poseKnown = false;
			}
			syncPointSpheres( st, ab, gdp, in.m, in.body, counts );
			continue;
		}
		if ( !ab.spheres.empty() ) // it was particles before
			clearPointSpheres( st, ab );

		// A height layer makes the affector a height field (its other primitives
		// are ignored); otherwise its polygons are a mesh.
		bool heightsRead = false;
		if ( const GEO_PrimVolume* vol = findHeightVolume( gdp ) )
		{
			if ( !prepareHeightField( ab, gdp, vol, in, heights, heightsRead ) )
			{
				destroyAffector( st, ab );
				ab.poseKnown = false;
				st.diagnostics.add( Warning::AffectorNoGeometry );
				continue;
			}
		}
		else
			setAffectorSignature( gdp, in );

		if ( ab.poseKnown && ab.signature == in.sig && applyMeshMove( ab, in ) )
		{
			updateAffector( st, ab, in, counts );
			continue;
		}
		if ( !in.volume && followRigidMove( st, ab, gdp, in, counts ) )
			continue;
		if ( in.volume && !heightsRead && !readHeights( in.volume, in.frame, heights ) )
		{
			destroyAffector( st, ab );
			ab.poseKnown = false;
			st.diagnostics.add( Warning::AffectorNoGeometry );
			continue;
		}
		// Geometry that replaces another is taken to keep changing (a deforming collider); a new material is not that.
		const bool changing = ab.handle != 0 && ab.poseKnown && ab.meshSignature != in.meshSig;
		mesh.xyz.clear();
		mesh.tris.clear();
		{
			UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Colliders}/{Triangulating" );
			if ( !in.volume )
				triangulate( gdp, ab, changing, mesh );
			else if ( !in.heightField )
				buildHeightMesh( in.volume, in.frame, heights, mesh );
		}
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Colliders}/{Building Shapes" );
		st.world.setMeshesChange( changing );
		const bool isNew = !ab.poseKnown && in.rigid && !in.heightField;
		const AffectorInput target = in;
		const bool earlier = isNew && usePreviousPose( *obj, in );
		buildAffector( st, ab, obj->getObjectId(), in, mesh, baked, heights, counts );
		st.world.setMeshesChange( false );
		if ( changing && ab.handle && ab.movable && !in.volume )
			captureBuiltPoints( ab, gdp );
		if ( earlier && ab.handle )
			updateAffector( st, ab, target, counts );
	}

	removeStaleAffectors( st, counts );
}
