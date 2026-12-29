// Box3DWholeObject.cpp
//
// One body per DOP object (RBD Object, RBD Point Object, ...): its pose in the
// object's Position data. Sync and write-back (docs/agents/whole-object.md).
#include "solver/Box3DWholeObject.h"

#include "core/Box3DRbdObject.h"
#include "solver/Box3DPointBody.h"
#include "solver/Box3DPointSync.h"
#include "solver/Box3DShapeBuild.h"
#include "solver/Box3DSolverInternal.h"

#include <UT/UT_BoundingBox.h>
#include <algorithm>
#include <cctype>
#include <string_view>
#include <type_traits>

namespace box3dsolver
{

// ---------------------------------------------------------------------------
// Whole-object bodies (RBD Object, RBD Point Object, ...)
// ---------------------------------------------------------------------------

// True for an object that is one rigid body as a whole rather than one body per
// point: it has a collider label (Colliders data, as RBD Object and its
// relatives attach) other than PackedObject (RBD Packed Object). An object
// without one (an Empty Object with a SOP Geometry) keeps its points as bodies.
bool isWholeObject( const SIM_Object& obj )
{
	const SIM_ColliderLabel* label = SIM_DATA_GETCONST( obj, SIM_COLLIDERS_DATANAME, SIM_ColliderLabel );
	if ( !label )
		return false;
	const UT_StringHolder name = label->getColliderLabel();
	return !( name.isstring() && std::string_view( name.c_str() ) == SIM_COLLIDERLABEL_PACKEDOBJECT );
}

namespace
{

// readWholePose from the Position data itself (null: false).
bool readPositionPose( const SIM_Position* pos, double pivot[3], Box3DBodyPose& out, const double* forcePivot )
{
	if ( !pos )
		return false;
	UT_Vector3 pv( 0.0f, 0.0f, 0.0f );
	pos->getPivot( pv );
	UT_DMatrix4 xf;
	pos->getTransform( xf );
	double m[16];
	box3dToArray( xf, m );
	const double pvd[3] = { forcePivot ? forcePivot[0] : pv.x(), forcePivot ? forcePivot[1] : pv.y(),
							forcePivot ? forcePivot[2] : pv.z() };
	double wp[3];
	b3dop::xformPoint( m, pvd, wp );
	if ( !b3dop::finite3( wp ) )
		return false;
	for ( int i = 0; i < 3; ++i )
	{
		pivot[i] = pvd[i];
		out.pos[i] = wp[i];
	}
	UT_Quaternion q;
	pos->getOrientation( q );
	out.rot[0] = static_cast<float>( q.x() );
	out.rot[1] = static_cast<float>( q.y() );
	out.rot[2] = static_cast<float>( q.z() );
	out.rot[3] = static_cast<float>( q.w() );
	b3dop::sanitizeQuat( out.rot );
	for ( int i = 0; i < 3; ++i )
		out.lin[i] = out.ang[i] = 0.0f;
	if ( const SIM_Motion* mo = SIM_DATA_CASTCONST( pos, SIM_Motion ) )
	{
		const UT_Vector3 v = mo->getVelocity();
		const UT_Vector3 w = mo->getAngularVelocity(); // radians per second
		const float lin[3] = { v.x(), v.y(), v.z() }, ang[3] = { w.x(), w.y(), w.z() };
		if ( b3dop::finite3( lin ) && b3dop::finite3( ang ) )
			for ( int i = 0; i < 3; ++i )
			{
				out.lin[i] = lin[i];
				out.ang[i] = ang[i];
			}
	}
	return true;
}

} // namespace

// The body's pose from the object's Position data: the world position of the
// pivot and the orientation, plus the velocities of a SIM_Motion (RBD Object's
// RBD State is one). False if the object has no Position data (pose and pivot
// untouched then). `forcePivot` (object space) replaces the data's pivot: the
// pose is the same transform, the pivot only picks which point of the object
// the body origin is.
bool readWholePose( const SIM_Object& obj, double pivot[3], Box3DBodyPose& out, const double* forcePivot )
{
	return readPositionPose( SIM_DATA_GETCONST( obj, SIM_POSITION_DATANAME, SIM_Position ), pivot, out, forcePivot );
}

namespace
{

// A data's marker: its unique id, which Houdini renews on every non-const
// access, so on any edit (SIM_Data::setUniqueId). ~0 for no data.
uint64_t dataMark( const SIM_Data* d )
{
	if ( !d )
		return ~0ull;
	const UT_Guid& g = d->getUniqueId();
	return b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, static_cast<uint64_t>( g.hash() ) ),
						   static_cast<uint64_t>( g.sessionId() ) );
}

// What a whole object's scan reads besides its Position data: the geometry
// (its data and contents) and its own transform, the solver's Bounding Box
// Inertia, and Box3D Data, else the RBD Object's own settings that are not in
// RBD State (readRbdObjectSettings). Equal, with Position data as the mirror
// has it: the scan would change nothing.
uint64_t wholeObjectMarks( const Box3DSharedState& st, const SIM_Object& obj, const SIM_Geometry& geo,
						   const GU_Detail* gdp, const SIM_Box3DData* dataNode, const double m[16] )
{
	using b3dop::mixHash;
	uint64_t h = mixHash( geometryIdentity( gdp ), dataMark( &geo ) );
	for ( int i = 0; i < 16; ++i )
		h = b3dop::mixDouble( h, m[i] );
	h = mixHash( h, st.options.shapeBoundsInertia ? 1u : 2u );
	if ( dataNode )
		return mixHash( mixHash( h, 3u ), dataMark( dataNode ) );
	h = mixHash( mixHash( h, 4u ), dataMark( obj.getConstNamedSubData( "SolverParms" ) ) );
	h = mixHash( h, dataMark( obj.getConstNamedSubData( "PhysicalParms" ) ) );
	return mixHash( h, dataMark( geo.getConstNamedSubData( "BulletData" ) ) );
}

// RBD State's inertia options: `computeinertialtensor` (off keeps the computed
// inertia) and `computeinertialtensortype` (Use Volume / Use Bounding Box, an
// index or a token naming the box).
void readInertiaType( const SIM_Data* state, b3dop::RbdObjectSettings& r )
{
	if ( !state )
		return;
	const SIM_Options* opts = box3dDataOptions( *state );
	fpreal64 v = 0.0;
	if ( box3dDataOption( *state, opts, "computeinertialtensor", v ) )
	{
		r.hasComputeInertia = true;
		r.computeInertia = v != 0.0;
	}
	UT_StringHolder token;
	if ( box3dDataOption( *state, opts, "computeinertialtensortype", v ) )
	{
		r.hasInertiaType = true;
		r.boundsInertiaType = static_cast<int>( v ) == b3dop::kRbdInertiaTypeBounds;
	}
	else if ( box3dDataOption( *state, opts, "computeinertialtensortype", token ) && token.isstring() )
	{
		std::string t( token.c_str() );
		std::transform( t.begin(), t.end(), t.begin(),
						[]( unsigned char ch ) { return static_cast<char>( std::tolower( ch ) ); } );
		r.hasInertiaType = true;
		r.boundsInertiaType = t.find( "box" ) != std::string::npos || t.find( "bound" ) != std::string::npos;
	}
}

// The points of the geometry's pieces in object space (`m` applied), as xyz
// triples.
std::vector<double> objectPoints( const GU_Detail* gdp, const double m[16] )
{
	PieceGroup g;
	collectPieces( gdp, g );
	std::vector<double> out;
	for ( const NamedPiece& np : g.pieces )
		for ( size_t k = 0; 3 * k + 2 < np.xyz.size(); ++k )
		{
			double p[3];
			np.point( k, p );
			double o[3];
			b3dop::xformPoint( m, p, o );
			out.insert( out.end(), o, o + 3 );
		}
	return out;
}

// Full side lengths of the geometry's bounding box in object space.
void objectBoundsExtents( const GU_Detail* gdp, const double m[16], float extents[3] )
{
	UT_BoundingBoxD box;
	box.initBounds();
	const std::vector<double> pts = objectPoints( gdp, m );
	for ( size_t k = 0; k + 2 < pts.size(); k += 3 )
		if ( b3dop::finite3( &pts[k] ) )
			box.enlargeBounds( pts[k], pts[k + 1], pts[k + 2] );
	for ( int c = 0; c < 3; ++c )
		extents[c] = box.isValid() ? static_cast<float>( box.sizeAxis( c ) ) : 0.0f;
}

// One data with its options looked up once (each read would cast again).
struct Source
{
	const SIM_Data* data;
	const SIM_Options* opts;
	explicit Source( const SIM_Data* d )
		: data( d )
		, opts( d ? box3dDataOptions( *d ) : nullptr )
	{
	}
	template <class T> bool get( const char* name, T& out ) const
	{
		return data && box3dDataOption( *data, opts, name, out );
	}
};

// The RBD Object's own settings (used without Box3D Data): mass and inertia
// from its RBD State (Position), whether it is active from SolverParms,
// friction and bounce from PhysicalParms, the shape from its geometry's
// BulletData. Each option is read if the data has it
// (b3dop::RbdObjectSettings names them).
b3dop::RbdObjectSettings readRbdObjectSettings( const SIM_Object& obj, const SIM_Geometry& geo )
{
	b3dop::RbdObjectSettings r;
	auto number = []( const Source& d, const char* name, bool& has, auto& out ) {
		fpreal64 v = 0.0;
		if ( d.get( name, v ) && std::isfinite( v ) )
		{
			has = true;
			out = static_cast<std::remove_reference_t<decltype( out )>>( v );
		}
	};
	auto toggle = []( const Source& d, const char* name, bool& has, bool& out ) {
		fpreal64 v = 0.0;
		if ( d.get( name, v ) )
		{
			has = true;
			out = v != 0.0;
		}
	};
	auto vec = []( const Source& d, const char* name, float out[3] ) {
		UT_Vector3D v;
		if ( d.get( name, v ) && std::isfinite( v.x() ) && std::isfinite( v.y() ) && std::isfinite( v.z() ) )
			for ( unsigned i = 0; i < 3; ++i )
				out[i] = static_cast<float>( v( i ) );
	};

	const SIM_Data* stateData = obj.getConstNamedSubData( SIM_POSITION_DATANAME );
	const Source state( stateData );
	toggle( state, "computemass", r.hasComputeMass, r.computeMass );
	number( state, "density", r.hasDensity, r.density );
	number( state, "mass", r.hasMass, r.mass );
	number( state, "inertialtensorstiffness", r.hasInertia, r.inertiaStiffness );
	readInertiaType( stateData, r );

	// Create Active Object
	toggle( Source( obj.getConstNamedSubData( "SolverParms" ) ), "ActiveValue", r.hasActive, r.active );

	const Source phys( obj.getConstNamedSubData( "PhysicalParms" ) );
	number( phys, "friction", r.hasFriction, r.friction );
	number( phys, "bounce", r.hasBounce, r.bounce );

	const Source bullet( geo.getConstNamedSubData( "BulletData" ) );
	if ( bullet.data )
	{
		UT_StringHolder georep;
		if ( bullet.get( "bullet_georep", georep ) && georep.isstring() )
		{
			r.hasGeorep = true;
			r.georep = std::string( georep.c_str() );
		}
		toggle( bullet, "bullet_autofit", r.hasAutofit, r.autofit );
		toggle( bullet, "bullet_groupconnected", r.hasGroupConnected, r.groupConnected );
		vec( bullet, "bullet_primS", r.primS );
		vec( bullet, "bullet_primT", r.primT );
		float deg[3] = { 0, 0, 0 };
		vec( bullet, "bullet_primR", deg );
		box3dEulerToQuat( deg, r.primRot ); // Euler XYZ degrees, as for points
		bool unused = false;
		number( bullet, "bullet_radius", unused, r.radius );
		number( bullet, "bullet_length", unused, r.length );
	}
	return r;
}

// A whole object's shapes: the hand-set box / sphere / capsule (Bullet Data
// with AutoFit off), else built from the geometry.
BuiltShapes wholeObjectShapes( b3dop::Box3DWorld& world, const GU_Detail* gdp, const double m[16],
							   const double pivot[3], const b3dop::WholeObjectSetup& setup )
{
	if ( setup.explicitShape )
	{
		BuiltShapes out;
		Piece pc;
		pc.spec = setup.spec;
		pc.volume = b3dop::shapeVolume( pc.spec );
		out.totalVolume = pc.volume;
		out.pieces.push_back( pc );
		return out;
	}
	return buildWholeObjectShapes( world, gdp, m, pivot, setup.node.defaultShape, setup.node.hullPerConnectedSet,
								   setup.node.type == b3dop::BodySettings::Type::Static );
}

// What a whole object's shapes are built from: the geometry, its own transform,
// the pivot and the shape settings (Box3D Data's, or the RBD Object's Bullet
// Data). Equal: nothing to rebuild.
uint64_t wholeObjectShapeSig( const GU_Detail* gdp, const double m[16], const double pivot[3],
							  const b3dop::WholeObjectSetup& setup )
{
	const b3dop::BodySettings& node = setup.node;
	using b3dop::mixHash;
	uint64_t h = geometryIdentity( gdp );
	// The primitive attributes the pieces are made from (kPieceSourceAttribs).
	for ( const char* attrib : kPieceSourceAttribs )
	{
		const GA_Attribute* a = gdp->findPrimitiveAttribute( attrib );
		h = mixHash( h, a ? static_cast<uint64_t>( a->getDataId() ) : ~0ull );
	}
	for ( int i = 0; i < 16; ++i )
		h = b3dop::mixDouble( h, m[i] );
	for ( int i = 0; i < 3; ++i )
		h = b3dop::mixDouble( h, pivot[i] );
	h = mixHash( h, static_cast<uint64_t>( node.defaultShape ) );
	h = mixHash( h, node.hullPerConnectedSet ? 1u : 2u );
	// A static concave object is a triangle mesh, so the shapes depend on it.
	h = mixHash( h, node.type == b3dop::BodySettings::Type::Static ? 4u : 5u );
	if ( setup.explicitShape )
	{
		h = mixHash( mixHash( h, 3u ), b3dop::hashShapeSpec( setup.spec ) );
	}
	return h ? h : 1;
}

// The object's record, reset for a whole-object scan (anchors name the
// object; syncWholeObject sets canSkip at the end).
Box3DObjectSync& beginWholeObjectSync( Box3DSharedState& st, int objectId, bool addImpact )
{
	Box3DObjectSync& os = st.objectSync[objectId];
	os.visited = st.syncStamp;
	os.liveStamp = st.syncStamp;
	os.addImpact = addImpact;
	os.touchEvents = false; // no points to write them on
	os.wholeObject = true;
	os.canSkip = false;
	os.propsKnown = false;
	os.entryCount = 0;
	os.bodies.clear();
	os.byName.clear(); // anchors name the object itself (Anchors: one body)
	os.nameSig = 0;
	os.namesKnown = st.wantNames;
	return os;
}

// The centre of the geometry's bounding box in object space (the pivot of an
// object without Position data).
void boundsCentre( const GU_Detail* gdp, const double m[16], double centre[3] )
{
	UT_BoundingBoxD box;
	box.initBounds();
	for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it )
	{
		double pd[3];
		box3dPos( gdp, *it, pd );
		double o[3];
		b3dop::xformPoint( m, pd, o );
		if ( b3dop::finite3( o ) )
			box.enlargeBounds( o[0], o[1], o[2] );
	}
	// With no points the box is empty and its centre is zero.
	const UT_Vector3D mid = box.center();
	for ( int i = 0; i < 3; ++i )
		centre[i] = mid( i );
}

// The centroid (and volume) of the convex hull of xyz triples; false when no
// hull can be made (flat or fewer than four points). Built about the first
// point, so far geometry keeps its precision in float.
bool pointsHullCentroid( const std::vector<double>& pts, double centre[3], double* volume )
{
	if ( pts.size() < 12 )
		return false;
	std::vector<float> rel;
	rel.reserve( pts.size() );
	for ( size_t k = 0; k < pts.size(); ++k )
		rel.push_back( static_cast<float>( pts[k] - pts[k % 3] ) );
	if ( !b3dop::Box3DWorld::hullCentroid( rel.data(), static_cast<int>( pts.size() / 3 ), centre, volume ) )
		return false;
	for ( size_t k = 0; k < 3; ++k )
		centre[k] += pts[k];
	return true;
}

// The centre of volume of the geometry's polygons in object space, taken as a
// closed mesh; false when they enclose none (open, flat or no polygons).
bool meshCentreOfMass( const GU_Detail* gdp, const double m[16], double centre[3] )
{
	std::vector<float> xyz;
	std::vector<int32_t> tris;
	double origin[3];
	box3dTriangulate( gdp, gdp->getPrimitiveRange(), false, false, xyz, tris, origin );
	if ( tris.empty() )
		return false;
	std::vector<double> obj( xyz.size() );
	for ( size_t k = 0; k + 2 < xyz.size(); k += 3 )
	{
		const double p[3] = { static_cast<double>( xyz[k] ) + origin[0], static_cast<double>( xyz[k + 1] ) + origin[1],
							  static_cast<double>( xyz[k + 2] ) + origin[2] };
		b3dop::xformPoint( m, p, &obj[k] );
	}
	return b3dop::meshVolumeCentroid( obj.data(), obj.size() / 3, tris.data(), tris.size() / 3, centre );
}

// The centre of mass of a uniform solid of the geometry, as Bullet takes an RBD
// Object's pivot: a Concave shape's is the centre of volume of its polygons;
// with one hull per connected set, the sets' hulls' centroids weighted by their
// volumes; else the centroid of the convex hull of all the points. Each falls
// back to the next when it has nothing to measure, and the last to the
// bounding box centre.
void objectCentreOfMass( const GU_Detail* gdp, const double m[16], b3dop::ShapeType type, bool hullPerConnected,
						 double centre[3] )
{
	if ( type == b3dop::ShapeType::Concave && meshCentreOfMass( gdp, m, centre ) )
		return;
	if ( hullPerConnected && b3dop::isHullGeometryType( type ) )
	{
		PieceGroup sets;
		collectConnectedPieces( gdp, gdp->getPrimitiveRange(), sets );
		double total = 0.0, sum[3] = { 0, 0, 0 };
		for ( const NamedPiece& np : sets.pieces )
		{
			std::vector<double> pts;
			for ( size_t k = 0; 3 * k + 2 < np.xyz.size(); ++k )
			{
				double p[3], o[3];
				np.point( k, p );
				b3dop::xformPoint( m, p, o );
				pts.insert( pts.end(), o, o + 3 );
			}
			double c[3], volume = 0.0;
			if ( pointsHullCentroid( pts, c, &volume ) && volume > 0.0 )
			{
				total += volume;
				for ( size_t k = 0; k < 3; ++k )
					sum[k] += volume * c[k];
			}
		}
		if ( total > 0.0 )
		{
			for ( size_t k = 0; k < 3; ++k )
				centre[k] = sum[k] / total;
			return;
		}
	}
	if ( !pointsHullCentroid( objectPoints( gdp, m ), centre, nullptr ) )
		boundsCentre( gdp, m, centre );
}

// The body's pose and pivot: Position data, else (no write-back yet) the object
// where its geometry is, about the centre of its bounding box (an existing body
// keeps its pivot). `pivotKey` is set when the pivot was computed from the
// geometry (see below), so the next sync can reuse it.
void wholeObjectPose( const SIM_Object& obj, const GU_Detail* gdp, const double m[16], b3dop::ShapeType shape,
					  bool hullPerConnected, const Box3DBodyMirror* entry, double pivot[3], Box3DBodyPose& cur,
					  uint64_t& pivotKey )
{
	pivotKey = 0;
	// RBD State with Compute Center of Mass on: Houdini's solvers fill its pivot
	// `p` in themselves and it is (0, 0, 0) until then, so the pivot is the
	// geometry's centre of mass instead (objectCentreOfMass). It only changes with
	// the geometry and the shape settings, so the last one is reused until then.
	fpreal64 computeCom = 0.0;
	const SIM_Data* state = obj.getConstNamedSubData( SIM_POSITION_DATANAME );
	if ( state && box3dDataOption( *state, "computecom", computeCom ) && computeCom != 0.0 )
	{
		uint64_t key = geometryIdentity( gdp );
		for ( int i = 0; i < 16; ++i )
			key = b3dop::mixDouble( key, m[i] );
		key = b3dop::mixHash( key, static_cast<uint64_t>( shape ) * 2 + ( hullPerConnected ? 1 : 0 ) );
		pivotKey = key ? key : 1;
		double centre[3];
		if ( entry && entry->wholeCache.pivotKey == pivotKey )
			std::copy( entry->pivot, entry->pivot + 3, centre );
		else
			objectCentreOfMass( gdp, m, shape, hullPerConnected, centre );
		if ( readWholePose( obj, pivot, cur, centre ) )
			return;
	}
	else if ( readWholePose( obj, pivot, cur ) )
		return;
	if ( entry )
		std::copy( entry->pivot, entry->pivot + 3, pivot );
	else
		boundsCentre( gdp, m, pivot );
	cur = Box3DBodyPose();
	std::copy( pivot, pivot + 3, cur.pos );
}

// What one whole-object sync works from, for the create and update paths.
struct WholeObjectScan
{
	b3dop::Box3DWorld& world;
	const GU_Detail* gdp;
	const double* m; // geometry -> object space
	const double* pivot;
	const b3dop::WholeObjectSetup& setup;
	const b3dop::BodyProps& p;
	uint64_t sig; // wholeObjectShapeSig
	const Box3DBodyPose& cur;
	float stepDt; // a kinematic body reaches its new pose in this time
	// The Position data is the one the mirror agrees with (read by the last scan
	// or written since): nothing else edited it.
	bool poseOurs;
	SyncCounts& c;
	Diagnostics& diagnostics;

	const b3dop::BodySettings& node() const
	{
		return setup.node;
	}
};

// A new body for the object. Null (and counted) if it could not be made.
Box3DBodyMirror* createWholeObjectBody( Box3DSharedState& st, uint64_t key, const WholeObjectScan& s )
{
	const b3dop::BodySettings& node = s.node();
	BuiltShapes shapes = wholeObjectShapes( s.world, s.gdp, s.m, s.pivot, s.setup );
	const Box3DMirrorMap::Ref res = st.mirror.tryEmplace( key );
	Box3DBodyMirror* entry = res.entry;
	entry->props = s.p;
	entry->shapes.volume = shapes.totalVolume;
	entry->shapes.sig = s.sig;
	entry->shapes.missing = shapes.pieces.empty();
	entry->shapes.form = shapes.form;
	entry->kind = Box3DBodyKind::WholeObject;
	std::copy( s.pivot, s.pivot + 3, entry->pivot );

	const b3dop::BodySettings::Type type = entry->shapes.missing ? b3dop::BodySettings::Type::Static : node.type;
	b3dop::BodySettings b = node;
	b.type = type;
	b.props = s.p;
	b.props.density = boxDensity( s.p, shapes.totalVolume );
	b.startAwake = node.startAwake;
	entry->awake = b.startAwake;
	const b3dop::BodyHandle h =
		createBodyWithShapes( s.world, b, s.cur, shapes, entry->shapes.missing, s.p, true, *entry );
	if ( !h )
	{
		st.mirror.erase( res.index );
		s.diagnostics.add( Warning::ObjectNoBody );
		return nullptr;
	}
	if ( shapes.note )
		s.diagnostics.addNamed( Warning::ObjectFallback, shapes.note );
	entry->setPose( s.cur );
	entry->handle = h;
	entry->type = type;
	++s.c.added;
	return entry;
}

// The existing body follows what changed: shapes, settings, type, then Position
// data edited by another node.
void updateWholeObjectBody( Box3DBodyMirror& entry, const WholeObjectScan& s )
{
	b3dop::Box3DWorld& world = s.world;
	const b3dop::BodySettings& node = s.node();
	const b3dop::BodyProps& p = s.p;

	// Position data edited by another node (keyframes, a Position DOP set to Set
	// Always), or a new pivot (the body origin moves with it): compared below.
	// Data that is still the one the mirror agrees with is not looked at.
	const bool checkPose = !s.poseOurs || !std::equal( s.pivot, s.pivot + 3, entry.pivot );
	const bool wasMissing = entry.shapes.missing;

	// Geometry, transform, pivot or shape settings changed: new shapes on the
	// same body.
	bool rebuilt = false;
	if ( entry.shapes.sig != s.sig || ( entry.shapes.bakedCompound() && compoundSurfaceChanged( p, entry.props ) ) )
	{
		// A mesh needs a static body: retype first when it becomes static. Leaving
		// static, the shapes are rebuilt (as hulls) before the retype below.
		if ( node.type == b3dop::BodySettings::Type::Static && entry.type != b3dop::BodySettings::Type::Static )
		{
			world.setType( entry.handle, b3dop::BodySettings::Type::Static );
			entry.type = b3dop::BodySettings::Type::Static;
			++s.c.retyped;
		}
		BuiltShapes shapes = wholeObjectShapes( world, s.gdp, s.m, s.pivot, s.setup );
		world.destroyShapes( entry.handle );
		b3dop::BodySettings b = node;
		b.type = entry.type;
		b.props = p;
		b.props.density = boxDensity( p, shapes.totalVolume );
		entry.shapes.missing = !addAllShapes( world, entry.handle, b, shapes );
		applyBodyMass( world, entry.handle, p, shapes.totalVolume, nullptr,
					   false ); // even with none: clears Box3D's dirty mass
		entry.shapes.volume = shapes.totalVolume;
		entry.shapes.form = shapes.form;
		entry.shapes.sig = s.sig;
		std::copy( s.pivot, s.pivot + 3, entry.pivot );
		world.wake( entry.handle );
		if ( shapes.note )
			s.diagnostics.addNamed( Warning::ObjectFallback, shapes.note );
		rebuilt = true;
		++s.c.rebuilt;
	}
	if ( applyPropChanges( world, entry, p, rebuilt ) )
		++s.c.updated;

	const b3dop::BodySettings::Type wantType = entry.shapes.missing ? b3dop::BodySettings::Type::Static : node.type;
	if ( retypeBody( world, entry, wantType ) )
		++s.c.retyped;

	// An edited pose: a kinematic body drives to it in this step, pushing what it
	// touches, and its velocity is cleared once the edits stop; any other body
	// is teleported.
	const bool edited = checkPose && poseDiffers( s.cur, entry );
	if ( entry.type == b3dop::BodySettings::Type::Kinematic )
	{
		if ( edited )
		{
			world.setTargetTransform( entry.handle, s.cur.pos, s.cur.rot, s.stepDt );
			entry.setPose( s.cur );
			entry.driven = true;
			++s.c.edited;
		}
		else if ( entry.driven )
		{
			const float zero[3] = { 0.0f, 0.0f, 0.0f };
			world.setVelocity( entry.handle, zero, zero );
			entry.driven = false;
		}
	}
	else if ( edited )
	{
		world.setTransform( entry.handle, s.cur.pos, s.cur.rot );
		world.setVelocity( entry.handle, s.cur.lin, s.cur.ang );
		// Moving a body does not wake it (b3Body_SetTransform): a sleeping one
		// would stay where it was put.
		if ( entry.dynamic() )
			world.wake( entry.handle );
		entry.setPose( s.cur );
		++s.c.edited;
	}
	else if ( wasMissing && entry.dynamic() )
	{
		// It has shapes again: it carries on with the velocity its Position data kept.
		world.setVelocity( entry.handle, entry.lin, entry.ang );
	}
}

} // namespace

void geometryCentreOfMass( const GU_Detail* gdp, const double m[16], double centre[3] )
{
	objectCentreOfMass( gdp, m, b3dop::ShapeType::Convex, false, centre );
}

// Sync an object that is one body (isWholeObject): its geometry gives the
// shapes, its Position data (RBD State for an RBD Object) the pose, pivot and
// velocities, Box3D Data the settings (there are no point attributes). Without
// Box3D Data the RBD Object's own mass, friction, bounce and Bullet Data shape
// are used (readRbdObjectSettings). Without Position data the object stays
// where its geometry is, about the centre of its bounding box, until the
// write-back creates the data.
void syncWholeObject( Box3DSharedState& st, const SIM_Object& obj, const SIM_Geometry& geo, const GU_Detail* gdp,
					  SyncCounts& c )
{
	const int objectId = obj.getObjectId();
	const SIM_Box3DData* dataNode = SIM_DATA_GETCONST( obj, kBox3DDataName, SIM_Box3DData );

	// Geometry -> object space.
	UT_DMatrix4 own;
	geo.getTransform( own );
	double m[16];
	box3dToArray( own, m );

	// Nothing the last scan read has changed, and the Position data is the one
	// the mirror agrees with: the scan would change nothing, so the entry stays
	// current under liveStamp, as a skipped point object's do.
	Box3DObjectSync& prev = st.objectSync[objectId];
	const uint64_t marks = wholeObjectMarks( st, obj, geo, gdp, dataNode, m );
	const uint64_t positionMark = dataMark( obj.getConstNamedSubData( SIM_POSITION_DATANAME ) );
	const bool poseOurs = prev.wholeObject && positionMark == prev.positionMark;
	if ( poseOurs && prev.canSkip && marks == prev.wholeMarks && ( !st.wantNames || prev.namesKnown ) )
	{
		prev.visited = st.syncStamp;
		++c.skipped;
		st.stampedCount += prev.entryCount;
		return;
	}

	// Box3D Data wins whenever it is attached; otherwise the RBD Object's own
	// settings.
	b3dop::WholeObjectSetup setup;
	if ( dataNode )
		setup.node = dataNode->toBodySettings();
	else
		setup = b3dop::rbdObjectSetup( readRbdObjectSettings( obj, geo ) );

	Box3DObjectSync& os = beginWholeObjectSync( st, objectId, dataNode && dataNode->getAddImpact() );
	for ( double d : m )
		if ( !std::isfinite( d ) )
		{
			st.diagnostics.add( Warning::ObjectNoBody );
			return;
		}

	const uint64_t key = b3dop::makeBodyKey( objectId, kWholeObjectId );
	Box3DBodyMirror* entry = st.mirror.find( key );

	double pivot[3] = { 0, 0, 0 };
	Box3DBodyPose cur;
	uint64_t pivotKey = 0;
	wholeObjectPose( obj, gdp, m, setup.node.defaultShape, setup.node.hullPerConnectedSet, entry, pivot, cur,
					 pivotKey );

	PointAttrs none( gdp ); // build attributes left unbound: Box3D Data values only
	b3dop::BodyProps p = readDynamicProps( setup.node, none, static_cast<GA_Offset>( 0 ) );
	// The pivot is the centre of mass (wholeObjectPose handles RBD State's own).
	p.computeCom = false;
	// The solver's Bounding Box Inertia; RBD State's own Use Bounding Box
	// inertia, set below, wins.
	p.shapeBoundsInertia = st.options.shapeBoundsInertia;
	// The bounding box only changes with the geometry or its transform.
	uint64_t boundsKey = 0;
	if ( setup.boundsInertia )
	{
		p.boundsInertia = true;
		boundsKey = geometryIdentity( gdp );
		for ( const double d : m )
			boundsKey = b3dop::mixDouble( boundsKey, d );
		boundsKey = boundsKey ? boundsKey : 1;
		if ( entry && entry->wholeCache.boundsKey == boundsKey )
			b3dop::copy3( p.boundsExtents, entry->wholeCache.boundsExtents );
		else
			objectBoundsExtents( gdp, m, p.boundsExtents );
	}
	const WholeObjectScan scan{
		st.world,		   gdp,		 m, pivot,		   setup, p, wholeObjectShapeSig( gdp, m, pivot, setup ), cur,
		st.options.stepDt, poseOurs, c, st.diagnostics };

	if ( entry )
		updateWholeObjectBody( *entry, scan );
	else
	{
		entry = createWholeObjectBody( st, key, scan );
		if ( !entry )
			return;
	}

	entry->wholeCache.pivotKey = pivotKey;
	entry->wholeCache.boundsKey = boundsKey;
	if ( boundsKey )
		b3dop::copy3( entry->wholeCache.boundsExtents, p.boundsExtents );
	entry->pointOff = -1;
	entry->pointId = kWholeObjectId;
	entry->pointIndex = -1;
	entry->objectId = objectId;
	entry->stamp = st.syncStamp;
	entry->sync = &os;
	entry->packed = false;
	++st.stampedCount;
	os.entryCount = 1;
	os.bodies.push_back( entry );
	os.wholeMarks = marks;
	os.positionMark = positionMark;
	// A driven kinematic body has its velocity cleared by the next scan.
	os.canSkip = !entry->driven;
}

// After the step: the whole object's writable Position data, which
// its geometry follows (positionpath ../Position). Missing data is created as a
// SIM_Motion; Position data that is not a SIM_PositionSimple is left alone
// (null). Taking the data may copy it and register the copy with the engine.
SIM_PositionSimple* wholeObjectPosition( SIM_Object& obj )
{
	SIM_PositionSimple* ps = SIM_DATA_GET( obj, SIM_POSITION_DATANAME, SIM_PositionSimple );
	if ( !ps )
	{
		if ( obj.getConstNamedSubData( SIM_POSITION_DATANAME ) )
			return nullptr;
		ps = SIM_DATA_CREATE( obj, SIM_POSITION_DATANAME, SIM_Motion, 0 );
	}
	return ps;
}

// After wholeObjectPosition: the pivot.
void setWholeObjectPivot( SIM_PositionSimple* ps, const Box3DBodyMirror& e )
{
	ps->setPivot( UT_Vector3D( e.pivot[0], e.pivot[1], e.pivot[2] ) );
}

// After setWholeObjectPivot: the pose and velocities into the data. The mirror
// takes them as the next scan reads them back (float storage, the pivot the
// mirror keeps), and the data's marker: the next sync knows the data as its own
// by that.
void setWholeObjectPose( SIM_PositionSimple* ps, Box3DBodyMirror& e, const double pos[3], const float rot[4],
						 const float lin[3], const float ang[3] )
{
	ps->setOrientation( UT_QuaternionF( rot[0], rot[1], rot[2], rot[3] ) );
	// SIM_PositionSimple rotates about the pivot and then translates, so the
	// translation is the pivot's displacement. Checked against Houdini's own
	// transform: if the pivot does not land on the body, `position` must be the
	// pivot's world position instead.
	ps->setPosition( UT_Vector3D( pos[0] - e.pivot[0], pos[1] - e.pivot[1], pos[2] - e.pivot[2] ) );
	{
		UT_DMatrix4 xf;
		ps->getTransform( xf );
		double m[16], wp[3];
		box3dToArray( xf, m );
		b3dop::xformPoint( m, e.pivot, wp );
		bool lands = true;
		for ( int i = 0; i < 3; ++i )
			lands = lands && std::fabs( wp[i] - pos[i] ) <= 1e-4 * std::max( 1.0, std::fabs( pos[i] ) );
		if ( !lands )
			ps->setPosition( UT_Vector3D( pos[0], pos[1], pos[2] ) );
	}
	SIM_Motion* mo = SIM_DATA_CAST( ps, SIM_Motion );
	if ( mo )
	{
		mo->setVelocity( UT_Vector3( lin[0], lin[1], lin[2] ) );
		mo->setAngularVelocity( UT_Vector3( ang[0], ang[1], ang[2] ) ); // radians per second
	}

	// What the next scan reads back, so our write is not seen as an edit when
	// another node touches the data without moving it.
	double pv[3];
	Box3DBodyPose back;
	if ( readPositionPose( ps, pv, back, e.pivot ) )
		e.setPose( back );
	if ( e.sync )
		e.sync->positionMark = dataMark( ps );
}

} // namespace box3dsolver
