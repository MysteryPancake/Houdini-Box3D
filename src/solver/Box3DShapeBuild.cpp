// Box3DShapeBuild.cpp
//
// Collision source geometry (packed primitives' pieces, cached per source) and
// the Box3D shapes built from it, for points and for whole objects.
#include "solver/Box3DShapeBuild.h"

#include "core/Box3DQuadrics.h"
#include "solver/Box3DSolverInternal.h"

#include <GA/GA_ATITopology.h>
#include <GA/GA_PrimitiveTypes.h>
#include <GEO/GEO_PrimTube.h>
#include <GEO/GEO_Quadric.h>
#include <UT/UT_Matrix3.h>
#include <cmath>

namespace box3dsolver
{

// Packed 3x3 (row-vector, M = S * R) split into per-row scale and a unit
// quaternion with the HDK, so packed rotations follow Houdini's own quaternion
// convention. Shear is dropped. A mirror is split off as a flip of the third
// row (the hull points are mirrored to match, packedScale; the write-back puts
// the flip back, keepMirror). False (identity, scale 1) if degenerate.
bool splitPackedMatrix( const double m3[9], float q[4], double scale[3] )
{
	q[0] = q[1] = q[2] = 0.0f;
	q[3] = 1.0f;
	scale[0] = scale[1] = scale[2] = 1.0;
	UT_Matrix3D m( m3[0], m3[1], m3[2], m3[3], m3[4], m3[5], m3[6], m3[7], m3[8] );
	const double det = m.determinant();
	if ( !std::isfinite( det ) || std::fabs( det ) < 1e-30 )
		return false;
	if ( det < 0.0 ) // mirrored: flip the third row
		for ( unsigned c = 0; c < 3; ++c )
			m( 2, c ) = -m( 2, c );
	UT_Vector3D s;
	m.extractScales( s ); // m is left a pure rotation
	UT_QuaternionD rq;
	rq.updateFromRotationMatrix( m );
	rq.normalize();
	q[0] = static_cast<float>( rq.x() );
	q[1] = static_cast<float>( rq.y() );
	q[2] = static_cast<float>( rq.z() );
	q[3] = static_cast<float>( rq.w() );
	scale[0] = std::fabs( s.x() );
	scale[1] = std::fabs( s.y() );
	scale[2] = std::fabs( s.z() );
	return true;
}

// A per-row scale (splitPackedMatrix's, kept from the sync) with q's rotation:
// a packed primitive's new local 3x3.
void composePackedMatrix( const float q[4], const double sc[3], double out[9] )
{
	UT_DMatrix3 r;
	UT_QuaternionD( q[0], q[1], q[2], q[3] ).getRotationMatrix( r );
	for ( unsigned row = 0; row < 3; ++row )
		for ( unsigned col = 0; col < 3; ++col )
			out[row * 3 + col] = sc[row] * r( row, col );
}

// The rotation of a packed point's `restxform` (row-vector 4x4 as stored), the
// way splitPackedMatrix splits a packed 3x3. False while it is unset (all zero:
// the value of a point added after the attribute) or degenerate.
bool restRotation( const UT_Matrix4F& m, float q[4] )
{
	bool any = false;
	for ( unsigned r = 0; r < 4 && !any; ++r )
		for ( unsigned c = 0; c < 4 && !any; ++c )
			any = m( r, c ) != 0.0f;
	if ( !any )
		return false;
	double m3[9];
	for ( unsigned r = 0; r < 3; ++r )
		for ( unsigned c = 0; c < 3; ++c )
			m3[r * 3 + c] = static_cast<double>( m( r, c ) );
	double scale[3];
	return splitPackedMatrix( m3, q, scale );
}

// The primitive's full transform, row-major.
void fetchFull4( const GU_PrimPacked& p, double out[16] )
{
	UT_Matrix4D m;
	p.getFullTransform4( m );
	box3dToArray( m, out );
}

// Writes the packed primitive's local 3x3.
void setLocal3( GU_PrimPacked& p, const double m[9] )
{
	UT_Matrix3D mat;
	for ( unsigned r = 0; r < 3; ++r )
		for ( unsigned c = 0; c < 3; ++c )
			mat( r, c ) = m[r * 3 + c];
	p.setLocalTransform( mat );
	// It caches bounds derived from the transform.
	p.transformDirty();
}

// The point's packed primitive, if any (prim == nullptr otherwise), without the
// pivot.
PackedInfo getPackedInfo( const GU_Detail* gdp, GA_Offset ptoff )
{
	PackedInfo pk;
	const GA_Offset vtx = gdp->pointVertex( ptoff );
	if ( !GAisValid( vtx ) )
		return pk;
	const GA_Offset po = gdp->vertexPrimitive( vtx );
	if ( !GAisValid( po ) )
		return pk;
	const GA_Primitive* prim = gdp->getPrimitive( po );
	if ( !prim || !GU_PrimPacked::isPackedPrimitive( *prim ) )
		return pk;

	pk.prim = static_cast<const GU_PrimPacked*>( prim );
	pk.primOff = po;
	box3dPos( gdp, ptoff, pk.P );
	fetchFull4( *pk.prim, pk.m4 );
	b3dop::upper3x3( pk.m4, pk.m3 );
	splitPackedMatrix( pk.m3, pk.rot, pk.scale );
	return pk;
}

// Fills pk.pivot (only needed to build shapes).
void readPackedPivot( PackedInfo& pk )
{
	if ( !pk.prim )
		return;
	UT_Vector3 pv( 0, 0, 0 );
	pk.prim->getPivot( pv );
	pk.pivot[0] = pv.x();
	pk.pivot[1] = pv.y();
	pk.pivot[2] = pv.z();
}

// ---------------------------------------------------------------------------
// Collision source geometry
// ---------------------------------------------------------------------------

namespace
{

// A Tube's taper: its ring at y = 0.5 (local) has this radius, the one at
// -0.5 has 1. 1 when it is not a GEO_PrimTube or the taper is not usable.
double tubeTaper( const GA_Primitive& prim )
{
	const GEO_PrimTube* tube = dynamic_cast<const GEO_PrimTube*>( &prim );
	const double taper = tube ? static_cast<double>( tube->getTaper() ) : 1.0;
	return std::isfinite( taper ) && taper >= 0.0 ? taper : 1.0;
}

// A Sphere, Tube, Circle or Metaball primitive has one point and a transform,
// so its points alone make no shape: its surface is sampled too
// (Box3DQuadrics.h). Their transform is GEO_Quadric::getTransform (no
// translation: the position is the point).
void appendQuadricSamples( const GU_Detail* gdp, const GA_Primitive& prim, NamedPiece& np )
{
	if ( prim.getTypeId() == GA_PRIMPOLY || prim.getVertexCount() < 1 )
		return;
	const b3dop::QuadricKind kind = b3dop::quadricKindFromName( prim.getTypeName() );
	if ( kind == b3dop::QuadricKind::None )
		return;
	const GEO_Quadric* quadric = dynamic_cast<const GEO_Quadric*>( &prim );
	if ( !quadric )
		return;
	const UT_Matrix3& m = quadric->getTransform();
	// UT_Matrix3 multiplies row vectors (p' = p * m): the math matrix is its
	// transpose.
	double a[9];
	for ( unsigned r = 0; r < 3; ++r )
		for ( unsigned c = 0; c < 3; ++c )
			a[c * 3 + r] = m( r, c );
	double centre[3];
	box3dPos( gdp, prim.getPointOffset( 0 ), centre );
	const double rel[3] = { centre[0] - np.origin[0], centre[1] - np.origin[1], centre[2] - np.origin[2] };
	// Sampled about the primitive's own point in double, so a primitive far from
	// the origin keeps its shape.
	b3dop::appendQuadricPoints( kind, a, rel, np.samples, kind == b3dop::QuadricKind::Tube ? tubeTaper( prim ) : 1.0 );
	double radius = 0;
	if ( ( kind == b3dop::QuadricKind::Sphere || kind == b3dop::QuadricKind::Metaball ) &&
		 b3dop::quadricSphereRadius( a, radius ) )
	{
		if ( kind == b3dop::QuadricKind::Metaball )
			radius *= b3dop::kMetaballRadiusScale;
		np.sphereValid = true;
		np.sphereRadius = radius;
		std::copy( centre, centre + 3, np.sphereCentre );
	}
}

const GU_PackedFragment* asFragment( const GU_PrimPacked& prim );
void appendPrimPoints( const GU_Detail* gdp, const GA_Primitive& prim, NamedPiece& np, int depth = 0 );

// A packed primitive inside a source: its own points (recursively, for packed
// primitives nested deeper) carried into the source's space, (p - pivot) * M +
// P with M its full transform's 3x3 and P its point's position. Appended to
// np.samples; the primitive's own point is not a collision point.
void appendNestedPacked( const GU_Detail* gdp, const GU_PrimPacked& packed, NamedPiece& np, int depth )
{
	constexpr int kMaxDepth = 8; // a cycle cannot be built, but stay bounded
	if ( depth >= kMaxDepth || packed.getVertexCount() < 1 )
		return;
	const GU_PackedFragment* frag = asFragment( packed );
	GU_ConstDetailHandle handle = frag ? frag->detailPtr() : packed.getPackedDetail();
	GU_DetailHandleAutoReadLock lock( handle );
	const GU_Detail* inner = lock.getGdp();
	if ( !inner )
		return;

	// The inner points in the packed primitive's own space.
	NamedPiece in;
	bool anyPrim = false;
	const GA_Range prims = frag ? frag->getPrimitiveRange() : inner->getPrimitiveRange();
	for ( GA_Iterator it( prims ); !it.atEnd(); ++it )
		if ( const GA_Primitive* prim = inner->getPrimitive( *it ) )
		{
			anyPrim = true;
			appendPrimPoints( inner, *prim, in, depth + 1 );
		}
	if ( !anyPrim )
		for ( GA_Iterator it( inner->getPointRange() ); !it.atEnd(); ++it )
			in.points.push_back( *it );
	std::sort( in.points.begin(), in.points.end() );
	in.points.erase( std::unique( in.points.begin(), in.points.end() ), in.points.end() );
	// The inner points as doubles in the inner detail's space (its samples are
	// relative to in.origin).
	std::vector<double> pts;
	pts.reserve( 3 * in.points.size() + in.samples.size() );
	for ( const GA_Offset pt : in.points )
	{
		const UT_Vector3D p = inner->getPos3D( pt );
		pts.insert( pts.end(), { p.x(), p.y(), p.z() } );
	}
	for ( size_t i = 0; i < in.samples.size(); ++i )
		pts.push_back( static_cast<double>( in.samples[i] ) + in.origin[i % 3] );

	double m4[16], m3[9];
	fetchFull4( packed, m4 );
	b3dop::upper3x3( m4, m3 );
	UT_Vector3 pv( 0, 0, 0 );
	packed.getPivot( pv );
	double P[3];
	box3dPos( gdp, packed.getPointOffset( 0 ), P );
	const double pivot[3] = { pv.x(), pv.y(), pv.z() };
	// Where the pivot lands, relative to the piece's origin.
	const double at[3] = { P[0] - np.origin[0], P[1] - np.origin[1], P[2] - np.origin[2] };
	for ( size_t i = 0; i + 2 < pts.size(); i += 3 )
	{
		double d[3];
		for ( int k = 0; k < 3; ++k )
			d[k] = pts[i + static_cast<size_t>( k )] - pivot[k];
		for ( int j = 0; j < 3; ++j )
			np.samples.push_back( static_cast<float>( d[0] * m3[j] + d[1] * m3[3 + j] + d[2] * m3[6 + j] + at[j] ) );
	}
}

void appendPrimPoints( const GU_Detail* gdp, const GA_Primitive& prim, NamedPiece& np, int depth )
{
	if ( prim.getVertexCount() > 0 )
		np.setOrigin( gdp, prim.getPointOffset( 0 ) );
	++np.primCount;
	if ( GU_PrimPacked::isPackedPrimitive( prim ) )
	{
		appendNestedPacked( gdp, static_cast<const GU_PrimPacked&>( prim ), np, depth );
		return;
	}
	const GA_Size nv = prim.getVertexCount();
	for ( GA_Size i = 0; i < nv; ++i )
		np.points.push_back( prim.getPointOffset( i ) );
	appendQuadricSamples( gdp, prim, np );
}

// The piece attributes of a source detail (kPieceSourceAttribs), read from
// each piece's first primitive. The density scale may be a float or an int
// attribute.
struct PieceAttrs
{
	GA_ROHandleS shape;
	const GA_Attribute* density = nullptr;
	const GA_AIFTuple* densityTuple = nullptr;
	GA_ROHandleF friction, bounce, rolling;
	GA_ROHandleV3 tangent;
	GA_ROHandleID category, mask; // read as 64-bit, as the body's
	GA_ROHandleI group;
	bool any = false;

	explicit PieceAttrs( const GU_Detail* gdp )
		: shape( gdp, GA_ATTRIB_PRIMITIVE, kPieceShapeAttrib )
		, friction( gdp, GA_ATTRIB_PRIMITIVE, kPieceFrictionAttrib )
		, bounce( gdp, GA_ATTRIB_PRIMITIVE, kPieceBounceAttrib )
		, rolling( gdp, GA_ATTRIB_PRIMITIVE, kPieceRollingAttrib )
		, tangent( gdp, GA_ATTRIB_PRIMITIVE, kPieceTangentAttrib )
		, category( gdp, GA_ATTRIB_PRIMITIVE, kPieceCategoryAttrib )
		, mask( gdp, GA_ATTRIB_PRIMITIVE, kPieceMaskAttrib )
		, group( gdp, GA_ATTRIB_PRIMITIVE, kPieceGroupAttrib )
	{
		density = gdp->findPrimitiveAttribute( kPieceDensityScaleAttrib );
		densityTuple = density ? density->getAIFTuple() : nullptr;
		any = shape.isValid() || densityTuple || friction.isValid() || bounce.isValid() || rolling.isValid() ||
			  tangent.isValid() || category.isValid() || mask.isValid() || group.isValid();
	}

	// The piece's settings from `prim`, if it has none yet. A shape other than
	// box, sphere, capsule or cylinder is a hull, and any but an empty one or
	// convexhull also marks the piece (unknownShape) for a warning; a density
	// scale that is negative or not finite is 1. The surface and filter are
	// cleaned by Box3DWorld (b3dop::ShapeOverrides).
	void read( GA_Offset prim, NamedPiece& np ) const
	{
		if ( np.ownSettings || !any )
			return;
		np.ownSettings = true;
		PieceSettings& ps = np.settings;
		if ( shape.isValid() )
			if ( const char* name = shape.get( prim ) )
			{
				b3dop::ShapeType t = b3dop::ShapeType::Convex;
				const bool known = b3dop::parseShapeType( name, t );
				if ( known && ( t == b3dop::ShapeType::Box || t == b3dop::ShapeType::Sphere ||
								t == b3dop::ShapeType::Capsule || t == b3dop::ShapeType::Cylinder ) )
					ps.shape = t;
				else if ( *name && !( known && t == b3dop::ShapeType::Convex ) )
					np.unknownShape = true;
			}
		fpreal64 d = 1.0;
		if ( densityTuple && densityTuple->get( density, prim, d ) )
			ps.own.densityScale = std::isfinite( d ) && d >= 0.0 ? static_cast<float>( d ) : 1.0f;
		b3dop::ShapeOverrides& o = ps.own;
		if ( friction.isValid() )
		{
			o.friction = friction.get( prim );
			o.set |= b3dop::ShapeOverrides::Friction;
		}
		if ( bounce.isValid() )
		{
			o.restitution = bounce.get( prim );
			o.set |= b3dop::ShapeOverrides::Restitution;
		}
		if ( rolling.isValid() )
		{
			o.rollingResistance = rolling.get( prim );
			o.set |= b3dop::ShapeOverrides::RollingResistance;
		}
		if ( tangent.isValid() )
		{
			const UT_Vector3 t = tangent.get( prim );
			for ( unsigned i = 0; i < 3; ++i )
				o.tangentVelocity[i] = t( i );
			o.set |= b3dop::ShapeOverrides::TangentVelocity;
		}
		if ( category.isValid() )
		{
			o.filter.category = static_cast<uint64_t>( category.get( prim ) );
			o.set |= b3dop::ShapeOverrides::Category;
		}
		if ( mask.isValid() )
		{
			o.filter.mask = static_cast<uint64_t>( mask.get( prim ) );
			o.set |= b3dop::ShapeOverrides::Mask;
		}
		if ( group.isValid() )
		{
			o.filter.group = group.get( prim );
			o.set |= b3dop::ShapeOverrides::Group;
		}
	}
};

// Each piece's points once (in offset order) into xyz, then the hashes of each
// piece and of all of them together (once per shared source).
void finishPieces( const GU_Detail* gdp, PieceGroup& g )
{
	g.hash = 0;
	for ( NamedPiece& np : g.pieces )
	{
		std::sort( np.points.begin(), np.points.end() );
		np.points.erase( std::unique( np.points.begin(), np.points.end() ), np.points.end() );
		np.xyz.clear();
		np.xyz.reserve( np.points.size() * 3 );
		for ( const GA_Offset pt : np.points )
		{
			const UT_Vector3D p = gdp->getPos3D( pt );
			for ( int k = 0; k < 3; ++k )
				np.xyz.push_back( static_cast<float>( p[k] - np.origin[k] ) );
		}
		if ( np.primCount != 1 ) // only a piece that is one sphere is a sphere
			np.sphereValid = false;
		np.xyz.insert( np.xyz.end(), np.samples.begin(), np.samples.end() );
		np.samples = std::vector<float>();
		np.points = std::vector<GA_Offset>();
		np.hash = b3dop::hashFloats( np.xyz.data(), np.xyz.size() );
		for ( const double o : np.origin )
			np.hash = b3dop::mixDouble( np.hash, o );
		g.hash = b3dop::mixHash( g.hash, np.hash );
	}
}

// The fragment implementation of a packed primitive, or null if it is not one.
const GU_PackedFragment* asFragment( const GU_PrimPacked& prim )
{
	return dynamic_cast<const GU_PackedFragment*>( prim.sharedImplementation() );
}

} // namespace

// Pieces by the primitive `name` attribute (unnamed prims share one; no prims:
// one piece).
void collectPieces( const GU_Detail* gdp, PieceGroup& out )
{
	const GA_ROHandleS nameH( gdp, GA_ATTRIB_PRIMITIVE, "name" );
	const PieceAttrs attrs( gdp );
	bool anyPrim = false;
	for ( GA_Iterator it( gdp->getPrimitiveRange() ); !it.atEnd(); ++it )
	{
		const GA_Primitive* prim = gdp->getPrimitive( *it );
		if ( !prim )
			continue;
		anyPrim = true;
		std::string name;
		if ( nameH.isValid() )
			if ( const char* n = nameH.get( *it ) )
				name = n;
		NamedPiece& np = out.piece( name );
		attrs.read( *it, np );
		appendPrimPoints( gdp, *prim, np );
	}
	if ( !anyPrim )
	{
		NamedPiece& np = out.piece( std::string() );
		for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it )
		{
			np.setOrigin( gdp, *it );
			np.points.push_back( *it );
		}
	}
	finishPieces( gdp, out );
}

// One piece per set of connected primitives (b3dop::connectedSets).
void collectConnectedPieces( const GU_Detail* gdp, const GA_Range& prims, PieceGroup& out )
{
	std::vector<std::vector<GA_Offset>> primPoints;
	std::vector<const GA_Primitive*> primList;
	std::vector<GA_Offset> primOffsets;
	for ( GA_Iterator it( prims ); !it.atEnd(); ++it )
	{
		const GA_Primitive* prim = gdp->getPrimitive( *it );
		if ( !prim )
			continue;
		primList.push_back( prim );
		primOffsets.push_back( *it );
		primPoints.emplace_back();
		const GA_Size nv = prim->getVertexCount();
		for ( GA_Size i = 0; i < nv; ++i )
			primPoints.back().push_back( prim->getPointOffset( i ) );
	}

	const std::vector<int> setOf = b3dop::connectedSets( primPoints );
	const PieceAttrs attrs( gdp );
	for ( size_t i = 0; i < primPoints.size(); ++i )
	{
		NamedPiece& np = out.piece( std::to_string( setOf[i] ) );
		attrs.read( primOffsets[i], np );
		if ( !primPoints[i].empty() )
			np.setOrigin( gdp, primPoints[i][0] );
		// Quadrics and nested packed primitives add their surface points (the
		// same as appendPrimPoints); their own point is a collision point only for
		// a quadric.
		if ( GU_PrimPacked::isPackedPrimitive( *primList[i] ) )
		{
			++np.primCount;
			appendNestedPacked( gdp, static_cast<const GU_PrimPacked&>( *primList[i] ), np, 0 );
			continue;
		}
		np.points.insert( np.points.end(), primPoints[i].begin(), primPoints[i].end() );
		++np.primCount;
		appendQuadricSamples( gdp, *primList[i], np );
	}
	finishPieces( gdp, out );
}

namespace
{

// A packed fragment shares the whole source detail but stands for the
// primitives in its range: those points, as one piece.
void collectFragmentPiece( const GU_Detail* gdp, const GA_Range& range, const std::string& name, PieceGroup& out )
{
	NamedPiece& np = out.piece( name );
	const PieceAttrs attrs( gdp );
	for ( GA_Iterator it( range ); !it.atEnd(); ++it )
		if ( const GA_Primitive* prim = gdp->getPrimitive( *it ) )
		{
			attrs.read( *it, np );
			appendPrimPoints( gdp, *prim, np );
		}
	finishPieces( gdp, out );
}

} // namespace

// What a source's pieces hash to, so a packed hull can be looked up without
// reading the source geometry. Non-empty pieces only, in piece order.
struct SourceSummary
{
	uint64_t groupHash = 0;
	std::vector<uint64_t> pieceHashes;
	// Each piece's own settings beside its hash: a fitted piece is found by
	// pieceFitKey.
	std::vector<PieceSettings> pieceSettings;
	bool unknownShape = false;	// a piece's bullet_georep named no shape (its warning)
	bool anyOwnSurface = false; // a piece has its own surface or filter (unused when merged)
};

namespace
{

// Source summaries by the source detail's identity (unique id, P and primitive
// list data ids, counts, fragment, connected sets or not). Process-wide, so a
// rebuilt world skips reading sources whose hulls are still cached. Relies on
// whoever edits a source bumping its data ids, as Houdini's own caches do.
class SourceSummaryCache
{
public:
	static SourceSummaryCache& instance()
	{
		static SourceSummaryCache c;
		return c;
	}
	// Null when none was recorded. The summary is shared, not copied, and looked
	// up under a shared lock: every point of a fresh world asks.
	std::shared_ptr<const SourceSummary> find( uint64_t key )
	{
		// The thread's last hit first. A key is made of the source's identity, so
		// its summary never changes, and the lock below is a cache line every
		// thread of a parallel scan would fight over for every point.
		thread_local uint64_t memoKey = 0;
		thread_local std::shared_ptr<const SourceSummary> memo;
		if ( memo && memoKey == key )
			return memo;
		std::shared_lock<std::shared_mutex> lock( myMutex );
		const auto it = myMap.find( key );
		if ( it == myMap.end() )
			return nullptr;
		memoKey = key;
		memo = it->second;
		return memo;
	}
	void insert( uint64_t key, const PieceGroup& g )
	{
		auto sum = std::make_shared<SourceSummary>();
		sum->groupHash = g.hash;
		for ( const NamedPiece& np : g.pieces )
			if ( !np.xyz.empty() )
			{
				sum->pieceHashes.push_back( np.hash );
				sum->pieceSettings.push_back( np.settings );
				sum->unknownShape = sum->unknownShape || np.unknownShape;
				sum->anyOwnSurface = sum->anyOwnSurface || np.settings.own.set != 0;
			}
		std::unique_lock<std::shared_mutex> lock( myMutex );
		if ( myMap.size() >= kMaxEntries )
		{
			// Half goes (in the map's order), so a scene past the cap keeps most of
			// what it just used instead of losing all of it.
			for ( auto it = myMap.begin(); it != myMap.end() && myMap.size() > kMaxEntries / 2; )
				it = myMap.erase( it );
		}
		myMap[key] = std::move( sum );
	}

private:
	static constexpr size_t kMaxEntries = 262144;
	std::shared_mutex myMutex;
	std::unordered_map<uint64_t, std::shared_ptr<const SourceSummary>> myMap;
};

// The identity SourceSummaryCache is keyed by: the geometry's, and the
// primitive attributes the pieces are made from (kPieceSourceAttribs).
uint64_t sourceIdentity( const GU_Detail* gdp, GA_Offset fragmentFirst, bool connected )
{
	uint64_t h = geometryIdentity( gdp );
	for ( const char* attrib : kPieceSourceAttribs )
	{
		const GA_Attribute* a = gdp->findPrimitiveAttribute( attrib );
		h = b3dop::mixHash( h, a ? static_cast<uint64_t>( a->getDataId() ) : ~0ull );
	}
	h = b3dop::mixHash( h, static_cast<uint64_t>( static_cast<int64_t>( fragmentFirst ) ) );
	return b3dop::mixHash( h, connected ? 1 : 2 );
}

} // namespace

// The source's summary, if one was recorded for it (no geometry is read).
std::shared_ptr<const SourceSummary> ShapeSources::summary( const GU_PrimPacked& prim, bool connected )
{
	const GU_PackedFragment* frag = asFragment( prim );
	GU_DetailHandleAutoReadLock lock( sourceHandle( prim, frag ) );
	const GU_Detail* gdp = lock.getGdp();
	return gdp ? SourceSummaryCache::instance().find( sourceIdentity( gdp, fragmentFirst( frag ), connected ) )
			   : nullptr;
}

namespace
{

// Which points each primitive packed in `prim` joins, by their numbers from the lowest of them (a fragment's source
// holds other pieces too, whose points shift its own). The pieces' hashes have the positions only.
// The primitives are walked again only when the source's markers differ from `cache`'s.
uint64_t packedWiringHash( const GU_PrimPacked& prim, Box3DWiringHash& cache )
{
	const GU_PackedFragment* frag = asFragment( prim );
	GU_DetailHandleAutoReadLock lock( ShapeSources::sourceHandle( prim, frag ) );
	const GU_Detail* gdp = lock.getGdp();
	uint64_t h = b3dop::kHashSeed;
	if ( !gdp )
		return h;
	// Not P or the primitive list: a deforming source changes them every cook.
	uint64_t key = b3dop::mixHash( b3dop::kHashSeed, static_cast<uint64_t>( gdp->getUniqueId() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPoints() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPrimitives() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getTopology().getPointRef()->getDataId() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( static_cast<int64_t>( ShapeSources::fragmentFirst( frag ) ) ) );
	if ( key == cache.key )
		return cache.hash;
	const GA_Range prims = frag ? frag->getPrimitiveRange() : gdp->getPrimitiveRange();
	GA_Index lowest = static_cast<GA_Index>( gdp->getNumPoints() );
	for ( GA_Iterator it( prims ); !it.atEnd(); ++it )
		if ( const GA_Primitive* p = gdp->getPrimitive( *it ) )
			for ( GA_Size i = 0; i < p->getVertexCount(); ++i )
				lowest = std::min( lowest, gdp->pointIndex( p->getPointOffset( i ) ) );
	for ( GA_Iterator it( prims ); !it.atEnd(); ++it )
		if ( const GA_Primitive* p = gdp->getPrimitive( *it ) )
		{
			const GA_Size n = p->getVertexCount();
			h = b3dop::mixHash( h, static_cast<uint64_t>( n ) );
			for ( GA_Size i = 0; i < n; ++i )
				h = b3dop::mixHash( h, static_cast<uint64_t>( gdp->pointIndex( p->getPointOffset( i ) ) - lowest ) );
		}
	cache.key = key;
	cache.hash = h;
	return h;
}

} // namespace

uint64_t packedShapeSignature( const GU_PrimPacked& prim, ShapeSources& sources, Box3DWiringHash& wiring )
{
	uint64_t h = 0;
	if ( const std::shared_ptr<const SourceSummary> sum = ShapeSources::summary( prim, false ) )
		h = sum->groupHash;
	else if ( const PieceGroup* group = sources.innerPieces( prim, false ) )
		h = group->hash;
	h = b3dop::mixHash( h, packedWiringHash( prim, wiring ) );
	UT_Vector3 pivot( 0, 0, 0 );
	prim.getPivot( pivot );
	for ( int i = 0; i < 3; ++i )
		h = b3dop::mixHash( h, std::hash<float>()( pivot( i ) ) );
	return h;
}

// The primitive's pieces (by `name`, or connected sets), or null. Records the
// summary.
const PieceGroup* ShapeSources::innerPieces( const GU_PrimPacked& prim, bool connected )
{
	const GU_PackedFragment* frag = asFragment( prim );
	GU_ConstDetailHandle handle = sourceHandle( prim, frag );
	GU_DetailHandleAutoReadLock lock( handle );
	const GU_Detail* gdp = lock.getGdp();
	if ( !gdp )
		return nullptr;

	const GA_Offset firstOff = fragmentFirst( frag );
	InnerEntry* entry = nullptr;
	if ( frag )
	{
		entry = &fragments.get( std::make_pair( gdp, firstOff ) );
		std::call_once( entry->piecesOnce, [&] {
			entry->handle = handle;
			collectFragmentPiece( gdp, frag->getPrimitiveRange(), std::to_string( static_cast<int64_t>( firstOff ) ),
								  entry->pieces );
			SourceSummaryCache::instance().insert( sourceIdentity( gdp, firstOff, false ), entry->pieces );
		} );
	}
	else
	{
		entry = &inner.get( gdp );
		std::call_once( entry->piecesOnce, [&] {
			entry->handle = handle;
			collectPieces( gdp, entry->pieces );
			SourceSummaryCache::instance().insert( sourceIdentity( gdp, firstOff, false ), entry->pieces );
		} );
	}

	if ( !connected )
		return anyPieceNonEmpty( entry->pieces ) ? &entry->pieces : nullptr;

	std::call_once( entry->connectedOnce, [&] {
		if ( frag )
			collectConnectedPieces( gdp, frag->getPrimitiveRange(), entry->connected );
		else
		{
			collectConnectedPieces( gdp, gdp->getPrimitiveRange(), entry->connected );
			if ( entry->connected.pieces.empty() ) // points only, no primitives
				collectPieces( gdp, entry->connected );
		}
		SourceSummaryCache::instance().insert( sourceIdentity( gdp, firstOff, true ), entry->connected );
	} );
	return entry->connected.pieces.empty() ? nullptr : &entry->connected;
}

namespace
{

// Interns `o` in `table` (equal ones share an entry): its index, or -1 when
// the table already holds `cap` and `o` is not in it.
int internSetting( const b3dop::ShapeOverrides& o, std::vector<b3dop::ShapeOverrides>& table,
				   std::unordered_map<uint64_t, std::vector<int>>& index, size_t cap )
{
	std::vector<int>& same = index[b3dop::hashShapeOverrides( o )];
	for ( const int i : same )
		if ( table[static_cast<size_t>( i )] == o )
			return i;
	if ( table.size() >= cap )
		return -1;
	table.push_back( o );
	same.push_back( static_cast<int>( table.size() - 1 ) );
	return static_cast<int>( table.size() - 1 );
}

// Each triangle's piece settings as a material slot and a filter group
// (MeshPiece): its piece is its primitive's `name`, inside a fragment too (a
// mesh packed by another attribute keeps its pieces' names), and the piece's
// first primitive sets them (PieceAttrs).
void assignMeshSettings( const GU_Detail* gdp, const GA_Range& prims, const PieceAttrs& attrs,
						 const std::vector<GA_Offset>& triPrims, MeshPiece& mesh )
{
	using O = b3dop::ShapeOverrides;
	PieceGroup pieces;
	const GA_ROHandleS nameH( gdp, GA_ATTRIB_PRIMITIVE, "name" );
	std::unordered_map<GA_Offset, size_t> pieceOf; // primitive -> pieces.pieces index
	for ( GA_Iterator it( prims ); !it.atEnd(); ++it )
	{
		std::string name;
		if ( nameH.isValid() )
			if ( const char* n = nameH.get( *it ) )
				name = n;
		NamedPiece& np = pieces.piece( name );
		attrs.read( *it, np );
		pieceOf[*it] = pieces.byName[name];
	}
	const uint32_t surfaceBits = O::Friction | O::Restitution | O::TangentVelocity;
	const uint32_t filterBits = O::Category | O::Mask | O::Group;
	std::unordered_map<uint64_t, std::vector<int>> slotIndex, filterIndex;
	mesh.filters.assign( 1, O() );
	filterIndex[b3dop::hashShapeOverrides( O() )].push_back( 0 );
	mesh.slot.assign( triPrims.size(), 0 );
	mesh.group.assign( triPrims.size(), 0 );
	bool any = false;
	for ( size_t t = 0; t < triPrims.size(); ++t )
	{
		const O& own = pieces.pieces[pieceOf[triPrims[t]]].settings.own;
		O surface = own, filter = own;
		surface.set &= surfaceBits;
		surface.densityScale = 1.0f;
		filter.set &= filterBits;
		filter.densityScale = 1.0f;
		if ( surface.set )
		{
			const int k = internSetting( surface, mesh.slots, slotIndex, b3dop::kMaxMeshMaterialSlots );
			mesh.slotsCapped = mesh.slotsCapped || k < 0;
			mesh.slot[t] = static_cast<uint8_t>( k + 1 ); // capped (-1): slot 0, the body's
			any = true;
		}
		if ( filter.set )
		{
			mesh.group[t] = static_cast<uint32_t>( internSetting( filter, mesh.filters, filterIndex, SIZE_MAX ) );
			any = true;
		}
	}
	if ( !any )
	{
		mesh.slot.clear();
		mesh.group.clear();
		mesh.filters.clear();
	}
}

// The polygons of `prims` as triangles in Houdini's order (box3dTriangulate),
// with the pieces' own settings per triangle.
std::shared_ptr<const MeshPiece> collectTriangles( const GU_Detail* gdp, const GA_Range& prims, bool fragment )
{
	auto mesh = std::make_shared<MeshPiece>();
	const PieceAttrs attrs( gdp );
	std::vector<GA_Offset> triPrims;
	box3dTriangulate( gdp, prims, fragment, false, mesh->xyz, mesh->tris, mesh->origin,
					  attrs.any ? &triPrims : nullptr );
	if ( mesh->tris.empty() )
		return nullptr;
	if ( attrs.any )
		assignMeshSettings( gdp, prims, attrs, triPrims, *mesh );
	return mesh;
}

} // namespace

std::shared_ptr<const MeshPiece> ShapeSources::innerTriangles( const GU_PrimPacked& prim )
{
	const GU_PackedFragment* frag = asFragment( prim );
	GU_ConstDetailHandle handle = sourceHandle( prim, frag );
	GU_DetailHandleAutoReadLock lock( handle );
	const GU_Detail* gdp = lock.getGdp();
	if ( !gdp )
		return nullptr;
	TriEntry& entry = triangles.get( std::make_pair( gdp, fragmentFirst( frag ) ) );
	std::call_once( entry.once, [&] {
		entry.handle = handle;
		entry.mesh =
			collectTriangles( gdp, frag ? frag->getPrimitiveRange() : gdp->getPrimitiveRange(), frag != nullptr );
	} );
	return entry.mesh;
}

// ---------------------------------------------------------------------------
// Building the Box3D shapes for one point
// ---------------------------------------------------------------------------

namespace
{

// The volume a closed mesh encloses (the divergence theorem); an open one gives
// some value near it, never negative.
float meshVolume( const MeshPiece& m )
{
	double v = 0.0;
	for ( size_t t = 0; t + 2 < m.tris.size(); t += 3 )
	{
		const float* a = &m.xyz[3 * static_cast<size_t>( m.tris[t] )];
		const float* b = &m.xyz[3 * static_cast<size_t>( m.tris[t + 1] )];
		const float* c = &m.xyz[3 * static_cast<size_t>( m.tris[t + 2] )];
		v += static_cast<double>( a[0] ) * ( static_cast<double>( b[1] ) * c[2] - static_cast<double>( b[2] ) * c[1] ) -
			 static_cast<double>( a[1] ) * ( static_cast<double>( b[0] ) * c[2] - static_cast<double>( b[2] ) * c[0] ) +
			 static_cast<double>( a[2] ) * ( static_cast<double>( b[0] ) * c[1] - static_cast<double>( b[1] ) * c[0] );
	}
	return static_cast<float>( std::fabs( v ) / 6.0 );
}

const char* const kMeshSlotsCappedNote = "a static mesh's pieces have more than 255 different friction, bounce or "
										 "tangent velocity values; the pieces past them use the point's";

// A body-local mesh as mesh pieces, one per filter group (MeshPiece::group),
// each with its filter as the piece's own and the triangles' material slots.
void addMeshPieces( MeshPiece&& whole, BuiltShapes& out )
{
	if ( whole.slotsCapped )
		out.note = kMeshSlotsCappedNote;
	const auto put = [&]( std::shared_ptr<MeshPiece> mesh, const b3dop::ShapeOverrides& filter ) {
		if ( !std::any_of( mesh->slot.begin(), mesh->slot.end(), []( uint8_t k ) { return k != 0; } ) )
		{
			mesh->slot.clear();
			mesh->slots.clear();
		}
		mesh->group.clear();
		mesh->filters.clear();
		Piece pc;
		pc.volume = meshVolume( *mesh );
		pc.own = filter;
		pc.mesh = std::move( mesh );
		out.totalVolume += pc.volume;
		out.pieces.push_back( std::move( pc ) );
	};
	if ( whole.filters.size() <= 1 )
	{
		const b3dop::ShapeOverrides none;
		put( std::make_shared<MeshPiece>( std::move( whole ) ), none );
		return;
	}
	// The triangles of each group in one pass, then each part from its own
	// list, with one vertex map reset only where a part used it.
	const size_t triCount = whole.tris.size() / 3;
	std::vector<std::vector<size_t>> byGroup( whole.filters.size() );
	for ( size_t t = 0; t < triCount; ++t )
		byGroup[whole.group[t]].push_back( t );
	std::vector<int32_t> vertexOf( whole.xyz.size() / 3, -1 );
	std::vector<size_t> used;
	for ( size_t g = 0; g < byGroup.size(); ++g )
	{
		if ( byGroup[g].empty() )
			continue;
		auto part = std::make_shared<MeshPiece>();
		part->slots = whole.slots;
		for ( const size_t t : byGroup[g] )
		{
			for ( size_t c = 0; c < 3; ++c )
			{
				const size_t v = static_cast<size_t>( whole.tris[3 * t + c] );
				if ( vertexOf[v] < 0 )
				{
					vertexOf[v] = static_cast<int32_t>( part->xyz.size() / 3 );
					used.push_back( v );
					part->xyz.insert( part->xyz.end(), &whole.xyz[3 * v], &whole.xyz[3 * v] + 3 );
				}
				part->tris.push_back( vertexOf[v] );
			}
			part->slot.push_back( whole.slot[t] );
		}
		for ( const size_t v : used )
			vertexOf[v] = -1;
		used.clear();
		put( std::move( part ), whole.filters[g] );
	}
}

// A static `concave` point's mesh: its packed polygons, body-local, with
// Box3D's winding. Null without polygons.
std::shared_ptr<MeshPiece> staticMeshPiece( ShapeSources& src, const PackedInfo& pk )
{
	const std::shared_ptr<const MeshPiece> raw = src.innerTriangles( *pk.prim );
	if ( !raw )
		return nullptr;
	auto mesh = std::make_shared<MeshPiece>();
	const double pivot[3] = { pk.pivot[0] - raw->origin[0], pk.pivot[1] - raw->origin[1],
							  pk.pivot[2] - raw->origin[2] };
	b3dop::packedPointsToBodyLocal( raw->xyz.data(), static_cast<int>( raw->xyz.size() / 3 ), pk.m4, pivot, mesh->xyz );
	mesh->tris = raw->tris;
	mesh->slot = raw->slot;
	mesh->slots = raw->slots;
	mesh->group = raw->group;
	mesh->filters = raw->filters;
	mesh->slotsCapped = raw->slotsCapped;
	// Houdini's front faces wind clockwise, Box3D's counter-clockwise (meshes are
	// one-sided), as for Static Object meshes. A mirrored piece's points are
	// mirrored too (packedPointsToBodyLocal), which flips the winding again.
	double m3[9];
	b3dop::upper3x3( pk.m4, m3 );
	const bool mirrored = b3dop::matrixDeterminant( m3 ) < 0.0;
	if ( !mirrored )
		for ( size_t t = 0; t + 2 < mesh->tris.size(); t += 3 )
			std::swap( mesh->tris[t + 1], mesh->tris[t + 2] );
	return mesh;
}

const char* const kHullFallbackNote = "a piece could not be hulled (flat, < 4 points or too complex); used its "
									  "bounding box";

// A hull of body-local points, cached under `key` (by content when 0), else a
// box fitted to the points. fill(pts) produces the points; with a key it is
// only called when the hull is not cached yet. False if there are no usable
// points.
template <class Fill>
bool pieceFromPoints( b3dop::Box3DWorld& world, uint64_t key, const Fill& fill, std::vector<float>& pts, Piece& out,
					  const char*& note )
{
	float vol = 0.0f;
	b3dop::HullId h = key ? world.findHull( key, &vol ) : 0;
	if ( !h )
	{
		fill( pts );
		const int n = static_cast<int>( pts.size() / 3 );
		h = key ? world.createHullWithKey( key, pts.data(), n, &vol ) : world.createHull( pts.data(), n, &vol );
		if ( !h )
		{
			// Fewer than 4 points, flat, or too complex to hull: fall back to the
			// bounds.
			if ( !b3dop::fitShapeToPoints( b3dop::ShapeType::Box, pts.data(), n, out.spec ) )
				return false;
			// A flat piece (a Circle as polygons, a grid) gets some thickness, as
			// the Bullet Solver's flat hull has.
			float widest = 0.0f;
			for ( const float half : out.spec.halfExtents )
				widest = std::max( widest, half );
			if ( widest > b3dop::kFlatHalfThickness )
				for ( float& half : out.spec.halfExtents )
					if ( half < 0.01f * widest )
						half = b3dop::kFlatHalfThickness;
			out.isHull = false;
			out.volume = b3dop::shapeVolume( out.spec );
			note = kHullFallbackNote;
			return true;
		}
	}
	out.isHull = true;
	out.hull = h;
	out.volume = vol;
	return true;
}

// A Box3D sphere for a piece that is one Sphere primitive (sphereValid): its
// centre and a point one radius from it, carried into body space by
// toBody(sourcePoint, bodyPoint), which returns false on failure.
template <class ToBody> bool spherePiece( const NamedPiece& np, const ToBody& toBody, Piece& out )
{
	const double c[3] = { np.sphereCentre[0], np.sphereCentre[1], np.sphereCentre[2] };
	const double e[3] = { c[0] + np.sphereRadius, c[1], c[2] };
	double oc[3], oe[3];
	if ( !toBody( c, oc ) || !toBody( e, oe ) )
		return false;
	out.spec.type = b3dop::ShapeType::Sphere;
	for ( int k = 0; k < 3; ++k )
		out.spec.center[k] = static_cast<float>( oc[k] );
	out.spec.radius = b3dop::clampExtent(
		static_cast<float>( std::sqrt( ( oe[0] - oc[0] ) * ( oe[0] - oc[0] ) + ( oe[1] - oc[1] ) * ( oe[1] - oc[1] ) +
									   ( oe[2] - oc[2] ) * ( oe[2] - oc[2] ) ) ) );
	out.volume = b3dop::shapeVolume( out.spec );
	return true;
}

const char* const kUnknownPieceShapeNote = "a piece's bullet_georep is not box, sphere, capsule, cylinder or "
										   "convexhull; used a hull";
// A moving concave object of one piece: Box3D collides triangle meshes only on
// static bodies, so its hull is convex where Bullet collides the polygons.
const char* const kSingleConcavePieceNote = "a moving concave object with one piece (no `name` attribute splitting it) "
											"collides as one convex hull; name its convex pieces";
const char* const kMergedPieceSettingsNote =
	"pieces inside the packed geometry have their own friction, bounce, rolling resistance, tangent velocity or "
	"collision filter, which a single convex hull does not use; use concave or Hull per Connected Set";

// A piece whose kPieceShapeAttrib asks for a box, capsule or cylinder (or a
// sphere, unless it is one Sphere primitive, which spherePiece makes exactly):
// fitted to its body-local points, fill(pts), as AutoFit fits a body, but a
// capsule or cylinder runs along the piece's length. False for a hull piece
// (the caller hulls it) or points that cannot be fitted.
// The fit cache key of a packed piece fitted as its own shape (fittedPiece, or
// spherePiece for a bullet_georep sphere): by its hash, the pivot, scale and shape,
// apart from the keys of a whole packed point's AutoFit (packedFitKey).
uint64_t pieceFitKey( uint64_t pieceHash, const double pivot[3], const double S[3], b3dop::ShapeType shape )
{
	return b3dop::mixHash( b3dop::packedFitKey( pieceHash, pivot, S, shape ), 0x9ece5ull );
}

template <class Fill> bool fittedPiece( const NamedPiece& np, const Fill& fill, std::vector<float>& pts, Piece& out )
{
	const b3dop::ShapeType shape = np.settings.shape;
	if ( shape == b3dop::ShapeType::Convex || ( shape == b3dop::ShapeType::Sphere && np.sphereValid ) )
		return false;
	fill( pts );
	if ( !b3dop::Box3DWorld::fitShapeOriented( shape, pts.data(), static_cast<int>( pts.size() / 3 ), out.spec, true ) )
		return false;
	out.isHull = false;
	out.volume = b3dop::shapeVolume( out.spec );
	return true;
}

} // namespace

// A point's shapes (docs/agents/bodies.md, "Pieces and packed geometry"):
//  box / sphere / capsule: fitted to the packed geometry with autofit, else
//                          pscale * scale; with autofit off, plus the
//                          bullet_prim* / radius / length overrides
//  convex:  one hull of the packed geometry (hullPerConnected: one per
//           connected set)
//  concave: one hull per `name` piece (hullPerConnected: one per connected
//           set)
// Convex / concave without packed geometry fall back to a box.
namespace
{

// A static `compound` body's hull and primitive pieces are the children of one baked
// compound (Box3DWorld::createCompoundShape). On a moving body, or with a mesh
// or a ground among the pieces, `compound` stays a plain list of hulls.
void markCompound( b3dop::ShapeType type, bool staticBody, BuiltShapes& out )
{
	if ( type != b3dop::ShapeType::Compound || !staticBody || out.mesh || out.pieces.empty() )
		return;
	for ( const Piece& pc : out.pieces )
		if ( pc.mesh )
			return;
	out.compound = true;
	out.mesh = true; // static only, as a mesh body is
}

BuiltShapes buildPointShapes( b3dop::Box3DWorld& world, ShapeSources& src, b3dop::ShapeType type, bool hullPerConnected,
							  float pscale, const float scale[3], const PackedInfo& pk, bool autofit,
							  const b3dop::PrimOverrides& ov, bool staticMesh, const b3dop::GroundSize& ground )
{
	using namespace b3dop;
	BuiltShapes out;
	auto add = [&]( const Piece& pc ) {
		out.totalVolume += pc.volume * pc.own.densityScale;
		out.pieces.push_back( pc );
	};

	// `plane`: a ground box (groundSpec, the size from Box3D Data), only on a
	// static body. Otherwise a box (fitted or pscale sized) with a note.
	if ( type == ShapeType::Plane )
	{
		if ( staticMesh )
		{
			Piece pc;
			pc.spec = groundSpec( ground );
			add( pc );
			out.mesh = true; // static-only shapes
			return out;
		}
		out.note = "a plane needs a static piece; used a box";
		type = ShapeType::Box;
	}

	// Static concave: the exact polygons as one Box3D triangle mesh (meshes only
	// collide as static). No polygons in it: hulls as for a moving body.
	if ( staticMesh && type == ShapeType::Concave && pk.prim )
	{
		if ( std::shared_ptr<MeshPiece> mesh = staticMeshPiece( src, pk ) )
		{
			addMeshPieces( std::move( *mesh ), out );
			out.mesh = true;
			return out;
		}
	}

	const bool wantGeometry = isHullGeometryType( type );
	const bool mergeAll = ( type == ShapeType::Convex ) && !hullPerConnected;
	const bool connected = isHullGeometryType( type ) && hullPerConnected;

	// Packed convex / concave hulls are keyed by (source, pivot, scale), so
	// instances share them and the points are built only on a miss. A degenerate
	// transform has no scale: by content.
	double S[3];
	const bool scaled = pk.prim && ( wantGeometry || autofit ) && packedScale( pk.m4, S );
	const bool keyed = scaled && wantGeometry;
	// AutoFit of a box / sphere / capsule / cylinder: the fit is keyed by source
	// too, so an instance of a known source is looked up without its points
	// being built.
	const bool fitKeyed = scaled && !wantGeometry;

	// A source seen before (in any world): its summary gives the keys, and when
	// every hull is still cached the source geometry is not read at all.
	if ( keyed )
	{
		const std::shared_ptr<const SourceSummary> sum = ShapeSources::summary( *pk.prim, connected );
		if ( sum && !sum->pieceHashes.empty() )
		{
			std::vector<Piece> found;
			auto lookup = [&]( uint64_t sourceHash, uint32_t kind, const PieceSettings& settings ) {
				Piece pc;
				pc.own = settings.own;
				if ( settings.shape != ShapeType::Convex )
				{
					if ( !Box3DWorld::findFit( pieceFitKey( sourceHash, pk.pivot, S, settings.shape ), pc.spec ) )
						return false;
					pc.volume = shapeVolume( pc.spec );
					found.push_back( pc );
					return true;
				}
				pc.hull = world.findHull( packedHullKey( sourceHash, pk.pivot, S, kind ), &pc.volume );
				pc.isHull = pc.hull != 0;
				if ( pc.isHull )
					found.push_back( pc );
				return pc.isHull;
			};
			bool all = true;
			if ( mergeAll )
				all = lookup( sum->groupHash, 1, PieceSettings() );
			else
				for ( size_t i = 0; i < sum->pieceHashes.size() && all; ++i )
					all = lookup( sum->pieceHashes[i], 2, sum->pieceSettings[i] );
			if ( all )
			{
				for ( const Piece& pc : found )
					add( pc );
				if ( !mergeAll && sum->unknownShape )
					out.note = kUnknownPieceShapeNote;
				if ( mergeAll && sum->anyOwnSurface )
					out.note = kMergedPieceSettingsNote;
				return out;
			}
		}
	}
	if ( fitKeyed )
	{
		const std::shared_ptr<const SourceSummary> sum = ShapeSources::summary( *pk.prim, false );
		if ( sum && !sum->pieceHashes.empty() )
		{
			Piece pc;
			if ( Box3DWorld::findFit( packedFitKey( sum->groupHash, pk.pivot, S, type ), pc.spec ) )
			{
				pc.volume = shapeVolume( pc.spec );
				add( pc );
				return out;
			}
		}
	}

	// The packed geometry's non-empty pieces (none for a plain point; box /
	// sphere / capsule only need them to autofit). Connected sets for
	// hullPerConnected.
	std::vector<const NamedPiece*> used;
	const PieceGroup* group =
		( pk.prim && ( wantGeometry || autofit ) ) ? src.innerPieces( *pk.prim, connected ) : nullptr;
	if ( group )
		for ( const NamedPiece& np : group->pieces )
			if ( !np.xyz.empty() )
				used.push_back( &np );

	// Body-local points of `from`, merged.
	std::vector<float> pts, local;
	// The pivot relative to a piece's origin (its xyz are).
	auto pivotOf = [&]( const NamedPiece& np, double out[3] ) {
		for ( int k = 0; k < 3; ++k )
			out[k] = pk.pivot[k] - np.origin[k];
	};
	auto toBodyLocal = [&]( const std::vector<const NamedPiece*>& from, std::vector<float>& dst ) {
		dst.clear();
		for ( const NamedPiece* np : from )
		{
			double pivot[3];
			pivotOf( *np, pivot );
			packedPointsToBodyLocal( np->xyz.data(), static_cast<int>( np->xyz.size() / 3 ), pk.m4, pivot, local );
			dst.insert( dst.end(), local.begin(), local.end() );
		}
	};

	if ( wantGeometry && !used.empty() )
	{
		auto addHull = [&]( uint64_t sourceHash, uint32_t kind, const std::vector<const NamedPiece*>& from ) {
			const uint64_t key = keyed ? packedHullKey( sourceHash, pk.pivot, S, kind ) : 0;
			Piece pc;
			// One piece of several (not a merged convex hull): its own shape and
			// density, if it has them.
			if ( !mergeAll && from.size() == 1 )
			{
				if ( from[0]->unknownShape )
					out.note = kUnknownPieceShapeNote;
				pc.own = from[0]->settings.own;
				if ( fittedPiece( *from[0], [&]( std::vector<float>& dst ) { toBodyLocal( from, dst ); }, pts, pc ) )
				{
					if ( keyed )
						Box3DWorld::storeFit( pieceFitKey( sourceHash, pk.pivot, S, from[0]->settings.shape ),
											  pc.spec );
					add( pc );
					return;
				}
			}
			// Through the packed transform.
			const auto sphereToBody = [&]( const double in[3], double out[3] ) {
				const NamedPiece& np = *from[0];
				const float f[3] = { static_cast<float>( in[0] - np.origin[0] ),
									 static_cast<float>( in[1] - np.origin[1] ),
									 static_cast<float>( in[2] - np.origin[2] ) };
				double pivot[3];
				pivotOf( np, pivot );
				std::vector<float> o;
				packedPointsToBodyLocal( f, 1, pk.m4, pivot, o );
				if ( o.size() < 3 )
					return false;
				for ( size_t k = 0; k < 3; ++k )
					out[k] = static_cast<double>( o[k] );
				return true;
			};
			if ( from.size() == 1 && from[0]->sphereValid && spherePiece( *from[0], sphereToBody, pc ) )
			{
				if ( keyed && !mergeAll && from[0]->settings.shape != ShapeType::Convex ) // a bullet_georep sphere
					Box3DWorld::storeFit( pieceFitKey( sourceHash, pk.pivot, S, from[0]->settings.shape ), pc.spec );
				add( pc );
				return;
			}
			if ( pieceFromPoints(
					 world, key, [&]( std::vector<float>& dst ) { toBodyLocal( from, dst ); }, pts, pc, out.note ) )
				add( pc );
		};
		if ( mergeAll )
		{
			addHull( group->hash, 1, used ); // one hull from everything
			for ( const NamedPiece* np : used )
				if ( np->settings.own.set != 0 && !out.note )
					out.note = kMergedPieceSettingsNote;
		}
		else
			for ( const NamedPiece* np : used )
				addHull( np->hash, 2, { np } ); // one hull per piece
	}
	else if ( !wantGeometry && !used.empty() )
	{
		// Box / sphere / capsule on a packed point with autofit: fit to the
		// geometry, turned with it.
		toBodyLocal( used, pts );
		Piece pc;
		if ( Box3DWorld::fitShapeOriented( type, pts.data(), static_cast<int>( pts.size() / 3 ), pc.spec ) )
		{
			if ( fitKeyed )
				Box3DWorld::storeFit( packedFitKey( group->hash, pk.pivot, S, type ), pc.spec );
			pc.volume = shapeVolume( pc.spec );
			add( pc );
		}
	}

	// Nothing usable: pscale * scale.
	if ( out.pieces.empty() )
	{
		if ( wantGeometry )
			out.note = pk.prim ? "packed geometry is empty; used a box"
							   : "convex / concave needs a packed primitive; used a box";
		Piece pc;
		pc.spec = makeShapeSpec( wantGeometry ? ShapeType::Box : type, pscale, scale );
		// The bullet_prim* sizes only with autofit off (Bullet's meaning). RBD
		// Packed Object puts default bullet_primS / bullet_radius on every point,
		// so applying them with autofit on would override pscale on plain points.
		if ( !wantGeometry && !autofit )
			applyPrimOverrides( pc.spec, ov );
		pc.volume = shapeVolume( pc.spec );
		add( pc );
	}
	return out;
}

} // namespace

BuiltShapes buildShapes( b3dop::Box3DWorld& world, ShapeSources& src, b3dop::ShapeType type, bool hullPerConnected,
						 float pscale, const float scale[3], const PackedInfo& pk, bool autofit,
						 const b3dop::PrimOverrides& ov, bool staticMesh, const b3dop::GroundSize& ground )
{
	BuiltShapes out =
		buildPointShapes( world, src, type, hullPerConnected, pscale, scale, pk, autofit, ov, staticMesh, ground );
	markCompound( type, staticMesh, out );
	return out;
}

// A whole object's shapes, body-local: the geometry through its own transform
// `m` (object space; scale and shear are baked in), relative to `pivot`. Box /
// sphere / capsule fit the whole geometry, convex is one hull (or one per
// connected set), concave one hull per `name` piece (or per connected set).
namespace
{

BuiltShapes buildWholeShapes( b3dop::Box3DWorld& world, const GU_Detail* gdp, const double m[16], const double pivot[3],
							  b3dop::ShapeType type, bool hullPerConnected, bool staticMesh )
{
	using b3dop::ShapeType;
	BuiltShapes out;
	if ( type == ShapeType::None )
		return out;

	// Static concave: the object's polygons as one triangle mesh (meshes only
	// collide as static). No polygons: hulls as for a moving body.
	if ( staticMesh && type == ShapeType::Concave )
	{
		const std::shared_ptr<const MeshPiece> raw = collectTriangles( gdp, gdp->getPrimitiveRange(), false );
		if ( raw )
		{
			auto mesh = std::make_shared<MeshPiece>( *raw );
			const double* origin = raw->origin;
			for ( size_t k = 0; k + 2 < mesh->xyz.size(); k += 3 )
			{
				const double p[3] = { mesh->xyz[k] + origin[0], mesh->xyz[k + 1] + origin[1],
									  mesh->xyz[k + 2] + origin[2] };
				double o[3];
				b3dop::xformPoint( m, p, o );
				for ( int c = 0; c < 3; ++c )
					mesh->xyz[k + static_cast<size_t>( c )] = static_cast<float>( o[c] - pivot[c] );
			}
			// Houdini's front faces wind clockwise, Box3D's counter-clockwise; a
			// mirroring transform flips the winding again.
			double m3[9];
			b3dop::upper3x3( m, m3 );
			if ( b3dop::matrixDeterminant( m3 ) >= 0.0 )
				for ( size_t t = 0; t + 2 < mesh->tris.size(); t += 3 )
					std::swap( mesh->tris[t + 1], mesh->tris[t + 2] );
			addMeshPieces( std::move( *mesh ), out );
			out.mesh = true;
			return out;
		}
	}

	PieceGroup g;
	const bool connected = isHullGeometryType( type ) && hullPerConnected;
	if ( connected )
		collectConnectedPieces( gdp, gdp->getPrimitiveRange(), g );
	if ( g.pieces.empty() )
		collectPieces( gdp, g );

	auto toBody = [&]( const NamedPiece& np, std::vector<float>& dst ) {
		for ( size_t k = 0; 3 * k + 2 < np.xyz.size(); ++k )
		{
			double p[3];
			np.point( k, p );
			double o[3];
			b3dop::xformPoint( m, p, o );
			for ( int c = 0; c < 3; ++c )
				dst.push_back( static_cast<float>( o[c] - pivot[c] ) );
		}
	};
	std::vector<float> pts;
	auto addHull = [&]( const std::vector<const NamedPiece*>& from, bool perPiece ) {
		Piece pc;
		// One piece of several (not a merged convex hull): its own shape and
		// density, if it has them.
		if ( perPiece )
		{
			if ( from[0]->unknownShape )
				out.note = kUnknownPieceShapeNote;
			pc.own = from[0]->settings.own;
			if ( fittedPiece(
					 *from[0],
					 [&]( std::vector<float>& dst ) {
						 dst.clear();
						 toBody( *from[0], dst );
					 },
					 pts, pc ) )
			{
				out.totalVolume += pc.volume * pc.own.densityScale;
				out.pieces.push_back( pc );
				return;
			}
		}
		const auto sphereToBody = [&]( const double in[3], double out[3] ) {
			double o[3];
			b3dop::xformPoint( m, in, o );
			for ( size_t k = 0; k < 3; ++k )
				out[k] = o[k] - pivot[k];
			return true;
		};
		if ( from.size() == 1 && from[0]->sphereValid && spherePiece( *from[0], sphereToBody, pc ) )
		{
			out.totalVolume += pc.volume * pc.own.densityScale;
			out.pieces.push_back( pc );
			return;
		}
		if ( pieceFromPoints(
				 world, 0,
				 [&]( std::vector<float>& dst ) {
					 dst.clear();
					 for ( const NamedPiece* np : from )
						 toBody( *np, dst );
				 },
				 pts, pc, out.note ) )
		{
			out.totalVolume += pc.volume * pc.own.densityScale;
			out.pieces.push_back( pc );
		}
	};

	std::vector<const NamedPiece*> all;
	for ( const NamedPiece& np : g.pieces )
		if ( !np.xyz.empty() )
			all.push_back( &np );
	if ( all.empty() )
		return out;

	if ( type == ShapeType::Concave || type == ShapeType::Compound || connected )
	{
		for ( const NamedPiece* np : all )
			addHull( { np }, true );
		if ( type == ShapeType::Concave && all.size() == 1 && !connected && !staticMesh && !out.note )
			out.note = kSingleConcavePieceNote;
	}
	else if ( type == ShapeType::Convex )
	{
		addHull( all, false );
		for ( const NamedPiece* np : all )
			if ( np->settings.own.set != 0 && !out.note )
				out.note = kMergedPieceSettingsNote;
	}
	else
	{
		pts.clear();
		for ( const NamedPiece* np : all )
			toBody( *np, pts );
		Piece pc;
		if ( b3dop::Box3DWorld::fitShapeOriented( type, pts.data(), static_cast<int>( pts.size() / 3 ), pc.spec ) )
		{
			pc.volume = b3dop::shapeVolume( pc.spec );
			out.totalVolume += pc.volume;
			out.pieces.push_back( pc );
		}
	}
	return out;
}

} // namespace

BuiltShapes buildWholeObjectShapes( b3dop::Box3DWorld& world, const GU_Detail* gdp, const double m[16],
									const double pivot[3], b3dop::ShapeType type, bool hullPerConnected,
									bool staticMesh )
{
	BuiltShapes out = buildWholeShapes( world, gdp, m, pivot, type, hullPerConnected, staticMesh );
	markCompound( type, staticMesh, out );
	return out;
}

} // namespace box3dsolver
