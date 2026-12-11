// Box3DSourceSync.cpp
//
// Animated bodies follow their source SOP, as RBD Bullet Solver's "Updating
// Animated and Deforming Objects". An object made by the Box3D Packed Object
// (or RBD Packed Object) carries SourceObject data whose `objpath` is the SOP
// it was made from. Before the sync, each kinematic body (an inactive point with
// `animated`, or every point of a Kinematic Box3D Data) is moved to the pose
// its piece has in that SOP at the step's end time: P and `orient` are written
// onto the Geometry the way an edit would be, and the sync turns the change
// into a kinematic target; the packed transform turns with it, so the piece is
// drawn as posed. Pieces are matched by their `name`.
//
// A piece that was `animated` from the object's first step takes the SOP's `v`
// and `w` when it is made active, as in RBD Bullet Solver (writeLaunches).
//
// A `deforming` piece without `animated` (static or dynamic) takes its source
// piece's geometry whenever that changes, keeping the motion it has made since
// rest (writeDeforms), and the sync rebuilds its shapes from it. One that has
// just stopped following has made none: the source's motion is its new rest. A
// `deforming` piece that follows takes the geometry as it is posed
// (writeFollowerShapes).
#include "solver/Box3DSourceSync.h"

#include "solver/Box3DPointWrite.h"
#include "solver/Box3DPostStep.h"
#include "solver/Box3DShapeBuild.h"
#include "solver/Box3DSolverInternal.h"
#include "solver/compound/Box3DCompoundSync.h"

#include <GA/GA_Handle.h>
#include <GU/GU_Detail.h>
#include <GU/GU_PrimPacked.h>
#include <OP/OP_Context.h>
#include <OP/OP_Director.h>
#include <OP/OP_Node.h>
#include <SOP/SOP_Node.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_StringMap.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <vector>

namespace box3dsolver
{

namespace
{

constexpr const char* kSourceDataName = "SourceObject";

// The SOPs one followSourceSops call has found, by path: an RBD Point Object's
// objects all name one SOP, which is looked up once.
using FoundSops = UT_StringMap<SOP_Node*>;

// The source SOP of `obj`, or null; `useTransform` is whether the SOP's object
// transform applies (the data's `usetransform`, written by the Box3D Packed
// Object).
SOP_Node* findSourceSop( const SIM_Object& obj, FoundSops& found, bool& useTransform )
{
	const SIM_Data* source = obj.getConstNamedSubData( kSourceDataName );
	if ( !source )
		return nullptr;
	const SIM_Options* opts = box3dDataOptions( *source );
	UT_StringHolder path;
	if ( !box3dDataOption( *source, opts, "objpath", path ) || !path.isstring() )
		return nullptr;
	fpreal64 use = 0.0;
	useTransform = box3dDataOption( *source, opts, "usetransform", use ) && use != 0.0;
	const auto it = found.find( path );
	if ( it != found.end() )
		return it->second;
	OP_Node* node = OPgetDirector()->findNode( path.c_str() );
	SOP_Node* sop = node ? node->castToSOPNode() : nullptr;
	found.emplace( path, sop );
	return sop;
}

// The pose a source piece has: its position and rotation through `xf` (the
// SOP object's world transform, or identity).
bool sourcePose( const GU_Detail* src, GA_Offset off, const UT_Matrix4D& xf, double pos[3], float rot[4],
				 double scale[3] )
{
	const PackedInfo pk = getPackedInfo( src, off );
	if ( !pk.prim )
		return false;
	UT_Matrix4D m;
	for ( unsigned r = 0; r < 4; ++r )
		for ( unsigned c = 0; c < 4; ++c )
			m( r, c ) = pk.m4[r * 4 + c];
	m *= xf;
	UT_Vector3D p( pk.P[0], pk.P[1], pk.P[2] );
	p *= xf;
	pos[0] = p.x();
	pos[1] = p.y();
	pos[2] = p.z();
	double m3[9];
	for ( unsigned r = 0; r < 3; ++r )
		for ( unsigned c = 0; c < 3; ++c )
			m3[r * 3 + c] = m( r, c );
	return splitPackedMatrix( m3, rot, scale );
}

// Row lengths that differ by more than float noise.
bool scalesDiffer( const double a[3], const double b[3] )
{
	for ( int i = 0; i < 3; ++i )
		if ( std::fabs( a[i] - b[i] ) > 1e-6 * std::fabs( b[i] ) )
			return true;
	return false;
}

bool samePose( const Box3DSourcePose& a, const Box3DSourcePose& b )
{
	for ( int i = 0; i < 3; ++i )
		if ( std::fabs( a.pos[i] - b.pos[i] ) > 1e-6 )
			return false;
	return !scalesDiffer( a.scale, b.scale ) && !b3dop::quatsDiffer( a.rot, b.rot, 1e-6 );
}

// Whether a `deforming` point's rest is not where its source has the piece now, beyond float noise.
bool restIsStale( const Box3DSourceFollower& f, const Box3DSourcePose& pose )
{
	for ( int i = 0; i < 3; ++i )
		if ( std::fabs( f.restPos[i] - pose.pos[i] ) > 1e-5 * std::max( 1.0, std::fabs( pose.pos[i] ) ) )
			return true;
	return scalesDiffer( f.restScale, pose.scale ) || b3dop::quatsDiffer( f.rest, pose.rot, 1e-5 );
}

// Brings `list` (one entry per point) up to date with the points' names. An entry whose name is the one it had keeps
// its piece, the others lose it (-1). Returns whether any did, or the number of points changed.
bool refreshNames( const GU_Detail* gdp, const GA_ROHandleS& names, std::vector<Box3DSourceName>& list )
{
	const size_t n = static_cast<size_t>( gdp->getNumPoints() );
	std::atomic<bool> changed{ list.size() != n };
	list.resize( n );
	parallelForEach(
		n,
		[&]( size_t i ) {
			const UT_StringHolder& name = names.get( gdp->pointOffset( static_cast<GA_Index>( i ) ) );
			if ( list[i].name == name )
				return;
			list[i].name = name;
			list[i].piece = -1;
			changed.store( true, std::memory_order_relaxed );
		},
		minParallelPoints(), kCheapGrain );
	return changed.load();
}

// As the sync's kinematic bodies: `animated` counts only on an inactive piece (no `active` is active).
bool pointFollows( GA_Offset off, const GA_ROHandleI& active, const GA_ROHandleI& animated, bool allKinematic )
{
	return allKinematic ||
		   ( animated.isValid() && animated.get( off ) != 0 && active.isValid() && active.get( off ) == 0 );
}

// A point that does not follow and is `deforming`. Any `animated` keeps a piece out of these, an active one too, as in
// Bullet.
bool pointDeforms( GA_Offset off, const GA_ROHandleI& animated, const GA_ROHandleI& deforming )
{
	return deforming.isValid() && deforming.get( off ) != 0 && !( animated.isValid() && animated.get( off ) != 0 );
}

// Lists the points of the object that follow, those that are `deforming` without following, and their pieces. Only
// the names that changed are looked up.
void findFollowers( const GU_Detail* gdp, const GA_ROHandleS& names, const GA_ROHandleI& active,
					const GA_ROHandleI& animated, const GA_ROHandleI& deforming, const GA_ROHandleM4& restxform,
					bool allKinematic, Box3DSourceCache& cache )
{
	refreshNames( gdp, names, cache.names );
	const size_t n = cache.names.size();
	std::vector<Box3DSourceFollower>& followers = cache.followers;
	followers.resize( n );
	const GA_ROHandleI mark( gdp, GA_ATTRIB_POINT, kWasAnimatedName );
	const GA_ROHandleI state( gdp, GA_ATTRIB_POINT, kSourceStateName );
	const GA_ROHandleI refused( gdp, GA_ATTRIB_POINT, kSourceRefusedName );
	const GA_ROHandleV3D pivot( gdp, GA_ATTRIB_POINT, "pivot" );
	parallelForEach(
		n,
		[&]( size_t i ) {
			Box3DSourceFollower& f = followers[i];
			const GA_Offset off = gdp->pointOffset( static_cast<GA_Index>( i ) );
			f.off = GA_INVALID_OFFSET; // neither follows nor deforms
			const bool follows = pointFollows( off, active, animated, allKinematic );
			f.deforms = !follows && pointDeforms( off, animated, deforming );
			f.takesShape = follows && deforming.isValid() && deforming.get( off ) != 0;
			f.refused = f.deforms && refused.isValid() && refused.get( off ) != 0;
			const UT_Matrix4F rx = restxform.get( off );
			if ( ( !follows && !f.deforms ) || !restRotation( rx, f.rest ) )
				return;
			for ( unsigned r = 0; r < 3; ++r )
				f.restScale[r] = std::sqrt( static_cast<double>( rx( r, 0 ) ) * rx( r, 0 ) +
											static_cast<double>( rx( r, 1 ) ) * rx( r, 1 ) +
											static_cast<double>( rx( r, 2 ) ) * rx( r, 2 ) );
			f.joined = !allKinematic && ( !mark.isValid() || mark.get( off ) == 0 );
			const int was = state.isValid() ? state.get( off ) : 0;
			f.released = f.deforms && ( was == kSourceFollowed || was == kSourceReleased );
			if ( f.deforms )
			{
				const PackedInfo pk = getPackedInfo( gdp, off );
				for ( unsigned c = 0; c < 3; ++c )
					f.restPos[c] = pivot.isValid() ? pivot.get( off )[c]
												   : pk.pivot[0] * rx( 0, c ) + pk.pivot[1] * rx( 1, c ) +
														 pk.pivot[2] * rx( 2, c ) + rx( 3, c );
			}
			f.off = off;
		},
		minParallelPoints(), kCheapGrain );

	for ( const int p : cache.following )
	{
		cache.pieces[static_cast<size_t>( p )].follows = false;
		cache.pieces[static_cast<size_t>( p )].deforms = false;
	}
	cache.following.clear();
	cache.deforming.clear();
	size_t kept = 0;
	for ( size_t i = 0; i < n; ++i )
	{
		if ( followers[i].off == GA_INVALID_OFFSET )
			continue;
		Box3DSourceName& named = cache.names[i];
		if ( named.piece < 0 )
		{
			const auto [number, added] = cache.numbers.emplace( named.name, static_cast<int>( cache.pieces.size() ) );
			if ( added )
				cache.pieces.emplace_back();
			named.piece = number->second;
		}
		Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( named.piece )];
		if ( !piece.follows && !piece.deforms )
			cache.following.push_back( named.piece );
		Box3DSourceFollower f = followers[i];
		f.piece = named.piece;
		if ( f.deforms )
		{
			piece.deforms = true;
			cache.deforming.push_back( f );
		}
		else
		{
			piece.follows = true;
			piece.deforms = piece.deforms || f.takesShape;
			followers[kept++] = f;
		}
	}
	followers.resize( kept );

	// A `deforming` point is matched by name alone, so one that shares its name has no piece of its own.
	if ( cache.deforming.empty() )
		return;
	std::vector<int> uses( cache.pieces.size(), 0 );
	for ( const Box3DSourceName& named : cache.names )
	{
		const auto it = named.piece < 0 ? cache.numbers.find( named.name ) : cache.numbers.end();
		const int p = it != cache.numbers.end() ? it->second : named.piece;
		if ( p >= 0 )
			++uses[static_cast<size_t>( p )];
	}
	for ( Box3DSourceFollower& f : cache.deforming )
		f.shared = uses[static_cast<size_t>( f.piece )] > 1;
}

// Finds each piece's point in the source. No name is looked up while the names are the same, in the same order, even
// when the attribute was made again (a SOP chain that cooks every frame). The points are kept as offsets: the key does
// not see a reorder (a Sort), which leaves each offset its name.
void findSourcePoints( const GU_Detail* src, const GA_ROHandleS& names, Box3DSourceCache& cache )
{
	uint64_t key = b3dop::kHashSeed;
	key = b3dop::mixHash( key, static_cast<uint64_t>( src->getNumPoints() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( src->getNumPointOffsets() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( names.getAttribute()->getDataId() ) );
	const bool morePieces = cache.sourcePieces != cache.pieces.size();
	if ( cache.sourceKnown && cache.sourceKey == key && !morePieces )
		return;
	const bool changed = refreshNames( src, names, cache.sourceNames );
	cache.sourceKnown = true;
	cache.sourceKey = key;
	cache.sourcePieces = cache.pieces.size();
	const bool lookUp = changed || morePieces;
	for ( Box3DSourcePiece& piece : cache.pieces )
		piece.point = GA_INVALID_OFFSET;
	for ( size_t i = 0; i < cache.sourceNames.size(); ++i )
	{
		Box3DSourceName& named = cache.sourceNames[i];
		if ( named.piece < 0 && lookUp )
		{
			const auto it = cache.numbers.find( named.name );
			if ( it != cache.numbers.end() )
				named.piece = it->second;
		}
		if ( named.piece < 0 )
			continue;
		Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( named.piece )];
		piece.sourceShared = piece.point != GA_INVALID_OFFSET;
		piece.point = src->pointOffset( static_cast<GA_Index>( i ) );
	}
}

// Cooks `sop` at global time `t` and calls f( piece, its pose there ) for each of `wanted` (piece numbers) that it has.
template <class F>
void readSourcePoses( SOP_Node& sop, double t, bool useTransform, Box3DSourceCache& cache,
					  const std::vector<int>& wanted, const F& f )
{
	OP_Context context( t );
	const GU_Detail* src = sop.getCookedGeo( context );
	if ( !src )
		return;
	UT_Matrix4D xf( 1.0 );
	if ( useTransform && sop.getCreator() )
		sop.getCreator()->getWorldTransform( xf, context );
	const GA_ROHandleS names( src, GA_ATTRIB_POINT, "name" );
	if ( !names.isValid() )
		return;
	findSourcePoints( src, names, cache );
	ShapeSources sources;
	parallelForEach(
		wanted.size(),
		[&]( size_t i ) {
			Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( wanted[i] )];
			Box3DSourcePose pose;
			if ( piece.point != GA_INVALID_OFFSET &&
				 sourcePose( src, piece.point, xf, pose.pos, pose.rot, pose.scale ) )
			{
				if ( piece.deforms )
					pose.shape = packedShapeSignature( *getPackedInfo( src, piece.point ).prim, sources, piece.wiring );
				f( piece, pose );
			}
		},
		minParallelPoints(), kCheapGrain );
}

// A follower whose piece has a new pose.
struct FollowerMove
{
	const Box3DSourceFollower* follower;
	const Box3DSourcePiece* piece;
};

// The points' kSourceStateName, added if they have none.
GA_RWHandleI sourceStateOf( GU_Detail* gdp )
{
	if ( !gdp->findPointAttribute( kSourceStateName ) )
		gdp->addIntTuple( GA_ATTRIB_POINT, kSourceStateName, 1, GA_Defaults( 0 ) );
	return GA_RWHandleI( gdp, GA_ATTRIB_POINT, kSourceStateName );
}

// Writes the moved followers into the object's (locked, writable) geometry.
void writeMoves( GU_Detail* gdp, const std::vector<FollowerMove>& moves )
{
	const GA_RWHandleQ orient( gdp, GA_ATTRIB_POINT, "orient" );
	const GA_RWHandleV3D pos( gdp->getP() );
	if ( !orient.isValid() || !pos.isValid() )
		return;
	// `scale` on the points, as RBD Bullet Solver writes it: the piece's scale
	// against its rest, which Transform Pieces applies to the piece. Written when
	// the source's own scale changed (the first time, it is added at 1 on every
	// point), and over a `scale` the points already have that says otherwise: the
	// packed object baked that one into the transform the source's replaces.
	GA_RWHandleV3 scaleAttr( gdp, GA_ATTRIB_POINT, "scale" );
	const auto scaleOf = []( const FollowerMove& mv ) {
		const double* s = mv.piece->pose.scale;
		const double* rest = mv.follower->restScale;
		if ( !scalesDiffer( s, rest ) )
			return UT_Vector3( 1.0f, 1.0f, 1.0f );
		return UT_Vector3( static_cast<float>( s[0] / rest[0] ), static_cast<float>( s[1] / rest[1] ),
						   static_cast<float>( s[2] / rest[2] ) );
	};
	bool anyScaled = false;
	for ( const FollowerMove& mv : moves )
		anyScaled =
			anyScaled ||
			( ( mv.piece->scaled || ( scaleAttr.isValid() && scaleAttr.get( mv.follower->off ) != scaleOf( mv ) ) ) &&
			  getPackedInfo( gdp, mv.follower->off ).prim );
	if ( anyScaled && !scaleAttr.isValid() )
	{
		const GA_Defaults ones( 1.0 );
		scaleAttr =
			GA_RWHandleV3( gdp->addFloatTuple( GA_ATTRIB_POINT, "scale", 3, ones, nullptr, nullptr, GA_STORE_REAL32 ) );
	}
	// `pscale` goes to 1 on a piece that follows, as Bullet writes it: the
	// packed object baked it into the packed transform when it made the piece,
	// and the source's transform (which has no `pscale`) replaces that now.
	const GA_RWHandleF pscale( gdp, GA_ATTRIB_POINT, "pscale" );
	bool resetPscale = false;
	if ( pscale.isValid() )
		for ( const FollowerMove& mv : moves )
			resetPscale = resetPscale || pscale.get( mv.follower->off ) != 1.0f;

	// Marked on every follower: `deforming` may only be added once the piece has moved (writeDeforms).
	const GA_RWHandleI state = sourceStateOf( gdp );

	const std::array<GA_Attribute*, 5> written = {
		pos.getAttribute(), orient.getAttribute(), resetPscale ? pscale.getAttribute() : nullptr,
		anyScaled ? scaleAttr.getAttribute() : nullptr, state.isValid() ? state.getAttribute() : nullptr };
	// Shared copy-on-write pages would race, as in the write-back.
	if ( moves.size() >= minParallelWrite() )
		hardenWrittenPages( gdp, moves.size(), [&]( size_t i ) { return moves[i].follower->off; }, written );
	std::atomic<bool> wrotePacked{ false };
	parallelForEach(
		moves.size(),
		[&]( size_t i ) {
			const Box3DSourceFollower& f = *moves[i].follower;
			const Box3DSourcePose& pose = moves[i].piece->pose;
			float since[4];
			box3dAbsoluteToRest( f.rest, pose.rot, since );
			b3dop::sanitizeQuat( since );
			// The packed transform is the source's, as Bullet's: the absolute
			// rotation (which `orient` since rest gives the body), so the piece is
			// drawn as it is posed, and the source's row lengths, which the sync
			// sizes the shapes by (a convex or concave piece is rebuilt when they
			// change). On the first step they replace a `pscale` the packed object
			// baked in; the row lengths are rewritten only when they differ, so
			// float noise never rebuilds a shape.
			const PackedInfo pk = getPackedInfo( gdp, f.off );
			pos.set( f.off, box3dVec3D( pose.pos ) );
			orient.set( f.off, UT_QuaternionF( since[0], since[1], since[2], since[3] ) );
			if ( resetPscale )
				pscale.set( f.off, 1.0f );
			if ( state.isValid() )
				state.set( f.off, kSourceFollowed );
			if ( !pk.prim )
				return;
			double m3[9];
			composePackedMatrix( pose.rot, scalesDiffer( pk.scale, pose.scale ) ? pose.scale : pk.scale, m3 );
			b3dop::keepMirror( pk.m3, m3 );
			setLocal3( *static_cast<GU_PrimPacked*>( gdp->getPrimitive( pk.primOff ) ), m3 );
			wrotePacked.store( true, std::memory_order_relaxed );
			if ( anyScaled )
				scaleAttr.set( f.off, scaleOf( moves[i] ) );
		},
		minParallelWrite(), kCheapGrain );
	for ( GA_Attribute* attr : written )
		if ( attr )
			attr->bumpDataId();
	if ( wrotePacked.load() )
		gdp->getPrimitiveList().bumpDataId();
}

// Gives `prim` the geometry and packed pivot of `from`, a packed primitive of the same type.
void takeShape( GU_PrimPacked& prim, const GU_PrimPacked& from )
{
	UT_Vector3 pivot( 0, 0, 0 );
	from.getPivot( pivot );
	prim.setImplementation( from.sharedImplementation() );
	prim.topologyDirty();
	prim.setPivot( pivot );
}

// Gives the `deforming` followers among `moves`, posed by writeMoves, their source piece's geometry in `src`. Those
// whose name the source has more than once, or that it packs as another primitive type, keep their own, and their
// pieces' numbers are added to `shared` or `mismatched`.
void writeFollowerShapes( GU_Detail* gdp, const GU_Detail* src, const std::vector<FollowerMove>& moves,
						  std::vector<int>& shared, std::vector<int>& mismatched )
{
	bool wrote = false;
	for ( const FollowerMove& mv : moves )
	{
		if ( !mv.follower->takesShape )
			continue;
		const PackedInfo to = getPackedInfo( gdp, mv.follower->off );
		const PackedInfo from = getPackedInfo( src, mv.piece->point );
		if ( !to.prim || !from.prim )
			continue;
		if ( mv.piece->sourceShared )
		{
			shared.push_back( mv.follower->piece );
			continue;
		}
		if ( to.prim->getTypeId() != from.prim->getTypeId() )
		{
			mismatched.push_back( mv.follower->piece );
			continue;
		}
		takeShape( *static_cast<GU_PrimPacked*>( gdp->getPrimitive( to.primOff ) ), *from.prim );
		wrote = true;
	}
	if ( wrote )
		gdp->getPrimitiveList().bumpDataId();
}

// How many distinct numbers `v` holds (it is sorted).
int distinctCount( std::vector<int>& v )
{
	std::sort( v.begin(), v.end() );
	return static_cast<int>( std::unique( v.begin(), v.end() ) - v.begin() );
}

// A deforming piece as written, for its body's mirror.
struct Deformed
{
	int64_t id;		   // its body id, as the sync gives it
	float rest[4];	   // the rotation of its new restxform
	double restPos[3]; // and where its origin is at rest
	// Read for the first time while its source moved: its point and the pose its body had before the write, for
	// startSourceVelocities (as a follower's).
	bool started;
	GA_Offset off;
	Box3DSourcePose before;
};

// Gives each of `deforms` its source piece's geometry in `src` (through `xf`), as RBD Bullet Solver does for
// `deforming`: the packed geometry and pivot are the source's, `restxform` and `pivot` its transform and place now, and
// the piece keeps the motion it has made since rest. `orient`, `pscale` and `scale` stay, applied to the new transform.
// One that was following (kSourceFollowed) has made no motion: it is put where its source is. One that stopped
// following earlier (kSourceReleased) stays where it is, its `orient` taken against the new rest. The pieces whose
// name is not unique, or whose source is packed as another type, are left as they were and marked
// kSourceRefusedName, and their numbers added to `shared` or `mismatched`.
std::vector<Deformed> writeDeforms( GU_Detail* gdp, const GU_Detail* src, const UT_Matrix4D& xf,
									const std::vector<FollowerMove>& deforms, std::vector<int>& shared,
									std::vector<int>& mismatched )
{
	std::vector<Deformed> done;
	const GA_RWHandleV3D pos( gdp->getP() );
	GA_RWHandleM4 restxform( gdp, GA_ATTRIB_POINT, "restxform" );
	GA_RWHandleV3D pivot( gdp, GA_ATTRIB_POINT, "pivot" );
	GA_RWHandleQ orient( gdp, GA_ATTRIB_POINT, "orient" );
	GA_RWHandleF pscale( gdp, GA_ATTRIB_POINT, "pscale" );
	GA_RWHandleV3 scale( gdp, GA_ATTRIB_POINT, "scale" );
	const GA_ROHandleI id( gdp, GA_ATTRIB_POINT, "id" );
	const GA_ROHandleI active( gdp, GA_ATTRIB_POINT, "active" ); // none: active
	if ( !pos.isValid() || !restxform.isValid() )
		return done;
	GA_RWHandleI state( gdp, GA_ATTRIB_POINT, kSourceStateName );
	for ( const FollowerMove& mv : deforms )
		if ( mv.piece->moved && !state.isValid() )
			state = sourceStateOf( gdp );
	GA_RWHandleI refused( gdp, GA_ATTRIB_POINT, kSourceRefusedName );
	GA_RWHandleM4 startRest( gdp, GA_ATTRIB_POINT, kStartRestName );
	if ( !startRest.isValid() )
		startRest = GA_RWHandleM4( gdp->addFloatTuple( GA_ATTRIB_POINT, kStartRestName, 16, GA_Defaults( 0.0 ) ) );
	bool anyReleased = false, wroteState = false, wroteRefused = false, wroteStart = false;
	const auto markRefused = [&]( GA_Offset off, int value ) {
		if ( !refused.isValid() && value )
			refused = GA_RWHandleI( gdp->addIntTuple( GA_ATTRIB_POINT, kSourceRefusedName, 1, GA_Defaults( 0 ) ) );
		if ( !refused.isValid() || refused.get( off ) == value )
			return;
		refused.set( off, value );
		wroteRefused = true;
	};
	done.reserve( deforms.size() );
	for ( const FollowerMove& mv : deforms )
	{
		const GA_Offset off = mv.follower->off;
		const PackedInfo to = getPackedInfo( gdp, off );
		const PackedInfo from = getPackedInfo( src, mv.piece->point );
		if ( !to.prim || !from.prim )
			continue;
		const bool sharedName = mv.follower->shared || mv.piece->sourceShared;
		if ( sharedName || to.prim->getTypeId() != from.prim->getTypeId() )
		{
			( sharedName ? shared : mismatched ).push_back( mv.follower->piece );
			markRefused( off, 1 );
			continue;
		}
		markRefused( off, 0 );
		GU_PrimPacked& prim = *static_cast<GU_PrimPacked*>( gdp->getPrimitive( to.primOff ) );
		const Box3DSourcePose& pose = mv.piece->pose;

		Deformed d{};
		d.started = mv.piece->fresh && mv.piece->moved;
		d.off = off;
		if ( d.started )
		{
			const UT_Vector3D p = pos.get( off );
			for ( int i = 0; i < 3; ++i )
				d.before.pos[i] = p( i );
			float rest[4] = { 0.0f, 0.0f, 0.0f, 1.0f }, since[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
			restRotation( restxform.get( off ), rest );
			if ( orient.isValid() )
			{
				const UT_QuaternionF q = orient.get( off );
				since[0] = q.x();
				since[1] = q.y();
				since[2] = q.z();
				since[3] = q.w();
				b3dop::sanitizeQuat( since );
			}
			box3dRestToAbsolute( rest, since, d.before.rot );
		}

		UT_Matrix4D full;
		for ( unsigned r = 0; r < 4; ++r )
			for ( unsigned c = 0; c < 4; ++c )
				full( r, c ) = from.m4[r * 4 + c];
		full *= xf;

		// What a follower's write left on the point is the source's, which the new rest holds.
		const int was = state.isValid() ? state.get( off ) : 0;
		const bool released = was == kSourceFollowed;
		const bool keptPlace = was == kSourceReleased;
		if ( released || keptPlace )
		{
			anyReleased = true;
			if ( orient.isValid() )
			{
				float turned[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
				float oldRest[4], newRest[4];
				if ( keptPlace && restRotation( restxform.get( off ), oldRest ) &&
					 restRotation( UT_Matrix4F( full ), newRest ) )
				{
					const UT_QuaternionF q = orient.get( off );
					float old[4] = { q.x(), q.y(), q.z(), q.w() };
					b3dop::sanitizeQuat( old );
					float absolute[4];
					box3dRestToAbsolute( oldRest, old, absolute );
					box3dAbsoluteToRest( newRest, absolute, turned );
				}
				orient.set( off, UT_QuaternionF( turned[0], turned[1], turned[2], turned[3] ) );
			}
			if ( pscale.isValid() )
				pscale.set( off, 1.0f );
			if ( scale.isValid() )
				scale.set( off, UT_Vector3( 1.0f, 1.0f, 1.0f ) );
		}
		if ( state.isValid() && ( released || keptPlace || mv.piece->moved ) )
		{
			// Of one that stayed in place, `moved` is against the pose read back when it followed. An active one is
			// not marked: made inactive later, it is static.
			const bool inactive = active.isValid() && active.get( off ) == 0;
			state.set( off, mv.piece->moved && !keptPlace && inactive ? kSourceDeformMoved : 0 );
			wroteState = true;
		}

		UT_Vector3D factor( 1.0, 1.0, 1.0 );
		if ( scale.isValid() )
			factor = UT_Vector3D( scale.get( off ) );
		if ( pscale.isValid() )
			factor *= static_cast<double>( pscale.get( off ) );
		float since[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
		if ( orient.isValid() )
		{
			const UT_QuaternionF q = orient.get( off );
			since[0] = q.x();
			since[1] = q.y();
			since[2] = q.z();
			since[3] = q.w();
		}
		b3dop::sanitizeQuat( since );
		const double ones[3] = { 1.0, 1.0, 1.0 };
		double t[9];
		composePackedMatrix( since, ones, t );
		const UT_Matrix3D turn( t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7], t[8] );

		// P moves by what the rest position did, scaled and turned as the piece is.
		UT_Vector3D before;
		if ( pivot.isValid() )
			before = pivot.get( off );
		else
		{
			UT_Vector3 pv( 0, 0, 0 );
			to.prim->getPivot( pv );
			before = UT_Vector3D( pv );
			before *= UT_Matrix4D( restxform.get( off ) );
		}
		UT_Vector3D move = box3dVec3D( pose.pos ) - before;
		move *= factor;
		move *= turn;
		if ( !keptPlace )
			pos.set( off, released ? box3dVec3D( pose.pos ) : pos.get( off ) + move );

		if ( startRest.isValid() && startRest.get( off ) == UT_Matrix4F( 0.0f ) )
		{
			UT_Matrix4F start = restxform.get( off );
			for ( unsigned c = 0; c < 3; ++c )
				start( 3, c ) = static_cast<float>( before( c ) );
			startRest.set( off, start );
			wroteStart = true;
		}
		restxform.set( off, UT_Matrix4F( full ) );
		if ( pivot.isValid() )
			pivot.set( off, box3dVec3D( pose.pos ) );

		UT_Matrix3D linear( full );
		for ( unsigned r = 0; r < 3; ++r )
			for ( unsigned c = 0; c < 3; ++c )
				linear( r, c ) *= factor( c );
		linear *= turn;
		takeShape( prim, *from.prim );
		double m3[9];
		for ( unsigned r = 0; r < 3; ++r )
			for ( unsigned c = 0; c < 3; ++c )
				m3[r * 3 + c] = linear( r, c );
		setLocal3( prim, m3 );

		d.id = id.isValid() ? static_cast<int64_t>( id.get( off ) ) : static_cast<int64_t>( gdp->pointIndex( off ) );
		restRotation( UT_Matrix4F( full ), d.rest );
		b3dop::copy3( d.restPos, pose.pos );
		done.push_back( d );
	}
	if ( anyReleased )
		for ( GA_Attribute* attr : { orient.getAttribute(), pscale.getAttribute(), scale.getAttribute() } )
			if ( attr )
				attr->bumpDataId();
	if ( wroteState )
		state.getAttribute()->bumpDataId();
	if ( wroteRefused )
		refused.getAttribute()->bumpDataId();
	if ( wroteStart )
		startRest.getAttribute()->bumpDataId();
	if ( !done.empty() )
	{
		pos.getAttribute()->bumpDataId();
		restxform.getAttribute()->bumpDataId();
		if ( pivot.isValid() )
			pivot.getAttribute()->bumpDataId();
		gdp->getPrimitiveList().bumpDataId();
	}
	return done;
}

// The bodies of the pieces just deformed take their new rest (the write-back writes `orient` against it). Found by
// body id: before the sync, a mirror's point offset is last step's.
void updateDeformedBodies( Box3DSharedState& st, int objectId, const std::vector<Deformed>& done )
{
	for ( const Deformed& d : done )
	{
		Box3DBodyMirror* e = st.mirror.find( b3dop::makeBodyKey( objectId, d.id ) );
		if ( !e )
			continue; // not made yet: the sync gives it the new rest
		b3dop::copy4( e->restRot, d.rest );
		b3dop::copy3( e->restPos, d.restPos );
	}
}

// Keeps on the points which of them are `animated` from the start, for the day they are made active.
void markAnimatedFromStart( GU_Detail* gdp, const std::vector<Box3DSourceFollower>& followers )
{
	if ( !gdp->findPointAttribute( kWasAnimatedName ) )
		gdp->addIntTuple( GA_ATTRIB_POINT, kWasAnimatedName, 1, GA_Defaults( 0 ) );
	GA_RWHandleI mark( gdp, GA_ATTRIB_POINT, kWasAnimatedName );
	if ( !mark.isValid() )
		return;
	for ( const Box3DSourceFollower& f : followers )
		mark.set( f.off, kAnimatedFromStart );
	mark.getAttribute()->bumpDataId();
}

// The points made active that were `animated` from the start.
std::vector<GA_Offset> findLaunches( const GU_Detail* gdp, const GA_ROHandleI& active )
{
	std::vector<GA_Offset> launches;
	const GA_ROHandleI mark( gdp, GA_ATTRIB_POINT, kWasAnimatedName );
	if ( !mark.isValid() || !active.isValid() )
		return launches;
	GA_Offset off;
	GA_FOR_ALL_PTOFF( gdp, off )
	{
		if ( mark.get( off ) == kAnimatedFromStart && active.get( off ) != 0 )
			launches.push_back( off );
	}
	return launches;
}

// The points marked kSourceFollowed that neither follow nor deform now.
std::vector<GA_Offset> findReleases( const GU_Detail* gdp, const GA_ROHandleI& active, const GA_ROHandleI& animated,
									 const GA_ROHandleI& deforming, bool allKinematic )
{
	std::vector<GA_Offset> releases;
	const GA_ROHandleI state( gdp, GA_ATTRIB_POINT, kSourceStateName );
	if ( !state.isValid() )
		return releases;
	GA_Offset off;
	GA_FOR_ALL_PTOFF( gdp, off )
	{
		if ( state.get( off ) == kSourceFollowed && !pointFollows( off, active, animated, allKinematic ) &&
			 !pointDeforms( off, animated, deforming ) )
			releases.push_back( off );
	}
	return releases;
}

void markReleased( GU_Detail* gdp, const std::vector<GA_Offset>& releases )
{
	GA_RWHandleI state( gdp, GA_ATTRIB_POINT, kSourceStateName );
	if ( !state.isValid() )
		return;
	for ( const GA_Offset off : releases )
		state.set( off, kSourceReleased );
	state.getAttribute()->bumpDataId();
}

// Gives each of `launches` the `v` and `w` its piece has in `sop` at global time `t`, each where the SOP has it, as
// RBD Bullet Solver does: over what the point holds, a velocity set inside the solver too. Without one, the piece
// keeps the velocity its animation gave it. Only the first time: the mark is cleared.
void writeLaunches( GU_Detail* gdp, const std::vector<GA_Offset>& launches, SOP_Node& sop, double t, bool useTransform )
{
	GA_RWHandleI mark( gdp, GA_ATTRIB_POINT, kWasAnimatedName );
	if ( !mark.isValid() )
		return;
	for ( const GA_Offset off : launches )
		mark.set( off, 0 );
	mark.getAttribute()->bumpDataId();

	OP_Context context( t );
	const GU_Detail* src = sop.getCookedGeo( context );
	if ( !src )
		return;
	const GA_ROHandleS names( gdp, GA_ATTRIB_POINT, "name" );
	const GA_ROHandleS sourceNames( src, GA_ATTRIB_POINT, "name" );
	if ( !names.isValid() || !sourceNames.isValid() )
		return;
	UT_StringMap<GA_Offset> sourcePoints;
	GA_Offset off;
	GA_FOR_ALL_PTOFF( src, off )
	{
		sourcePoints[sourceNames.get( off )] = off;
	}
	UT_Matrix4D xf( 1.0 );
	if ( useTransform && sop.getCreator() )
		sop.getCreator()->getWorldTransform( xf, context );
	const UT_Matrix3D linear( xf ); // for `v`
	// `w` only turns with the object, without its scale or shear. A mirror, split off as a z flip before the rotation
	// (splitPackedMatrix), also reverses a spin about x or y.
	double m3[9], turn[9];
	for ( unsigned r = 0; r < 3; ++r )
		for ( unsigned c = 0; c < 3; ++c )
			m3[r * 3 + c] = linear( r, c );
	float q[4];
	double scale[3];
	splitPackedMatrix( m3, q, scale );
	const double ones[3] = { 1.0, 1.0, 1.0 };
	composePackedMatrix( q, ones, turn );
	if ( linear.determinant() < 0.0 )
		for ( int i = 0; i < 6; ++i )
			turn[i] = -turn[i];
	const UT_Matrix3D spin( turn[0], turn[1], turn[2], turn[3], turn[4], turn[5], turn[6], turn[7], turn[8] );

	for ( const char* attrib : { "v", "w" } )
	{
		const GA_ROHandleV3 from( src, GA_ATTRIB_POINT, attrib );
		GA_RWHandleV3 to( gdp, GA_ATTRIB_POINT, attrib );
		if ( !from.isValid() || !to.isValid() )
			continue;
		for ( const GA_Offset point : launches )
		{
			const auto it = sourcePoints.find( names.get( point ) );
			if ( it == sourcePoints.end() )
				continue;
			UT_Vector3D value( from.get( it->second ) );
			value *= attrib[0] == 'w' ? spin : linear;
			if ( b3dop::finite3( value.data() ) )
				to.set( point, UT_Vector3( value ) );
		}
		to.getAttribute()->bumpDataId();
	}
}

// The markers the followers and deforming points depend on, so an unchanged object is not walked. Not P, `orient` or
// the primitive list: they change every step (the solver writes them, and followSourceSops the packed transforms).
uint64_t followersKeyOf( const GU_Detail* gdp, const GA_ROHandleS& names, const GA_ROHandleI& active,
						 const GA_ROHandleI& animated, const GA_ROHandleI& deforming, const GA_ROHandleM4& restxform,
						 bool allKinematic )
{
	uint64_t key = b3dop::kHashSeed;
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPoints() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPointOffsets() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( names.getAttribute()->getDataId() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( restxform.getAttribute()->getDataId() ) );
	for ( const GA_ROHandleI* flag : { &active, &animated, &deforming } )
		key =
			b3dop::mixHash( key, flag->isValid() ? static_cast<uint64_t>( flag->getAttribute()->getDataId() ) : ~0ull );
	return b3dop::mixHash( key, allKinematic ? 1 : 2 );
}

// Whether the object's geometry is read whole from its SOP this step: the Box3D Packed Object keeps `reimported` in
// the SourceObject data.
bool isReimported( const SIM_Object& obj )
{
	const SIM_Data* source = obj.getConstNamedSubData( kSourceDataName );
	fpreal64 value = 0.0;
	return source && box3dDataOption( *source, box3dDataOptions( *source ), "reimported", value ) && value != 0.0;
}

// The points' `deforming`, to take their source's geometry by. None on geometry read whole every step, which has it
// already.
GA_ROHandleI deformingToFollow( const SIM_Object& obj, const GU_Detail* gdp )
{
	if ( isReimported( obj ) )
		return GA_ROHandleI();
	return GA_ROHandleI( gdp, GA_ATTRIB_POINT, "deforming" );
}

bool isAllKinematic( const SIM_Object& obj )
{
	const SIM_Box3DData* dataNode = SIM_DATA_GETCONST( obj, kBox3DDataName, SIM_Box3DData );
	return dataNode && static_cast<int>( dataNode->getBodyType() ) == 1;
}

} // namespace

void recordFollowersKeyAfterWrites( Box3DSharedState& st, const SIM_Object& obj, const GU_Detail* gdp )
{
	const auto it = st.sources.caches.find( obj.getObjectId() );
	if ( it == st.sources.caches.end() || !it->second.followersKnown )
		return;
	const GA_ROHandleS names( gdp, GA_ATTRIB_POINT, "name" );
	const GA_ROHandleI active( gdp, GA_ATTRIB_POINT, "active" );
	const GA_ROHandleI animated( gdp, GA_ATTRIB_POINT, "animated" );
	const GA_ROHandleI deforming = deformingToFollow( obj, gdp );
	const GA_ROHandleM4 restxform( gdp, GA_ATTRIB_POINT, "restxform" );
	Box3DSourceCache& cache = it->second;
	if ( !names.isValid() || !restxform.isValid() ||
		 cache.followersPoints != static_cast<size_t>( gdp->getNumPoints() ) ||
		 cache.followersOffsets != static_cast<size_t>( gdp->getNumPointOffsets() ) )
		return; // points were deleted: the old key stays, so the followers are found again
	cache.followersKey = followersKeyOf( gdp, names, active, animated, deforming, restxform, isAllKinematic( obj ) );
}

void forgetFollowers( Box3DSharedState& st, int objectId )
{
	const auto it = st.sources.caches.find( objectId );
	if ( it != st.sources.caches.end() )
		it->second.followersKnown = false;
}

void followSourceSops( Box3DSharedState& st, SIM_ObjectArray& objects, double now, double dt, const SIM_Solver* solver )
{
	FoundSops found;
	st.sources.starts.clear();
	for ( int i = 0; i < objects.entries(); ++i )
	{
		SIM_Object& obj = *objects( i );
		bool useTransform = false;
		SOP_Node* sop = findSourceSop( obj, found, useTransform );
		if ( !sop )
			continue;

		bool allKinematic = false;
		Box3DSourceCache* cacheOf = nullptr;
		std::vector<GA_Offset> launches; // pieces just made active: they change `active`, so only a new walk finds them
		std::vector<GA_Offset> releases; // and those that stopped following without deforming
		bool walked = false;			 // the followers were found again this step
		{
			const SIM_Geometry* geo = SIM_DATA_GETCONST( obj, SIM_GEOMETRY_DATANAME, SIM_Geometry );
			if ( !geo )
				continue;
			SIM_GeometryAutoReadLock lock( geo );
			const GU_Detail* gdp = lock.getGdp();
			// Packed pieces have a `restxform`: an RBD Object's geometry is passed over here.
			if ( !gdp || !gdp->findPointAttribute( "restxform" ) )
				continue;
			GA_ROHandleS names( gdp, GA_ATTRIB_POINT, "name" );
			GA_ROHandleI active( gdp, GA_ATTRIB_POINT, "active" );
			GA_ROHandleI animated( gdp, GA_ATTRIB_POINT, "animated" );
			const GA_ROHandleI deforming = deformingToFollow( obj, gdp );
			GA_ROHandleM4 restxform( gdp, GA_ATTRIB_POINT, "restxform" );
			GA_ROHandleQ orient( gdp, GA_ATTRIB_POINT, "orient" );
			if ( !names.isValid() || !restxform.isValid() || !orient.isValid() )
				continue;
			// The pieces that move: inactive ones with `animated`, or all of a Kinematic Box3D Data; and the
			// `deforming` ones.
			allKinematic = isAllKinematic( obj );
			if ( !allKinematic && ( !animated.isValid() || !active.isValid() ) && !deforming.isValid() &&
				 !gdp->findPointAttribute( kSourceStateName ) )
				continue;
			cacheOf = &st.sources.caches[obj.getObjectId()];
			Box3DSourceCache& cache = *cacheOf;
			const uint64_t key = followersKeyOf( gdp, names, active, animated, deforming, restxform, allKinematic );
			if ( !cache.followersKnown || cache.followersKey != key )
			{
				// Only around the walk: an object with nothing to follow (each RBD Object) opens no event.
				UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Animated Objects}/{Finding Pieces" );
				findFollowers( gdp, names, active, animated, deforming, restxform, allKinematic, cache );
				walked = true;
				if ( !allKinematic )
				{
					launches = findLaunches( gdp, active );
					releases = findReleases( gdp, active, animated, deforming, allKinematic );
				}
				cache.followersKey = key;
				cache.followersPoints = static_cast<size_t>( gdp->getNumPoints() );
				cache.followersOffsets = static_cast<size_t>( gdp->getNumPointOffsets() );
				cache.followersKnown = true;
			}
		}
		Box3DSourceCache& cache = *cacheOf;
		if ( cache.followers.empty() && cache.deforming.empty() && launches.empty() && releases.empty() )
			continue;

		// What changed since each piece was last read. Pieces seen for the first
		// time take the SOP a step earlier.
		const SIM_Engine& engine = obj.getEngine();
		{
			UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Animated Objects}/{Reading Source SOPs" );
			std::vector<int> unseen;
			for ( const int p : cache.following )
			{
				Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( p )];
				piece.fresh = !piece.known;
				piece.read = piece.moved = piece.scaled = piece.reshaped = piece.refused = false;
				if ( piece.fresh )
					unseen.push_back( p );
			}
			if ( !unseen.empty() )
				readSourcePoses( *sop, engine.getGlobalTime( SIM_Time( now - dt ) ), useTransform, cache, unseen,
								 []( Box3DSourcePiece& piece, const Box3DSourcePose& pose ) {
									 piece.pose = pose;
									 piece.known = true;
								 } );
			readSourcePoses( *sop, engine.getGlobalTime( SIM_Time( now ) ), useTransform, cache, cache.following,
							 []( Box3DSourcePiece& piece, const Box3DSourcePose& pose ) {
								 piece.moved = piece.known && !samePose( piece.pose, pose );
								 piece.scaled = piece.moved && scalesDiffer( piece.pose.scale, pose.scale );
								 piece.reshaped = piece.known && piece.pose.shape != pose.shape;
								 piece.read = true;
								 piece.before = piece.pose;
								 piece.pose = pose;
								 piece.known = true;
							 } );
		}

		// The points whose piece has a new pose. On the object's first step every
		// piece is written, even one whose source is still, as Bullet's: its packed
		// transform becomes the source's, replacing a `pscale` or `orient` the
		// packed object baked in when it made the piece. Its body is made in the sync after this, already at that
		// pose, so nothing sweeps there. Only then: a state rebuilt later (a
		// reloaded checkpoint) reads every piece for the first time too, and must
		// not undo edits made since (a SOP Solver's). The creation time is the
		// object's, kept through a reload.
		// A piece that has just become `animated` is written too, wherever it is:
		// it goes to its source's pose, as Bullet's. The mark on the points says
		// which those are, so a reload writes none.
		const bool firstStep = now - dt <= static_cast<double>( obj.getCreationTime() ) + 0.5 * dt;
		std::vector<FollowerMove> moves;
		for ( const Box3DSourceFollower& f : cache.followers )
		{
			const Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( f.piece )];
			if ( piece.moved || ( f.takesShape && piece.reshaped ) ||
				 ( piece.read && ( ( firstStep && piece.fresh ) || ( walked && f.joined ) ) ) )
				moves.push_back( { &f, &piece } );
			if ( piece.moved && piece.fresh )
				st.sources.starts.push_back( { obj.getObjectId(), f.off, piece.before, !firstStep } );
		}
		// A `deforming` piece is written only when its source changes, so other edits (a SOP Solver) stand. One read
		// for the first time after the object's first step may have changed before it was: its rest says.
		std::vector<FollowerMove> deforms;
		for ( const Box3DSourceFollower& f : cache.deforming )
		{
			const Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( f.piece )];
			if ( piece.read && ( piece.moved || piece.reshaped || f.released || f.refused ||
								 ( !firstStep && piece.fresh && restIsStale( f, piece.pose ) ) ) )
				deforms.push_back( { &f, &piece } );
		}
		const bool markStart = firstStep && !allKinematic && !cache.followers.empty();
		if ( moves.empty() && deforms.empty() && launches.empty() && releases.empty() && !markStart )
			continue;

		// Open until the write lock is released.
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Animated Objects}/{Writing Poses" );
		// Cooked before the object's geometry is locked (read already, so this is the cached cook).
		const GU_Detail* source = nullptr;
		UT_Matrix4D sourceXform( 1.0 );
		const bool shapes =
			std::any_of( moves.begin(), moves.end(), []( const FollowerMove& mv ) { return mv.follower->takesShape; } );
		if ( !deforms.empty() || shapes )
		{
			OP_Context context( engine.getGlobalTime( SIM_Time( now ) ) );
			source = sop->getCookedGeo( context );
			if ( useTransform && sop->getCreator() )
				sop->getCreator()->getWorldTransform( sourceXform, context );
		}
		SIM_GeometryCopy* geoCopy = box3dWritableGeometry( obj, SIM_GEOMETRY_DATANAME );
		if ( !geoCopy )
			continue;
		SIM_GeometryAutoWriteLock lock( geoCopy );
		if ( !moves.empty() )
			writeMoves( &lock.getGdp(), moves );
		// The pieces not taken, by number: counted once each however many points have them.
		std::vector<int> sharedPieces, mismatchedPieces;
		if ( source && shapes )
			writeFollowerShapes( &lock.getGdp(), source, moves, sharedPieces, mismatchedPieces );
		if ( source && !deforms.empty() )
		{
			std::vector<int> shared, mismatched;
			const std::vector<Deformed> done =
				writeDeforms( &lock.getGdp(), source, sourceXform, deforms, shared, mismatched );
			updateDeformedBodies( st, obj.getObjectId(), done );
			// A kinematic one (kSourceDeformMoved) starts its first step where it was, as a follower does.
			for ( const Deformed& d : done )
				if ( d.started )
					st.sources.starts.push_back( { obj.getObjectId(), d.off, d.before, !firstStep } );
			sharedPieces.insert( sharedPieces.end(), shared.begin(), shared.end() );
			mismatchedPieces.insert( mismatchedPieces.end(), mismatched.begin(), mismatched.end() );
			// Not taken: read as changed again next step, so it is retried and reported.
			shared.insert( shared.end(), mismatched.begin(), mismatched.end() );
			for ( const int p : shared )
			{
				Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( p )];
				// A follower of the same name has taken the new pose.
				if ( !piece.follows )
					piece.pose = piece.before;
				piece.read = false;
				piece.refused = true;
			}
			// Written: no longer `released` or `refused`. A refused one is tried again even if the source stands still.
			for ( Box3DSourceFollower& f : cache.deforming )
			{
				const Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( f.piece )];
				if ( piece.read )
					f.released = f.refused = false;
				else if ( piece.refused )
					f.refused = true;
			}
		}
		st.diagnostics.add( Warning::SourceSharedName, distinctCount( sharedPieces ) );
		st.diagnostics.add( Warning::SourceTypeMismatch, distinctCount( mismatchedPieces ) );
		if ( !releases.empty() )
			markReleased( &lock.getGdp(), releases );
		if ( markStart )
			markAnimatedFromStart( &lock.getGdp(), cache.followers );
		if ( !launches.empty() )
			writeLaunches( &lock.getGdp(), launches, *sop, engine.getGlobalTime( SIM_Time( now ) ), useTransform );
		// The write renews the ids the followers' key holds: it is recorded again at the end of the step.
		noteOwnWrite( st, obj );
	}
}

namespace
{

// Calls f( the object's sync record, the body, its start ) for each of `st.sources.starts` whose body can be moved
// back.
template <class F> void forSourceStarts( Box3DSharedState& st, const F& f )
{
	std::unordered_map<GA_Offset, const Box3DSourceStart*> starts;
	const std::vector<Box3DSourceStart>& all = st.sources.starts;
	for ( size_t begin = 0, end = 0; begin < all.size(); begin = end )
	{
		starts.clear();
		for ( end = begin; end < all.size() && all[end].objectId == all[begin].objectId; ++end )
			starts.emplace( all[end].off, &all[end] );
		const auto os = st.objectSync.find( all[begin].objectId );
		if ( os == st.objectSync.end() || os->second.visited != st.syncStamp )
			continue;
		for ( Box3DBodyMirror* e : os->second.bodies )
		{
			// A driven body already has its target: one that existed before this step.
			if ( !e->handle || !e->animated || e->driven || e->type != b3dop::BodySettings::Type::Kinematic )
				continue;
			// Box3D ignores a disabled body's target, and a sleeping one's slow target: moved back, it would stay
			// there.
			if ( !st.world.isAwake( e->handle ) )
				continue;
			const auto it = starts.find( static_cast<GA_Offset>( e->pointOff ) );
			if ( it != starts.end() )
				f( os->second, *e, *it->second );
		}
	}
}

} // namespace

void placeSourceStarts( Box3DSharedState& st )
{
	// Only a world made this step: its joints are still to be made, from anchors written where the bodies were before
	// the step. Pieces added to a running world have their anchors where they are now.
	if ( !( st.options.stepDt > 0.0f ) || st.syncStamp != 1 )
		return;
	forSourceStarts( st, [&]( auto&, Box3DBodyMirror& e, const Box3DSourceStart& start ) {
		if ( start.resumed )
			st.world.setTransform( e.handle, start.before.pos, start.before.rot );
	} );
}

void startSourceVelocities( Box3DSharedState& st )
{
	bool moved = false;
	if ( st.options.stepDt > 0.0f )
		forSourceStarts( st, [&]( auto& os, Box3DBodyMirror& e, const Box3DSourceStart& start ) {
			st.world.setTransform( e.handle, start.before.pos, start.before.rot );
			st.world.setTargetTransform( e.handle, e.pos, e.rot, st.options.stepDt );
			e.driven = true;
			os.anyDriven = true;
			os.canSkip = false; // the next scan clears the velocity
			moved = true;
		} );
	st.sources.starts.clear();
	if ( moved )
		restartHeldCompounds( st );
}

} // namespace box3dsolver
