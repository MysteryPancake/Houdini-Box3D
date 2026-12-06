// Box3DSourceSync.cpp
//
// Animated bodies follow their source SOP, as RBD Bullet Solver's "Updating
// Animated and Deforming Objects". An object made by the Box3D Packed Object
// (or RBD Packed Object) carries SourceObject data whose `objpath` is the SOP
// it was made from. Before the sync, each kinematic body (a point with
// `animated`, or every point of a Kinematic Box3D Data) is moved to the pose
// its piece has in that SOP at the step's end time: P and `orient` are written
// onto the Geometry the way an edit would be, and the sync turns the change
// into a kinematic target; the packed transform turns with it, so the piece is
// drawn as posed. Pieces are matched by their `name`.
#include "sync/Box3DSolverInternal.h"

#include <GA/GA_Handle.h>
#include <GU/GU_Detail.h>
#include <GU/GU_PrimPacked.h>
#include <OP/OP_Context.h>
#include <OP/OP_Director.h>
#include <OP/OP_Node.h>
#include <SOP/SOP_Node.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_StringMap.h>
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

// Lists the points of the object that follow, and their pieces. Only the names that changed are looked up.
void findFollowers( const GU_Detail* gdp, const GA_ROHandleS& names, const GA_ROHandleI& animated,
					const GA_ROHandleM4& restxform, bool allKinematic, Box3DSourceCache& cache )
{
	refreshNames( gdp, names, cache.names );
	const size_t n = cache.names.size();
	std::vector<Box3DSourceFollower>& followers = cache.followers;
	followers.resize( n );
	parallelForEach(
		n,
		[&]( size_t i ) {
			Box3DSourceFollower& f = followers[i];
			const GA_Offset off = gdp->pointOffset( static_cast<GA_Index>( i ) );
			f.off = GA_INVALID_OFFSET; // does not follow
			if ( !allKinematic && animated.get( off ) == 0 )
				return;
			const UT_Matrix4F rx = restxform.get( off );
			if ( !restRotation( rx, f.rest ) )
				return;
			for ( unsigned r = 0; r < 3; ++r )
				f.restScale[r] = std::sqrt( static_cast<double>( rx( r, 0 ) ) * rx( r, 0 ) +
											static_cast<double>( rx( r, 1 ) ) * rx( r, 1 ) +
											static_cast<double>( rx( r, 2 ) ) * rx( r, 2 ) );
			f.off = off;
		},
		minParallelPoints(), kCheapGrain );

	for ( const int p : cache.following )
		cache.pieces[static_cast<size_t>( p )].follows = false;
	cache.following.clear();
	size_t kept = 0;
	for ( size_t i = 0; i < n; ++i )
	{
		if ( followers[i].off == GA_INVALID_OFFSET )
			continue;
		Box3DSourceName& named = cache.names[i];
		if ( named.piece < 0 )
		{
			const auto added = cache.numbers.emplace( named.name, static_cast<int>( cache.pieces.size() ) );
			if ( added.second )
				cache.pieces.emplace_back();
			named.piece = added.first->second;
		}
		Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( named.piece )];
		if ( !piece.follows )
			cache.following.push_back( named.piece );
		piece.follows = true;
		followers[kept] = followers[i];
		followers[kept++].piece = named.piece;
	}
	followers.resize( kept );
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
		if ( named.piece >= 0 )
			cache.pieces[static_cast<size_t>( named.piece )].point = src->pointOffset( static_cast<GA_Index>( i ) );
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
	parallelForEach(
		wanted.size(),
		[&]( size_t i ) {
			Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( wanted[i] )];
			Box3DSourcePose pose;
			if ( piece.point != GA_INVALID_OFFSET &&
				 sourcePose( src, piece.point, xf, pose.pos, pose.rot, pose.scale ) )
				f( piece, pose );
		},
		minParallelPoints(), kCheapGrain );
}

// A follower whose piece has a new pose.
struct FollowerMove
{
	const Box3DSourceFollower* follower;
	const Box3DSourcePiece* piece;
};

// Writes the moved followers into the object's (locked, writable) geometry.
void writeMoves( GU_Detail* gdp, const std::vector<FollowerMove>& moves )
{
	const GA_RWHandleQ orient( gdp, GA_ATTRIB_POINT, "orient" );
	const GA_RWHandleV3D pos( gdp->getP() );
	if ( !orient.isValid() || !pos.isValid() )
		return;
	// `scale` on the points, as RBD Bullet Solver writes it: the piece's scale
	// against its rest, which Transform Pieces applies to the piece. Only when
	// the source's own scale changed (the first time, it is added at 1 on every point).
	GA_RWHandleV3 scaleAttr( gdp, GA_ATTRIB_POINT, "scale" );
	bool anyScaled = false;
	for ( const FollowerMove& mv : moves )
		anyScaled = anyScaled || ( mv.piece->scaled && getPackedInfo( gdp, mv.follower->off ).prim );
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

	const std::array<GA_Attribute*, 5> written = { pos.getAttribute(), orient.getAttribute(),
												   resetPscale ? pscale.getAttribute() : nullptr,
												   anyScaled ? scaleAttr.getAttribute() : nullptr, nullptr };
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
			if ( !pk.prim )
				return;
			double m3[9];
			composePackedMatrix( pose.rot, scalesDiffer( pk.scale, pose.scale ) ? pose.scale : pk.scale, m3 );
			b3dop::keepMirror( pk.m3, m3 );
			setLocal3( *static_cast<GU_PrimPacked*>( gdp->getPrimitive( pk.primOff ) ), m3 );
			wrotePacked.store( true, std::memory_order_relaxed );
			if ( anyScaled && moves[i].piece->scaled )
				scaleAttr.set( f.off, UT_Vector3( static_cast<float>( pose.scale[0] / f.restScale[0] ),
												  static_cast<float>( pose.scale[1] / f.restScale[1] ),
												  static_cast<float>( pose.scale[2] / f.restScale[2] ) ) );
		},
		minParallelWrite(), kCheapGrain );
	for ( GA_Attribute* attr : written )
		if ( attr )
			attr->bumpDataId();
	if ( wrotePacked.load() )
		gdp->getPrimitiveList().bumpDataId();
}

// The markers the followers depend on, so an unchanged object is not walked. Not P, `orient` or the primitive list:
// they change every step (the solver writes them, and followSourceSops the packed transforms).
uint64_t followersKeyOf( const GU_Detail* gdp, const GA_ROHandleS& names, const GA_ROHandleI& animated,
						 const GA_ROHandleM4& restxform, bool allKinematic )
{
	uint64_t key = b3dop::kHashSeed;
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPoints() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( gdp->getNumPointOffsets() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( names.getAttribute()->getDataId() ) );
	key = b3dop::mixHash( key, static_cast<uint64_t>( restxform.getAttribute()->getDataId() ) );
	key = b3dop::mixHash( key,
						  animated.isValid() ? static_cast<uint64_t>( animated.getAttribute()->getDataId() ) : ~0ull );
	return b3dop::mixHash( key, allKinematic ? 1 : 2 );
}

bool isAllKinematic( const SIM_Object& obj )
{
	const SIM_Box3DData* dataNode = SIM_DATA_GETCONST( obj, kBox3DDataName, SIM_Box3DData );
	return dataNode && static_cast<int>( dataNode->getBodyType() ) == 1;
}

} // namespace

void recordFollowersKeyAfterWrites( Box3DSharedState& st, const SIM_Object& obj, const GU_Detail* gdp )
{
	const auto it = st.sourceCaches.find( obj.getObjectId() );
	if ( it == st.sourceCaches.end() || !it->second.followersKnown )
		return;
	const GA_ROHandleS names( gdp, GA_ATTRIB_POINT, "name" );
	const GA_ROHandleI animated( gdp, GA_ATTRIB_POINT, "animated" );
	const GA_ROHandleM4 restxform( gdp, GA_ATTRIB_POINT, "restxform" );
	Box3DSourceCache& cache = it->second;
	if ( !names.isValid() || !restxform.isValid() ||
		 cache.followersPoints != static_cast<size_t>( gdp->getNumPoints() ) ||
		 cache.followersOffsets != static_cast<size_t>( gdp->getNumPointOffsets() ) )
		return; // points were deleted: the old key stays, so the followers are found again
	cache.followersKey = followersKeyOf( gdp, names, animated, restxform, isAllKinematic( obj ) );
}

void forgetFollowers( Box3DSharedState& st, int objectId )
{
	const auto it = st.sourceCaches.find( objectId );
	if ( it != st.sourceCaches.end() )
		it->second.followersKnown = false;
}

void followSourceSops( Box3DSharedState& st, SIM_ObjectArray& objects, double now, double dt, const SIM_Solver* solver )
{
	FoundSops found;
	for ( int i = 0; i < objects.entries(); ++i )
	{
		SIM_Object& obj = *objects( i );
		bool useTransform = false;
		SOP_Node* sop = findSourceSop( obj, found, useTransform );
		if ( !sop )
			continue;

		bool allKinematic = false;
		Box3DSourceCache* cacheOf = nullptr;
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
			GA_ROHandleI animated( gdp, GA_ATTRIB_POINT, "animated" );
			GA_ROHandleM4 restxform( gdp, GA_ATTRIB_POINT, "restxform" );
			GA_ROHandleQ orient( gdp, GA_ATTRIB_POINT, "orient" );
			if ( !names.isValid() || !restxform.isValid() || !orient.isValid() )
				continue;
			// The pieces that move: with `animated`, or all of a Kinematic Box3D Data.
			allKinematic = isAllKinematic( obj );
			if ( !allKinematic && !animated.isValid() )
				continue;
			cacheOf = &st.sourceCaches[obj.getObjectId()];
			Box3DSourceCache& cache = *cacheOf;
			const uint64_t key = followersKeyOf( gdp, names, animated, restxform, allKinematic );
			if ( !cache.followersKnown || cache.followersKey != key )
			{
				// Only around the walk: an object with nothing to follow (each RBD Object) opens no event.
				UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Animated Objects}/{Finding Pieces" );
				findFollowers( gdp, names, animated, restxform, allKinematic, cache );
				cache.followersKey = key;
				cache.followersPoints = static_cast<size_t>( gdp->getNumPoints() );
				cache.followersOffsets = static_cast<size_t>( gdp->getNumPointOffsets() );
				cache.followersKnown = true;
			}
		}
		Box3DSourceCache& cache = *cacheOf;
		if ( cache.followers.empty() )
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
				piece.read = piece.moved = piece.scaled = false;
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
								 piece.read = true;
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
		const bool firstStep = now - dt <= static_cast<double>( obj.getCreationTime() ) + 0.5 * dt;
		std::vector<FollowerMove> moves;
		for ( const Box3DSourceFollower& f : cache.followers )
		{
			const Box3DSourcePiece& piece = cache.pieces[static_cast<size_t>( f.piece )];
			if ( piece.moved || ( firstStep && piece.fresh && piece.read ) )
				moves.push_back( { &f, &piece } );
		}
		if ( moves.empty() )
			continue;

		// Open until the write lock is released.
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Animated Objects}/{Writing Poses" );
		SIM_GeometryCopy* geoCopy = box3dWritableGeometry( obj, SIM_GEOMETRY_DATANAME );
		if ( !geoCopy )
			continue;
		SIM_GeometryAutoWriteLock lock( geoCopy );
		writeMoves( &lock.getGdp(), moves );
		// The write renews the ids the followers' key holds: it is recorded again at the end of the step.
		noteOwnWrite( st, obj );
	}
}

} // namespace box3dsolver
