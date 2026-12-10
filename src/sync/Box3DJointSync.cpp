// Box3DJointSync.cpp
//
// Constraint networks -> Box3D joints: the pass over a network's primitives
// that makes, updates and removes joints, and `syncJoints`, which also keeps
// the Glue lists.
#include "Box3DJointSync.h"

#include "Box3DHoudiniUtil.h"
#include "Box3DJointNetwork.h"
#include "Box3DJointSyncInternal.h"
#include "Box3DSolverInternal.h"
#include "core/Box3DDebug.h"
#include "dop/SIM_Box3DConRel.h"
#include "dop/SIM_Box3DWorld.h"

#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GA/GA_Primitive.h>
#include <GU/GU_Detail.h>
#include <GU/GU_DetailHandle.h>
#include <GU/GU_PackedFragment.h>
#include <GU/GU_PrimPacked.h>
#include <SIM/SIM_ConstraintNetworkRelationship.h>
#include <SIM/SIM_Geometry.h>
#include <SIM/SIM_GeometryCopy.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <SIM/SIM_Relationship.h>
#include <SIM/SIM_RelationshipArray.h>
#include <SIM/SIM_Utils.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_PerfMonAutoEvent.h>
#include <UT/UT_Quaternion.h>
#include <UT/UT_String.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_Vector3.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace jointsync;

namespace
{

// A driven motor turning its joint faster than this (rad/s) wakes the joint's
// bodies (driveJointMotors); slower, it lets them sleep.
constexpr float kMotorWakeSpeed = 0.01f;

// Steps without a change from outside after which a network's values are no
// longer tracked (Box3DJointNetwork::trackValues): a single edit does not make
// every later write hash the network.
constexpr int kValueQuietSteps = 16;

// What a joint is made from: its type and bodies, plus its frames when they are
// not live (a network that is not written back keeps the authored frames, so a
// change there is an edit).
uint64_t jointSignature( b3dop::JointType type, b3dop::BodyHandle a, b3dop::BodyHandle b, const b3dop::JointFrame& fa,
						 const b3dop::JointFrame& fb, bool withFrames )
{
	using b3dop::mixHash;
	uint64_t h = mixHash( mixHash( mixHash( b3dop::kHashSeed, static_cast<uint64_t>( type ) ), a ), b );
	if ( withFrames )
		for ( const b3dop::JointFrame* f : { &fa, &fb } )
		{
			for ( const double p : f->pos )
				h = b3dop::mixDouble( h, p );
			h = b3dop::hashBytes( h, f->rot, sizeof( f->rot ) );
		}
	return h ? h : 1;
}

// An anchor moved away from what the solver last wrote: edited upstream (q and
// -q are equal).
bool frameEdited( const b3dop::JointFrame& now, const b3dop::JointFrame& wrote )
{
	for ( int k = 0; k < 3; ++k )
		if ( std::fabs( now.pos[k] - wrote.pos[k] ) > 1e-5 * std::max( 1.0, std::fabs( wrote.pos[k] ) ) )
			return true;
	return b3dop::quatsDiffer( now.rot, wrote.rot );
}

} // namespace

// A frame as the geometry stores it, so it compares equal when read back:
// through float for a 32-bit P, as is for a 64-bit one (`exact`).
b3dop::JointFrame asStored( const b3dop::JointFrame& f, bool exact )
{
	b3dop::JointFrame out = f;
	if ( !exact )
		for ( int k = 0; k < 3; ++k )
			out.pos[k] = static_cast<double>( static_cast<float>( f.pos[k] ) );
	return out;
}

namespace
{

// What processNetwork() reads from a network's geometry, bound once.
struct NetworkReader
{
	const GU_Detail* gdp;
	const GA_ROHandleS conName, conType, name;
	const GA_ROHandleF autoRest;
	const GA_ROHandleQ orient, localQ, currentQ;
	const GA_ROHandleV3D localP, currentP;
	const GA_PrimitiveGroup* broken;
	const GA_ROHandleI anchorIdH, anchorTypeI;
	const GA_ROHandleS anchorTypeS;
	const GA_ROHandleF impact; // Glue's accumulated impact (feedback)
	// The network's global Glue propagation iterations (detail attribute)
	const GA_ROHandleI globalIterations;
	const GA_ROHandleF globalIterationsF;

	explicit NetworkReader( const GU_Detail* g )
		: gdp( g )
		, conName( g, GA_ATTRIB_PRIMITIVE, kConstraintName )
		, conType( g, GA_ATTRIB_PRIMITIVE, kConstraintType )
		, name( g, GA_ATTRIB_POINT, "name" )
		, autoRest( g, GA_ATTRIB_PRIMITIVE, kAutoRestLength )
		, orient( g, GA_ATTRIB_POINT, "orient" )
		, localQ( g, GA_ATTRIB_POINT, "local_orient" )
		, currentQ( g, GA_ATTRIB_POINT, kCurrentOrient )
		, localP( g, GA_ATTRIB_POINT, "local_P" )
		, currentP( g, GA_ATTRIB_POINT, kCurrentP )
		, broken( g->findPrimitiveGroup( kBrokenGroup ) )
		, anchorIdH( g, GA_ATTRIB_POINT, kAnchorId )
		, anchorTypeI( g, GA_ATTRIB_POINT, kAnchorType )
		, anchorTypeS( g, GA_ATTRIB_POINT, kAnchorType )
		, impact( g, GA_ATTRIB_PRIMITIVE, kImpact )
		, globalIterations( g, GA_ATTRIB_GLOBAL, kPropagateIteration )
		, globalIterationsF( g, GA_ATTRIB_GLOBAL, kPropagateIteration )
	{
	}

	// Glue rounds of propagation: the bond's own count, or for a negative one
	// the detail attribute's (one round when there is none).
	int glueIterations( int bondCount ) const
	{
		if ( bondCount >= 0 )
			return std::clamp( bondCount, 1, b3dop::kMaxGlueIterations );
		int n = 1;
		if ( globalIterations.isValid() )
			n = globalIterations.get( static_cast<GA_Offset>( 0 ) );
		else if ( globalIterationsF.isValid() )
		{
			const float f = globalIterationsF.get( static_cast<GA_Offset>( 0 ) );
			if ( std::isfinite( f ) )
				n = static_cast<int>( std::clamp( f, 1.0f, static_cast<float>( b3dop::kMaxGlueIterations ) ) );
		}
		return std::clamp( n, 1, b3dop::kMaxGlueIterations );
	}

	// The anchor's anchor_id: -1 (also: no attribute) is the object's own
	// offset, which P / orient already give.
	int anchorId( GA_Offset pt ) const
	{
		return anchorIdH.isValid() ? anchorIdH.get( pt ) : -1;
	}

	// The anchor's anchor_type: a string ("point", "vertex", "agent") or an int
	// (0, 1, 2); missing or unknown: point.
	AnchorKind anchorKind( GA_Offset pt ) const
	{
		if ( anchorTypeS.isValid() )
		{
			const char* t = static_cast<const char*>( anchorTypeS.get( pt ) );
			if ( t && UT_String( t ).equal( "vertex", false ) )
				return AnchorKind::Vertex;
			if ( t && UT_String( t ).equal( "agent", false ) )
				return AnchorKind::Agent;
		}
		else if ( anchorTypeI.isValid() )
		{
			const int t = anchorTypeI.get( pt );
			if ( t == 1 )
				return AnchorKind::Vertex;
			if ( t == 2 )
				return AnchorKind::Agent;
		}
		return AnchorKind::Point;
	}

	std::string anchorName( GA_Offset pt ) const
	{
		const char* n = name.isValid() ? static_cast<const char*>( name.get( pt ) ) : nullptr;
		return n ? std::string( n ) : std::string();
	}

	// The anchor as authored: its P / orient, world space (the solver never
	// writes them).
	b3dop::JointFrame authored( GA_Offset pt ) const
	{
		b3dop::JointFrame f;
		box3dPos( gdp, pt, f.pos );
		if ( orient.isValid() )
		{
			const UT_QuaternionF q = orient.get( pt );
			f.rot[0] = q.x();
			f.rot[1] = q.y();
			f.rot[2] = q.z();
			f.rot[3] = q.w();
		}
		return f;
	}

	// Where the anchor was after the last step (current_P / current_orient, a
	// zero quaternion: none), if the solver wrote it.
	bool live( GA_Offset pt, b3dop::JointFrame& out ) const
	{
		return readFrame( currentP, currentQ, pt, out );
	}

	// The anchor's frame now: live if written, else as authored.
	b3dop::JointFrame frame( GA_Offset pt ) const
	{
		b3dop::JointFrame f;
		return live( pt, f ) ? f : authored( pt );
	}

	// The primitive's constraint_type (SideFX data only; missing: position).
	b3dop::ConstraintMode mode( GA_Offset prim ) const
	{
		const char* t = conType.isValid() ? static_cast<const char*>( conType.get( prim ) ) : nullptr;
		return b3dop::constraintModeFromString( t );
	}

	// The primitive says constraint_type position or rotation.
	bool narrowsType( GA_Offset prim ) const
	{
		const char* t = conType.isValid() ? static_cast<const char*>( conType.get( prim ) ) : nullptr;
		return t && ( std::strcmp( t, "position" ) == 0 || std::strcmp( t, "rotation" ) == 0 );
	}

	// The primitive's constraint data (by `constraint_name`), or null.
	const Box3DJointKind* kind( GA_Offset prim, const std::unordered_map<std::string, Box3DJointKind>& kinds ) const
	{
		const char* n = conName.isValid() ? static_cast<const char*>( conName.get( prim ) ) : nullptr;
		if ( !n || !*n )
			return nullptr;
		const auto it = kinds.find( std::string( n ) );
		return it != kinds.end() ? &it->second : nullptr;
	}

	// The anchor's saved local frame (local_P / local_orient), if it has one (a
	// zero quaternion: none).
	bool savedLocal( GA_Offset pt, b3dop::JointFrame& out ) const
	{
		return readFrame( localP, localQ, pt, out );
	}

	// Its local_P alone (false: none, or not finite), and its local_orient alone
	// (false: none, or all zero).
	bool localPosition( GA_Offset pt, double out[3] ) const
	{
		if ( !localP.isValid() )
			return false;
		const UT_Vector3D p = localP.get( pt );
		if ( !std::isfinite( p.x() ) || !std::isfinite( p.y() ) || !std::isfinite( p.z() ) )
			return false;
		out[0] = p.x();
		out[1] = p.y();
		out[2] = p.z();
		return true;
	}
	bool localOrient( GA_Offset pt, float out[4] ) const
	{
		if ( !localQ.isValid() )
			return false;
		const UT_QuaternionF q = localQ.get( pt );
		if ( q.x() == 0.0f && q.y() == 0.0f && q.z() == 0.0f && q.w() == 0.0f )
			return false;
		out[0] = q.x();
		out[1] = q.y();
		out[2] = q.z();
		out[3] = q.w();
		return true;
	}

private:
	// A frame stored as a position and a quaternion point attribute. False when
	// either is missing, the quaternion is all zero (not written) or the position
	// is not finite.
	static bool readFrame( const GA_ROHandleV3D& posH, const GA_ROHandleQ& quatH, GA_Offset pt, b3dop::JointFrame& out )
	{
		if ( !posH.isValid() || !quatH.isValid() )
			return false;
		const UT_Vector3D p = posH.get( pt );
		const UT_QuaternionF q = quatH.get( pt );
		if ( ( q.x() == 0.0f && q.y() == 0.0f && q.z() == 0.0f && q.w() == 0.0f ) || !std::isfinite( p.x() ) ||
			 !std::isfinite( p.y() ) || !std::isfinite( p.z() ) )
			return false;
		out.pos[0] = p.x();
		out.pos[1] = p.y();
		out.pos[2] = p.z();
		out.rot[0] = q.x();
		out.rot[1] = q.y();
		out.rot[2] = q.z();
		out.rot[3] = q.w();
		return true;
	}
};

struct NetworkRef
{
	SIM_Object* object = nullptr; // an object of this solve the network was found on
	NetworkSource source;
	uint64_t key = 0;
};

// A primitive's joint: type and settings from its constraint data (with the
// primitive's own overrides), and the frame offsets of SideFX data.
struct JointSpec
{
	b3dop::JointType type = b3dop::JointType::Weld;
	b3dop::JointSettings s;
	b3dop::JointFrame adjA,
		adjB; // the frames relative to the anchors: identity but for SideFX data
			  // and Hold Separation
	uint64_t frameSig = 0;
	bool glue = false; // SideFX Glue: breaks on impact impulse (core/Box3DGlue.h)
	b3dop::GlueParams glueParams;
	bool massDependent = false;				   // SideFX Spring: Hz from the bodies' masses
	bool reaim = false;						   // SideFXJoint::reaim
	float reaimRest = 0.0f;					   // its shift's length
	b3dop::SideFXBody bodyA, bodyB;			   // the masses it was converted with
	bool motor = false;						   // SideFX Cone Twist with motor_enabled: driven every step
	bool mirroredA = false, mirroredB = false; // its ends on mirrored rig transforms (Bullet's order)
	bool swapEnds = false;					   // a Cone Twist's ends swapped (SideFXContext::swapEnds)
};

// The lines of a network read at a time, how many are worth several threads, and
// how many a thread takes at a time.
constexpr size_t kLineBlock = 4096;
constexpr size_t kMinParallelLines = 256;
constexpr size_t kLineGrain = 64;

// One network's primitives, read from its geometry, into joints: make, update,
// drop.
class NetworkPass
{
	// Where the anchors of a primitive are, and whether they were edited.
	struct LineFrames
	{
		b3dop::JointFrame fa, fb;		// the frames the joint is made from
		b3dop::JointFrame restA, restB; // the authored anchors as they act at rest (scaledToPiece)
		b3dop::JointFrame nowA, nowB;	// where the anchors are now
		bool useLive = false;			// fa / fb are the written ones (current_P)
		bool authoredEdited = false;
		bool liveEdited = false;
	};

	// The frames a joint is created with.
	struct MadeFrames
	{
		b3dop::JointFrame a, b;
		bool local = false;	   // relative to the bodies
		bool useLocal = false; // the saved ones (local_P / local_orient)
	};

	// A primitive as read for its joint (readLine): everything that only looks at
	// the geometry, the world and the entries.
	struct LineRead
	{
		const GA_Primitive* prim = nullptr;
		const Box3DJointKind* kind = nullptr;
		// The ends are plain anchors that resolved (point anchors with no
		// anchor_id): `ab` to `made` are set. The others go through resolveEnds.
		bool plain = false;
		AnchorBody ab, bb;
		b3dop::JointFrame authA, authB;
		JointSpec spec;
		LineFrames frames;
		MadeFrames made;
	};

public:
	NetworkPass( Box3DSharedState& st, const NetworkRef& ref, Box3DJointNetwork& net, const Anchors& anchors,
				 const GU_Detail* gdp, Box3DJointCounts& counts )
		: mySt( st )
		, myWorld( st.world )
		, myRef( ref )
		, myNet( net )
		, myAnchors( anchors )
		, myGdp( gdp )
		, myCounts( counts )
		, myRd( gdp )
		, myP64( box3dP64( gdp ) )
		, myReaders( bindSettings( gdp ) )
		, mySfReaders( bindSideFX( gdp ) )
	{
	}

	// Every primitive: the network's joints as its geometry has them now.
	void run()
	{
		myNet.needsBodies = false;
		myNet.motorEntries.clear();
		// A network made all at once (a first frame, a rebuilt world) would
		// otherwise rehash the entry index every time it doubles.
		mySt.joints.reserve( mySt.joints.size() + static_cast<size_t>( myGdp->getNumPrimitives() ) );
		readLines( static_cast<size_t>( myGdp->getNumPrimitives() ), [&]( const auto& add ) {
			for ( GA_Iterator it( myGdp->getPrimitiveRange() ); !it.atEnd(); ++it )
				add( *it );
		} );
	}

	// Only the primitives added since the network was read (Box3DJointNetwork::appended), the others' joints left as
	// they are; the entries of the ones made go in `made`, and the entries added to the joint table in `added`.
	void runAppended( const std::vector<GA_Offset>& offsets, std::vector<Box3DJointEntry*>& made,
					  std::vector<Box3DJointEntry*>& added )
	{
		mySt.joints.reserve( mySt.joints.size() + offsets.size() );
		myMade = &made;
		myAdded = &added;
		const GA_IndexMap& map = myGdp->getPrimitiveMap();
		readLines( offsets.size(), [&]( const auto& add ) {
			for ( const GA_Offset off : offsets )
				if ( map.isOffsetActive( off ) )
					add( off );
		} );
		myMade = nullptr;
		myAdded = nullptr;
	}

private:
	// Reads the primitives `each` gives (at most `count`) in blocks: what each joint is made from on many threads,
	// then the joints one after the other (Box3D makes them one at a time). A parked piece's pose is set when it is
	// read, so with compounds it is one thread.
	template <typename Each> void readLines( size_t count, Each&& each )
	{
		myAnchors.prepare();
		const size_t minParallel = mySt.compounds.empty() ? kMinParallelLines : std::numeric_limits<size_t>::max();
		std::vector<GA_Offset> lines;
		std::vector<LineRead> read( std::min( kLineBlock, count ) );
		const auto flush = [&]() {
			box3dParallelFor(
				lines.size(),
				[&]( size_t i ) {
					read[i] = LineRead();
					readLine( lines[i], read[i] );
				},
				minParallel, kLineGrain );
			for ( size_t i = 0; i < lines.size(); ++i )
				processPrimitive( lines[i], read[i] );
			lines.clear();
		};
		each( [&]( GA_Offset off ) {
			lines.push_back( off );
			if ( lines.size() == kLineBlock )
				flush();
		} );
		flush();
	}

	// Only reads: several threads run it at once, each with its own `out`.
	void readLine( GA_Offset off, LineRead& out ) const
	{
		out.prim = myGdp->getPrimitive( off );
		if ( !out.prim || out.prim->getVertexCount() != 2 )
			return;
		out.kind = myRd.kind( off, myNet.kinds );
		if ( !out.kind )
			return;
		const GA_Offset p0 = out.prim->getPointOffset( 0 ), p1 = out.prim->getPointOffset( 1 );
		for ( const GA_Offset pt : { p0, p1 } )
			if ( myRd.anchorKind( pt ) == AnchorKind::Agent || myRd.anchorId( pt ) >= 0 )
				return;
		const Box3DJointEntry* e = static_cast<const Box3DJointTable&>( mySt.joints ).find( entryKey( off ) );
		if ( ( e && e->broken ) || ( myRd.broken && myRd.broken->containsOffset( off ) ) )
			return;
		if ( !myAnchors.resolve( myRd.anchorName( p0 ), out.ab ) ||
			 !myAnchors.resolve( myRd.anchorName( p1 ), out.bb ) )
			return;
		out.authA = asStored( myRd.authored( p0 ), myP64 );
		out.authB = asStored( myRd.authored( p1 ), myP64 );
		out.frames = framesFor( e, p0, p1, out.ab, out.bb, out.authA, out.authB );
		out.spec = specFor( *out.kind, off, out.ab, out.bb, out.frames );
		// A joint made before is most likely kept.
		if ( !e || !e->made )
			out.made = madeFrames( out.spec, out.ab, out.bb, p0, p1, out.frames, false, false );
		out.plain = true;
	}

	// Where the anchors are, from the entry the joint has (null: none yet).
	LineFrames framesFor( const Box3DJointEntry* e, GA_Offset p0, GA_Offset p1, const AnchorBody& ab,
						  const AnchorBody& bb, const b3dop::JointFrame& authA, const b3dop::JointFrame& authB ) const
	{
		LineFrames f;
		// On a written network current_P / current_orient say where the anchors
		// are now, so a world rebuilt mid-simulation makes its joints from them
		// exactly as frame 1 does from the authored P / orient.
		b3dop::JointFrame la, lb;
		const bool hasLive = myRd.live( p0, la ) && myRd.live( p1, lb );
		// Edited upstream (a SOP Solver): the authored anchors differ from the ones
		// the joint was made from, or the live ones from what was written. Remade
		// from the authored anchors then (current_P is the old joint's).
		f.authoredEdited = e && e->made && ( frameEdited( authA, e->authA ) || frameEdited( authB, e->authB ) );
		f.liveEdited =
			hasLive && e && e->wrote && ( liveEdited( *e, false, p0, la ) || liveEdited( *e, true, p1, lb ) );
		f.useLive = hasLive && !f.authoredEdited;
		// An `anchor_id` was read from the scaled geometry (authoredAnchor).
		f.restA = myRd.anchorId( p0 ) >= 0 ? authA : scaledToPiece( ab, authA );
		f.restB = myRd.anchorId( p1 ) >= 0 ? authB : scaledToPiece( bb, authB );
		f.fa = f.useLive ? la : f.restA;
		f.fb = f.useLive ? lb : f.restB;
		// The live ones, else the authored (at rest) ones moved with their pieces.
		f.nowA = f.useLive ? f.fa : restToNow( myWorld, ab, f.fa );
		f.nowB = f.useLive ? f.fb : restToNow( myWorld, bb, f.fb );
		return f;
	}

	// The live anchor `now` of one end differs from what the solver wrote there:
	// the joint's own frame, or the point's for a bond placed per point. A point
	// that does not hold what was written at its offset (points renumbered
	// upstream) is compared with the bond's own anchor where its compound is.
	bool liveEdited( const Box3DJointEntry& e, bool second, GA_Offset pt, const b3dop::JointFrame& now ) const
	{
		if ( !e.wroteAtPoint )
			return frameEdited( now, second ? e.wroteB : e.wroteA );
		const std::vector<b3dop::JointFrame>& w = myNet.pointWritten;
		if ( pt >= 0 && static_cast<size_t>( pt ) < w.size() && !frameEdited( now, w[static_cast<size_t>( pt )] ) )
			return false;
		b3dop::JointFrame own;
		return !compoundAnchorNow( mySt, e, second, myP64, own ) || frameEdited( now, own );
	}

	// The frames to create the joint with: the saved local ones when they still
	// apply (a world rebuilt mid-simulation), else from P / orient. The local
	// frames are the joint's (with any SideFX offset), so they are compared with
	// the frames the anchors give now.
	MadeFrames madeFrames( const JointSpec& j, const AnchorBody& ab, const AnchorBody& bb, GA_Offset p0, GA_Offset p1,
						   const LineFrames& f, bool edited, bool agentEnd ) const
	{
		const b3dop::BodyHandle a = ab.handle, b = bb.handle;
		MadeFrames m;
		const b3dop::JointFrame ja = jointFrameOf( f.fa, j.adjA ), jb = jointFrameOf( f.fb, j.adjB );
		// An agent end's local_P / local_orient are authored, never saved frames.
		b3dop::JointFrame la, lb;
		m.useLocal = !edited && !agentEnd && myRd.savedLocal( p0, la ) && myRd.savedLocal( p1, lb ) &&
					 localFrameAgrees( myWorld, a, la, ja ) && localFrameAgrees( myWorld, b, lb, jb );
		m.local = m.useLocal;
		m.a = m.useLocal ? la : f.useLive ? ja : restToNow( myWorld, ab, ja );
		m.b = m.useLocal ? lb : f.useLive ? jb : restToNow( myWorld, bb, jb );
		// A distance joint may measure its length from the world-space frames.
		if ( !m.local && j.type != b3dop::JointType::Distance && myWorld.worldToLocal( a, m.a, la ) &&
			 myWorld.worldToLocal( b, m.b, lb ) )
		{
			m.a = la;
			m.b = lb;
			m.local = true;
		}
		return m;
	}

	uint64_t entryKey( GA_Offset off ) const
	{
		return b3dop::mixHash( myRef.key, static_cast<uint64_t>( static_cast<int64_t>( off ) ) );
	}

	void dropJoint( Box3DJointEntry& e )
	{
		dropCarried( myWorld, e );
		myWorld.destroyJoint( e.handle ); // harmless when already gone with a body
		e.handle = 0;
		releaseWorldAnchor( mySt, e );
	}

	// The world end of `e` follows its authored anchor to `now` (an animated
	// constraint geometry) instead of the joint being remade there, which would
	// jump it once a frame with no velocity. The first time, the joint is moved
	// onto a kinematic body of its own, made where the anchor was (`was`); then
	// driveWorldAnchors moves that body to `now` over the frame. False, with
	// nothing changed, if the body or the joint could not be made.
	bool followWorldAnchor( Box3DJointEntry& e, bool onA, const b3dop::JointFrame& was, const b3dop::JointFrame& now )
	{
		Box3DJointExtra& x = e.ensureExtra();
		if ( !e.anchorBody )
		{
			b3dop::BodySettings bs = b3dop::nodeBodyDefaults();
			bs.type = b3dop::BodySettings::Type::Kinematic;
			const b3dop::BodyHandle h = myWorld.createBody( bs, was.pos, was.rot );
			if ( !h )
				return false;
			// The joint as it is now, on the new body: its frames where they are,
			// and a distance joint that measured its own rest length keeps the
			// length it took at rest (makeJoint).
			b3dop::JointSettings s = e.settings;
			if ( e.type == b3dop::JointType::Distance && !( s.restLength >= 0.0f ) )
			{
				const double dx = e.authB.pos[0] - e.authA.pos[0], dy = e.authB.pos[1] - e.authA.pos[1],
							 dz = e.authB.pos[2] - e.authA.pos[2];
				s.restLength = static_cast<float>( std::sqrt( dx * dx + dy * dy + dz * dz ) );
			}
			b3dop::JointFrame wa, wb;
			b3dop::JointHandle j = 0;
			if ( myWorld.jointWorldFrames( e.handle, wa, wb ) )
				j = myWorld.createJoint( e.type, onA ? h : e.bodyA, onA ? e.bodyB : h, wa, wb, s, &e );
			if ( !j )
			{
				myWorld.destroyBody( h );
				return false;
			}
			dropCarried( myWorld, e );
			myWorld.destroyJoint( e.handle );
			e.handle = j;
			e.writeLocal = true;
			e.anchorBody = h;
			e.anchorOnA = onA;
			mySt.anchorEntries.push_back( &e );
			++mySt.otherJointsMade; // a world end is never a bond: its piece's end may be parked
		}
		x.anchorTarget = now;
		return true;
	}

	// The joint entry of a primitive (made on first sight).
	Box3DJointEntry& entryFor( GA_Offset off )
	{
		const auto ins = mySt.joints.emplace( entryKey( off ) );
		Box3DJointEntry& e = *ins.first;
		if ( ins.second )
		{
			e.network = myRef.key;
			e.prim = off;
			if ( myAdded )
				myAdded->push_back( &e );
		}
		return e;
	}

	// The type, settings and frame offsets for the primitive.
	JointSpec specFor( const Box3DJointKind& kind, GA_Offset off, const AnchorBody& ab, const AnchorBody& bb,
					   const LineFrames& f ) const
	{
		const b3dop::JointFrame &fa = f.fa, &fb = f.fb, &nowA = f.nowA, &nowB = f.nowB;
		const b3dop::JointFrame &authA = f.restA, &authB = f.restB;
		const b3dop::BodyHandle a = ab.handle, b = bb.handle;
		JointSpec j;
		if ( kind.sideFX )
		{
			// SideFX data: the primitive's overrides on its options, then mapped onto
			// a Box3D joint.
			b3dop::SideFXSettings sf = kind.sideFXSettings;
			applySideFXOverrides( mySfReaders, kind.sideFXType, off, sf );
			// Cone Twist's axes are in each anchor's own space: on a mirrored rig
			// transform its z is negated before the anchor's rotation (constrained
			// axes on point 0, goal axes on point 1). With the world as point 0 and a
			// body as point 1 Bullet keeps the body as its first one, so the body has
			// the constrained axes and the world the goal axes (`swapEnds`).
			const bool swapEnds = kind.sideFXType == b3dop::SideFXType::ConeTwist && !a && b;
			if ( swapEnds ? bb.mirrored : ab.mirrored )
			{
				sf.constrainedTwistAxis[2] = -sf.constrainedTwistAxis[2];
				sf.constrainedUpAxis[2] = -sf.constrainedUpAxis[2];
			}
			if ( swapEnds ? ab.mirrored : bb.mirrored )
			{
				sf.goalTwistAxis[2] = -sf.goalTwistAxis[2];
				sf.goalUpAxis[2] = -sf.goalUpAxis[2];
			}
			b3dop::SideFXContext ctx;
			ctx.swapEnds = swapEnds;
			ctx.a = sideFXBody( myWorld, a );
			ctx.b = sideFXBody( myWorld, b );
			// From the authored anchors (at rest), so the choice does not change as
			// the pieces move.
			ctx.anchorDistance =
				static_cast<float>( std::sqrt( ( authB.pos[0] - authA.pos[0] ) * ( authB.pos[0] - authA.pos[0] ) +
											   ( authB.pos[1] - authA.pos[1] ) * ( authB.pos[1] - authA.pos[1] ) +
											   ( authB.pos[2] - authA.pos[2] ) * ( authB.pos[2] - authA.pos[2] ) ) );
			const b3dop::SideFXJoint m = b3dop::mapSideFX( kind.sideFXType, sf, myRd.mode( off ), ctx );
			j.type = m.type;
			j.s = m.settings;
			j.frameSig = sideFXFrameSignature( m );
			j.reaim = m.reaim;
			j.reaimRest = m.separation;
			// The direction of a shift is fixed at rest (Bullet takes it from the
			// rest transforms), so it comes from the authored anchors, not from where
			// the pieces are now. A joint that holds the pieces where they are keeps
			// the current distance, and one aimed again each frame starts from where
			// the anchors are. Glue holds the pieces where they are when it is made,
			// so a Glue whose network turns on after its pieces moved takes the
			// anchors from there (nowA / nowB); Hard (all) with no rest length takes
			// them at rest and pulls the pieces back to it, as Bullet's does.
			const bool live = m.holdSeparation || m.reaim;
			const bool glue = kind.sideFXType == b3dop::SideFXType::Glue;
			b3dop::sideFXFrameOffsets( m, live ? ( glue ? nowA : fa ) : authA, live ? ( glue ? nowB : fb ) : authB,
									   j.adjA, j.adjB );
			if ( kind.sideFXType == b3dop::SideFXType::Spring )
			{
				j.massDependent = true;
				j.bodyA = ctx.a;
				j.bodyB = ctx.b;
			}
			j.motor = kind.sideFXType == b3dop::SideFXType::ConeTwist && sf.motorEnabled != 0 &&
					  m.type == b3dop::JointType::Spherical;
			// The motor's targets are Bullet's: its first body is the constrained end.
			j.swapEnds = swapEnds;
			j.mirroredA = swapEnds ? bb.mirrored : ab.mirrored;
			j.mirroredB = swapEnds ? ab.mirrored : bb.mirrored;
			if ( kind.sideFXType == b3dop::SideFXType::Glue )
			{
				j.glue = true;
				j.glueParams.strength = sf.strength;
				j.glueParams.halfLife = sf.impulseHalfLife;
				j.glueParams.rate = sf.propagateRate;
				j.glueParams.iterations = myRd.glueIterations( sf.propagationIterations );
			}
		}
		else
		{
			j.type = kind.type;
			j.s = kind.settings;
			applyOverrides( myReaders, j.type, off, kind.attributesReplace, j.s );
			// A switch that is off (Breakable ...) leaves its settings "never / unlimited", whichever of the node and
			// the line set the switch and the value.
			b3dop::resolveJointToggles( j.s, j.type );
			// A distance joint that measured its own rest length keeps it (see
			// writeMadeJoints).
			if ( j.type == b3dop::JointType::Distance && !( j.s.restLength >= 0.0f ) && myRd.autoRest.isValid() )
			{
				const float made = myRd.autoRest.get( off );
				if ( made >= 0.0f )
					j.s.restLength = made;
			}
			// Hold Separation: the frame offsets SideFX's Glue gets, so the weld
			// holds the anchors as far apart as they are when it is made.
			if ( j.type == b3dop::JointType::Weld && j.s.holdSeparation )
			{
				b3dop::SideFXJoint m;
				m.holdSeparation = true;
				j.frameSig = sideFXFrameSignature( m );
				b3dop::sideFXFrameOffsets( m, nowA, nowB, j.adjA, j.adjB );
			}
		}
		return j;
	}

	// (Re)make the joint from scratch with the frames `m`.
	void makeJoint( Box3DJointEntry& e, const JointSpec& j, const AnchorBody& ab, const AnchorBody& bb,
					const LineFrames& f, const MadeFrames& m, uint64_t sig )
	{
		const b3dop::JointFrame &fa = f.fa, &fb = f.fb;
		const b3dop::BodyHandle a = ab.handle, b = bb.handle;
		dropJoint( e );
		e.type = j.type;
		e.bodyA = a;
		e.bodyB = b;
		e.sig = sig;
		e.settings = j.s;
		e.wrote = false;
		e.wroteAtPoint = false;
		e.adjA = j.adjA;
		e.adjB = j.adjB;
		e.madeRestLength = -1.0f;
		if ( j.type == b3dop::JointType::Distance && !( j.s.restLength >= 0.0f ) )
		{
			const double dx = fb.pos[0] - fa.pos[0], dy = fb.pos[1] - fa.pos[1], dz = fb.pos[2] - fa.pos[2];
			e.madeRestLength = static_cast<float>( std::sqrt( dx * dx + dy * dy + dz * dz ) );
		}
		e.autoRestLength = e.madeRestLength;
		restRotationOf( myWorld, ab, e.restRotA );
		restRotationOf( myWorld, bb, e.restRotB );
		// Live frames are where the anchors are now; authored ones are at rest, so
		// a distance joint measuring its own length takes it at rest (what
		// auto_restlength keeps), not between the moved anchors.
		const bool atRest = !m.useLocal && !f.useLive && e.madeRestLength >= 0.0f;
		b3dop::JointSettings restSettings;
		if ( atRest )
		{
			restSettings = j.s;
			restSettings.restLength = e.madeRestLength;
		}
		e.handle = myWorld.createJoint( j.type, a, b, m.a, m.b, atRest ? restSettings : j.s, &e, m.local );
		e.writeLocal = !m.useLocal;
		// A joint on a piece parked in a compound sleeps with it: carryCompoundJoints looks again.
		if ( e.handle && !( j.glue && a && b ) )
			++mySt.otherJointsMade;
		if ( e.handle )
			++myCounts.created;
		else
			++myCounts.failed;
	}

	// The anchor as authored (P / orient). With an anchor_id on a whole object or
	// a packed piece it sits at that point (or vertex) of the object's geometry
	// (a piece's own geometry), as it was the first time this joint saw it: kept
	// in the entry, so the body moving is no edit. `bad` is set when the id names
	// no point.
	b3dop::JointFrame authoredAnchor( Box3DJointEntry& e, bool second, GA_Offset pt, const AnchorBody& body,
									  AnchorLookup& bad ) const
	{
		b3dop::JointFrame f = myRd.authored( pt );
		const int id = myRd.anchorId( pt );
		// A whole object's geometry points, or a packed piece's own geometry's.
		const bool whole = body.entry && body.entry->wholeObject;
		const bool piece = body.entry && body.entry->packed && !whole;
		if ( id < 0 || !body.handle || !body.object || !( whole || piece ) )
		{
			// No point to follow (the id is ignored on the world and affectors):
			// forget a pin from an earlier id.
			if ( e.extra )
				( second ? e.extra->pinIdB : e.extra->pinIdA ) = -1;
			return f;
		}
		Box3DJointExtra& x = e.ensureExtra();
		b3dop::JointFrame& pin = second ? x.pinB : x.pinA;
		int& pinId = second ? x.pinIdB : x.pinIdA;
		bool& pinVertex = second ? x.pinVertexB : x.pinVertexA;
		const bool vertex = myRd.anchorKind( pt ) == AnchorKind::Vertex;
		if ( pinId != id || pinVertex != vertex )
		{
			double w[3];
			AnchorLookup found = AnchorLookup::Ok;
			if ( whole )
				found = pointAnchorWorld( *body.object, id, vertex, w ) ? AnchorLookup::Ok : AnchorLookup::NoPoint;
			else
				found = packedAnchorWorld( *body.object, body.entry->pointOff, id, vertex, w );
			if ( found != AnchorLookup::Ok )
			{
				bad = found;
				return f;
			}
			// Authored anchors are at rest: a piece that has moved gives the point
			// where it was.
			if ( piece )
				nowToRest( myWorld, body, w );
			for ( int k = 0; k < 3; ++k )
				pin.pos[k] = w[k];
			pinId = id;
			pinVertex = vertex;
		}
		for ( int k = 0; k < 3; ++k )
			f.pos[k] = pin.pos[k];
		return f;
	}

	// The two bodies a primitive joins and its authored anchors, or false when it
	// gets no joint this time (the entry is dropped).
	bool resolveEnds( Box3DJointEntry& e, GA_Offset p0, GA_Offset p1, AnchorBody& ab, AnchorBody& bb,
					  b3dop::JointFrame& authA, b3dop::JointFrame& authB )
	{
		// An agent anchor on a transform with no body on or above it: no joint, as
		// RBD Bullet Solver makes none. Warned unless every such end is an agent
		// that left the ragdoll state, where it is expected.
		bool expectedA = true, expectedB = true;
		const bool noBodyA = myRd.anchorKind( p0 ) == AnchorKind::Agent &&
							 myAnchors.agentWithoutBody( myRd.anchorName( p0 ), expectedA );
		const bool noBodyB = myRd.anchorKind( p1 ) == AnchorKind::Agent &&
							 myAnchors.agentWithoutBody( myRd.anchorName( p1 ), expectedB );
		// Retried when bodies come (the agent turned ragdoll).
		if ( noBodyA || noBodyB )
		{
			if ( ( noBodyA && !expectedA ) || ( noBodyB && !expectedB ) )
				++myCounts.agentAnchors;
			myNet.needsBodies = true;
			dropJoint( e );
			return false;
		}
		if ( !myAnchors.resolve( myRd.anchorName( p0 ), ab ) || !myAnchors.resolve( myRd.anchorName( p1 ), bb ) )
		{
			// An anchor on an agent that left the crowd: dropped quietly, then and
			// whenever the network is read again.
			const auto goneEnd = [&]( GA_Offset pt ) {
				if ( myRd.anchorKind( pt ) != AnchorKind::Agent )
					return false;
				const std::string name = myRd.anchorName( pt );
				const std::string agent = name.substr( 0, name.find( '/' ) );
				if ( myAnchors.agentGone( name ) )
					myNet.agentsGone.insert( agent );
				return myNet.agentsGone.count( agent ) > 0;
			};
			const bool goneA = goneEnd( p0 ), goneB = goneEnd( p1 );
			if ( !goneA && !goneB )
				++myCounts.unresolved;
			myNet.needsBodies = true;
			dropJoint( e );
			return false; // not stamped: removed; retried when bodies change
		}
		// An agent anchor names a transform of an agent's rig: it is a point on the
		// body of a ragdoll agent's transform (`agentBody`), at its authored P; a
		// transform without a body is nothing here simulates.
		const bool agentA = myRd.anchorKind( p0 ) == AnchorKind::Agent,
				   agentB = myRd.anchorKind( p1 ) == AnchorKind::Agent;
		if ( ( agentA && !( ab.entry && ab.entry->agentBody ) ) || ( agentB && !( bb.entry && bb.entry->agentBody ) ) )
		{
			++myCounts.agentAnchors;
			myNet.needsBodies = true;
			dropJoint( e );
			return false;
		}
		e.agentEndA = agentA;
		e.agentEndB = agentB;
		if ( ab.byObjectName || bb.byObjectName )
			myNet.needsBodies = true;
		AnchorLookup badAnchor = AnchorLookup::Ok;
		authA = asStored( authoredAnchor( e, false, p0, ab, badAnchor ), myP64 );
		authB = asStored( authoredAnchor( e, true, p1, bb, badAnchor ), myP64 );
		// An agent anchor is in its transform at rest, as RBD Bullet Solver has
		// it: at its local_P through the transform's matrix (the agent's units and
		// any mirror in it; its P is not read), turned by its local_orient. On a
		// mirrored transform the rotation is splitPackedMatrix's (z row negated),
		// so local_orient is mirrored too: (-x, -y, z, w), the same turn seen
		// through the flip. Without local_P: P; without local_orient: no turn.
		const auto agentFrame = [&]( AnchorBody& body, GA_Offset pt, b3dop::JointFrame& auth ) {
			const auto& rest = body.entry->sync->agentRest;
			const auto it = rest.find( myRd.anchorName( pt ) );
			if ( it == rest.end() || !it->second.rest || it->second.transform >= it->second.rest->frames.size() )
			{
				b3dop::copy4( auth.rot, body.entry->restRot );
				body.mirrored = false;
				return;
			}
			const Box3DAgentRest& r = *it->second.rest;
			const Box3DAgentFrame& frame = r.frames[it->second.transform];
			body.mirrored = frame.mirrored;
			double localPos[3];
			if ( myRd.localPosition( pt, localPos ) )
				b3dop::xformPoint( r.world[it->second.transform].data(), localPos, auth.pos );
			float turn[4] = { 0.0f, 0.0f, 0.0f, 1.0f };
			if ( !myRd.localOrient( pt, turn ) )
			{
				b3dop::copy4( auth.rot, frame.rot.data() );
				return;
			}
			if ( frame.mirrored )
			{
				turn[0] = -turn[0];
				turn[1] = -turn[1];
			}
			b3dop::quatMul( frame.rot.data(), turn, auth.rot );
			b3dop::sanitizeQuat( auth.rot );
		};
		if ( agentA )
			agentFrame( ab, p0, authA );
		if ( agentB )
			agentFrame( bb, p1, authB );
		if ( badAnchor != AnchorLookup::Ok )
		{
			myNet.needsBodies = true;
			++( badAnchor == AnchorLookup::NoGeometry ? myCounts.anchorNoGeometry : myCounts.badAnchorId );
			dropJoint( e );
			return false; // not stamped: removed
		}
		return true;
	}

	// What resolveEnds notes for two plain anchors (LineRead::plain).
	void notePlainEnds( Box3DJointEntry& e, const AnchorBody& ab, const AnchorBody& bb )
	{
		e.agentEndA = e.agentEndB = false;
		if ( ab.byObjectName || bb.byObjectName )
			myNet.needsBodies = true;
		// No point to follow: forget a pin from an earlier anchor_id.
		if ( e.extra )
			e.extra->pinIdA = e.extra->pinIdB = -1;
	}

	// What the entry keeps for its kind: a Glue's strength settings (and the
	// impact a rebuilt world carries on from), a Spring's bodies.
	void noteKind( Box3DJointEntry& e, const JointSpec& j, GA_Offset off )
	{
		e.glue = j.glue;
		e.massDependent = j.massDependent;
		e.reaim = j.reaim;
		e.reaimRest = j.reaimRest;
		if ( j.reaim && !e.reaimListed )
		{
			e.reaimListed = true;
			mySt.reaimEntries.push_back( &e );
		}
		if ( j.glue || j.massDependent )
		{
			Box3DJointExtra& x = e.ensureExtra();
			if ( j.glue )
				x.glueParams = j.glueParams;
			if ( j.massDependent )
			{
				x.massA = j.bodyA;
				x.massB = j.bodyB;
			}
			if ( j.glue && !e.made && myRd.impact.isValid() )
			{
				// A world rebuilt mid-simulation: carry on from what the geometry
				// holds.
				const float kept = myRd.impact.get( off );
				e.glueImpact = std::isfinite( kept ) && kept > 0.0f ? kept : 0.0f;
			}
			mySt.touchGlueBonds();
		}
	}

	// The joint of a primitive, from what readLine made of it.
	void processPrimitive( GA_Offset off, LineRead& r )
	{
		if ( !r.prim )
			return;
		const GA_Primitive& prim = *r.prim;
		if ( prim.getVertexCount() != 2 )
		{
			++myCounts.notLines;
			return;
		}
		const Box3DJointKind* kind = r.kind;
		if ( !kind )
		{
			++myCounts.unknown;
			return;
		}
		if ( !kind->sideFX && myRd.narrowsType( off ) )
			++myCounts.typeIgnored;

		Box3DJointEntry& e = entryFor( off );

		// Broken (by us, or marked in the geometry): never remade.
		if ( e.broken || ( myRd.broken && myRd.broken->containsOffset( off ) ) )
		{
			e.broken = true;
			mySt.touchGlueBonds();
			dropJoint( e );
			e.stamp = myNet.liveStamp;
			return;
		}

		const GA_Offset p0 = prim.getPointOffset( 0 ), p1 = prim.getPointOffset( 1 );
		AnchorBody &ab = r.ab, &bb = r.bb;
		b3dop::JointFrame &authA = r.authA, &authB = r.authB;
		LineFrames& f = r.frames;
		if ( r.plain )
			notePlainEnds( e, ab, bb );
		else
		{
			if ( !resolveEnds( e, p0, p1, ab, bb, authA, authB ) )
				return;
			f = framesFor( &e, p0, p1, ab, bb, authA, authB );
		}
		const b3dop::BodyHandle a = ab.handle, b = bb.handle;
		// A ragdoll made fresh this step: its joints come on the next, as RBD
		// Bullet Solver's (its first step solves none: every body falls freely).
		// Until then each is a Filter joint, so the two bodies, which may overlap,
		// do not push apart. Rebuilt from its arrays it carries on with them at
		// once.
		const bool fresh = ( e.agentEndA && ab.entry->agentFreshStamp == mySt.syncStamp ) ||
						   ( e.agentEndB && bb.entry->agentFreshStamp == mySt.syncStamp );
		if ( fresh )
			myNet.retryNextStep = true;
		if ( !r.plain )
		{
			r.spec = fresh ? JointSpec{} : specFor( *kind, off, ab, bb, f );
			if ( fresh )
				r.spec.type = b3dop::JointType::Filter;
		}
		const JointSpec& j = r.spec;
		noteKind( e, j, off );

		const bool live = myNet.writable;
		uint64_t sig = jointSignature( j.type, a, b, f.fa, f.fb, !live );
		if ( j.frameSig )
			sig = b3dop::mixHash( sig, j.frameSig ) | 1;
		const bool edited = live && ( f.authoredEdited || f.liveEdited );
		// Only a world end's authored anchor moved (an animated constraint
		// geometry): the joint follows it (followWorldAnchor) and is not remade.
		// Written networks only: the others keep the frames in the signature.
		const bool movedA = frameEdited( authA, e.authA ), movedB = frameEdited( authB, e.authB );
		const bool worldEndMoved = live && f.authoredEdited && !f.liveEdited && a != b &&
								   ( ( !a && movedA && !movedB ) || ( !b && movedB && !movedA ) );
		const bool same = myWorld.isJointValid( e.handle ) && e.sig == sig && e.type == j.type;

		if ( same && ( !edited ||
					   ( worldEndMoved && followWorldAnchor( e, !a, !a ? e.authA : e.authB, !a ? authA : authB ) ) ) )
		{
			if ( !b3dop::sameJointSettings( j.type, j.s, e.settings ) )
			{
				myWorld.updateJoint( e.handle, j.type, j.s );
				if ( e.carried )
					myWorld.updateJoint( e.carried, j.type, j.s );
				// carryCompoundJoints decides by it.
				if ( j.s.collideConnected != e.settings.collideConnected )
					++mySt.otherJointsMade;
				e.settings = j.s;
				++myCounts.updated;
			}
			// The moved world end is compared with where it went from now on.
			if ( edited )
				( !a ? e.authA : e.authB ) = !a ? authA : authB;
		}
		else
		{
			// readLine worked the frames out for a joint never made before.
			if ( !r.plain || e.made )
				r.made = madeFrames( j, ab, bb, p0, p1, f, edited, e.agentEndA || e.agentEndB );
			makeJoint( e, j, ab, bb, f, r.made, sig );
			e.authA = authA;
			e.authB = authB;
			e.made = true;
			if ( myMade )
				myMade->push_back( &e );
		}
		e.stamp = myNet.liveStamp;
		if ( j.motor && e.handle )
		{
			Box3DJointExtra& x = e.ensureExtra();
			x.motorMirroredA = j.mirroredA;
			x.motorMirroredB = j.mirroredB;
			x.motorSwapped = j.swapEnds;
			myNet.motorEntries.push_back( &e );
		}
		else if ( e.extra && e.extra->motorDriven )
		{
			// The motor went off (the joint stays): it no longer drives.
			const float zero[3] = { 0.0f, 0.0f, 0.0f };
			myWorld.setSphericalMotor( activeJoint( e ), false, zero, 0.0f );
			e.extra->motorDriven = false;
		}
	}

	Box3DSharedState& mySt;
	b3dop::Box3DWorld& myWorld;
	const NetworkRef& myRef;
	Box3DJointNetwork& myNet;
	const Anchors& myAnchors;
	const GU_Detail* myGdp;
	Box3DJointCounts& myCounts;
	const NetworkReader myRd;
	const bool myP64; // the network's P is 64-bit (asStored)
	const std::vector<SettingReader> myReaders;
	const std::vector<SideFXReader> mySfReaders;
	std::vector<Box3DJointEntry*>* myMade = nullptr;  // runAppended's
	std::vector<Box3DJointEntry*>* myAdded = nullptr; // runAppended's
};

// The settings of the network's motors (Box3DJointNetwork::motorEntries) as the
// geometry has them this step: their targets change every step without the
// network being read again.
void readJointMotors( Box3DJointNetwork& net, const GU_Detail* gdp )
{
	if ( net.motorEntries.empty() )
		return;
	const GA_ROHandleS conName( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	if ( !conName.isValid() )
		return;
	const std::vector<SideFXReader> readers = bindSideFX( gdp );
	for ( Box3DJointEntry* e : net.motorEntries )
	{
		const char* n = static_cast<const char*>( conName.get( e->prim ) );
		const auto it = n ? net.kinds.find( std::string( n ) ) : net.kinds.end();
		if ( it == net.kinds.end() || !it->second.sideFX )
			continue;
		b3dop::SideFXSettings sf = it->second.sideFXSettings;
		applySideFXOverrides( readers, it->second.sideFXType, e->prim, sf );
		Box3DJointExtra& x = e->ensureExtra();
		x.motor = b3dop::coneTwistMotor( sf, x.motorMirroredA, x.motorMirroredB, x.motorSwapped );
	}
}

// True if the network's joints were read again (false: left as they are).
bool processNetwork( Box3DSharedState& st, const NetworkRef& ref, const Anchors& anchors, bool massChanged,
					 bool bodyRemoved, Box3DJointCounts& counts )
{
	Box3DJointNetwork& net = st.jointNetworks[ref.key];
	net.visited = st.syncStamp;
	net.objectId = ref.object->getObjectId();
	net.relName = ref.source.relName;
	net.inGroup = ref.source.inGroup;

	// The constraint data the network can name; any change re-reads every
	// primitive.
	std::unordered_map<std::string, Box3DJointKind> kinds = networkKinds( *ref.object, ref.source );
	const bool kindsChanged = !net.kindsKnown || !sameKinds( kinds, net.kinds );
	if ( kindsChanged )
		net.kinds = std::move( kinds );
	net.kindsKnown = true;

	const SIM_Geometry* geo = networkGeometry( *ref.object, ref.source );
	// No geometry this step: its motors have no target, so they stop driving.
	const auto stopMotors = [&net]() {
		net.appended.clear();
		for ( Box3DJointEntry* e : net.motorEntries )
			if ( e->extra )
				e->extra->motor.on = false;
		return false;
	};
	if ( !geo )
		return stopMotors();
	net.creatorId = geo->getCreatorId();
	SIM_GeometryAutoReadLock lock( geo );
	const GU_Detail* gdp = lock.getGdp();
	if ( !gdp )
		return stopMotors();

	// Unchanged geometry, constraint data and bodies it depends on: the joints
	// stay as they are (they keep liveStamp). Bodies coming or going matter only
	// to a network with anchors that did not resolve, one with a joint on a
	// removed body, and when pieces were renamed or an affector came or went.
	const uint64_t fp = networkFingerprint( gdp );
	const bool firstRead = net.liveStamp == 0; // never read (a switch also zeroes the fingerprint)
	const bool changed = fp != net.fingerprint;
	bool edited = changed;
	// A new fingerprint after an earlier one: the values decide from now on (a
	// SOP Solver's copy renews every data id, mostly over the same values),
	// until kValueQuietSteps steps go by with no change from outside.
	if ( changed && ( net.trackValues || net.fingerprint != 0 ) )
	{
		const uint64_t values = networkValueHash( gdp );
		if ( net.valueKnown && values == net.valueHash )
			edited = false;
		net.trackValues = true;
		net.valueKnown = true;
		net.valueHash = values;
		net.quietSteps = 0;
	}
	else if ( !changed && net.trackValues && ++net.quietSteps >= kValueQuietSteps )
	{
		net.trackValues = false;
		net.valueKnown = false;
	}
	if ( !edited )
		net.fingerprint = fp;
	// Break Thresholds: entries to read, and every constraint tested after a
	// change, same values or not (a threshold may read an attribute the value
	// hash leaves out)
	net.breaks.present = gdp->findAttribute( GA_ATTRIB_DETAIL, kBreakEntries ) != nullptr;
	if ( changed )
		net.breaks.edited = true;
	const bool bodiesMatter = st.allNetworksDirty || bodyRemoved ||
							  ( net.needsBodies && ( st.bodiesAdded || !st.removedBodies.empty() ) ) ||
							  net.nameVersion != st.nameVersion || net.retryNextStep;
	const bool reread = edited || bodiesMatter || kindsChanged || massChanged;
	if ( reread )
	{
		net.retryNextStep = false;
		net.fingerprint = fp;
		// The first read: the values are hashed with this step's write (Hashing
		// Values), so that a SOP Solver's copy on the next step is checked by value
		// instead of read again. One step with no change ends the tracking.
		if ( firstRead )
		{
			net.trackValues = true;
			net.valueKnown = false;
			net.quietSteps = kValueQuietSteps - 1;
		}
		net.nameVersion = st.nameVersion;
		net.liveStamp = st.syncStamp;
		NetworkPass( st, ref, net, anchors, gdp, counts ).run();
	}
	else if ( !net.appended.empty() )
	{
		// Only the solver's own new lines (writeSticky's) since the last read: those alone, their joints stamped as
		// the others are. Break Thresholds test them as after any change.
		net.breaks.edited = true;
		NetworkPass( st, ref, net, anchors, gdp, counts )
			.runAppended( net.appended, st.jointsAppended, st.entriesAppended );
	}
	net.appended.clear();
	readJointMotors( net, gdp );
	return reread;
}

} // namespace

// Takes the bonds that broke out of the glue lists: swapped out of the bond
// list, out of their nodes' partners and bonds, and out of the signature. The
// nodes they joined are kept for regrouping, and a node left without bonds
// stays (its hits are never used) until too many have, then the lists are
// rebuilt.
void removeGlueBonds( Box3DSharedState& st )
{
	for ( Box3DJointEntry* e : st.glueRemoved )
	{
		const int i = e->glueIndex;
		if ( i < 0 || static_cast<size_t>( i ) >= st.glueBonds.size() || st.glueBonds[static_cast<size_t>( i )] != e )
			continue;
		const std::pair<int, int> ab = st.glueBondNodes[static_cast<size_t>( i )];
		Box3DGlueNode* na = &st.glueNodes[static_cast<size_t>( ab.first )];
		Box3DGlueNode* nb = &st.glueNodes[static_cast<size_t>( ab.second )];
		st.glueSignature -= kGlueCountSalt + glueBondHash( na->body, nb->body );
		auto dropFrom = []( Box3DGlueNode& n, b3dop::BodyHandle other, Box3DJointEntry* bond ) {
			const auto p = std::find( n.partners.begin(), n.partners.end(), other );
			if ( p != n.partners.end() )
				n.partners.erase( p );
			const auto b = std::find( n.bonds.begin(), n.bonds.end(), bond );
			if ( b != n.bonds.end() )
				n.bonds.erase( b );
			return n.bonds.empty();
		};
		if ( dropFrom( *na, nb->body, e ) )
			++st.glueOrphans;
		if ( dropFrom( *nb, na->body, e ) )
			++st.glueOrphans;
		st.glueTouched.push_back( ab.first );
		st.glueTouched.push_back( ab.second );
		const size_t last = st.glueBonds.size() - 1;
		if ( static_cast<size_t>( i ) != last )
		{
			st.glueBonds[static_cast<size_t>( i )] = st.glueBonds[last];
			st.glueBondNodes[static_cast<size_t>( i )] = st.glueBondNodes[last];
			st.glueBonds[static_cast<size_t>( i )]->glueIndex = i;
		}
		st.glueBonds.pop_back();
		st.glueBondNodes.pop_back();
		e->glueIndex = -1;
	}
	st.glueRemoved.clear();
	st.touchGlueBonds();
	++st.glueCutVersion;
	if ( st.glueOrphans * 4 > st.glueNodes.size() )
		st.glueFull = true;
}

namespace
{

// Puts the bonds of the joints made from appended primitives alone (st.jointsAppended) into the lists in place: new
// nodes at the end, the signature, and their nodes in glueTouched for syncCompounds (glueGrown). The bodies of one
// that is not a bond and cannot be carried are tied (planAllGroups' tiedBodies): no compound takes them, so their
// nodes are touched too. One that filters its bodies (filtersBodies) is left to carryCompoundJoints to find.
void addGlueBonds( Box3DSharedState& st )
{
	const size_t nodesBefore = st.glueNodes.size();
	const auto nodeOf = [&st]( b3dop::BodyHandle h ) {
		const auto ins = st.glueNodeOf.try_emplace( h, static_cast<int>( st.glueNodes.size() ) );
		if ( ins.second )
		{
			st.glueNodes.emplace_back();
			st.glueNodes.back().body = h;
		}
		return ins.first->second;
	};
	const auto touch = [&st]( int node ) {
		st.glueTouched.push_back( node );
		st.glueGrown = true;
	};
	for ( Box3DJointEntry* e : st.jointsAppended )
	{
		if ( e->broken || !st.world.isJointValid( e->handle ) )
			continue;
		if ( e->massDependent )
			++st.springEntries;
		if ( inGlueGraph( *e ) && e->extra && e->glueIndex < 0 && e->bodyA && e->bodyB )
		{
			const int a = nodeOf( e->bodyA ), b = nodeOf( e->bodyB );
			st.glueNodes[static_cast<size_t>( a )].partners.push_back( e->bodyB );
			st.glueNodes[static_cast<size_t>( b )].partners.push_back( e->bodyA );
			e->glueIndex = static_cast<int>( st.glueBonds.size() );
			st.glueNodes[static_cast<size_t>( a )].bonds.push_back( e );
			st.glueNodes[static_cast<size_t>( b )].bonds.push_back( e );
			st.glueBonds.push_back( e );
			st.glueBondNodes.emplace_back( a, b );
			st.glueSignature += kGlueCountSalt + glueBondHash( e->bodyA, e->bodyB );
			touch( a );
			touch( b );
			continue;
		}
		// One a compound can carry moves onto it (carryCompoundJoints, which makeJoint's otherJointsMade wakes).
		if ( carriable( *e ) )
			continue;
		for ( const b3dop::BodyHandle h : { e->bodyA, e->bodyB } )
		{
			if ( !h )
				continue;
			if ( st.tiedKnown )
				st.tiedBodies.insert( h );
			const auto n = st.glueNodeOf.find( h );
			if ( n != st.glueNodeOf.end() )
				touch( n->second );
		}
	}
	if ( st.glueNodes.size() != nodesBefore )
		++st.glueNodesVersion;
	st.touchGlueBonds();
}

// Puts the entries appended reads added (st.entriesAppended) into the network lists in place, which stay in
// primitive order: a network's new lines mostly come after its others, else the new ones are sorted and merged in.
// Lists that are to be made again anyway (networkEntriesDirty) are left to that.
void addNetworkEntries( Box3DSharedState& st )
{
	if ( !st.networkEntriesDirty && !st.entriesAppended.empty() )
	{
		const auto byPrim = []( const Box3DJointEntry* a, const Box3DJointEntry* b ) { return a->prim < b->prim; };
		std::vector<std::pair<std::vector<Box3DJointEntry*>*, size_t>> grown; // a list and its size before
		for ( Box3DJointEntry* e : st.entriesAppended )
		{
			std::vector<Box3DJointEntry*>& list = st.networkEntries[e->network];
			const auto seen =
				std::find_if( grown.begin(), grown.end(), [&list]( const auto& g ) { return g.first == &list; } );
			if ( seen == grown.end() )
				grown.emplace_back( &list, list.size() );
			list.push_back( e );
		}
		for ( const auto& g : grown )
		{
			std::vector<Box3DJointEntry*>& list = *g.first;
			const auto mid = list.begin() + static_cast<std::ptrdiff_t>( g.second );
			if ( !std::is_sorted( mid, list.end(), byPrim ) )
				std::sort( mid, list.end(), byPrim );
			if ( mid != list.begin() && byPrim( *mid, *( mid - 1 ) ) )
				std::inplace_merge( list.begin(), mid, list.end(), byPrim );
		}
	}
	st.entriesAppended.clear();
}

} // namespace

bool anyJointNetwork( SIM_ObjectArray& objects )
{
	for ( int i = 0; i < objects.entries(); ++i )
	{
		const SIM_Object* obj = objects( i );
		if ( obj->getConstNamedSubData( kInternalGeometry ) )
			return true;
		for ( const bool inGroup : { true, false } )
			for ( int r = 0; r < obj->getNumRelationships( inGroup ); ++r )
				if ( networkData( obj->getRelationship( inGroup, r ) ) )
					return true;
	}
	return false;
}

void syncJoints( Box3DSharedState& st, SIM_ObjectArray& objects, Box3DJointCounts& counts, const SIM_Solver* solver )
{
	// ---- gather: each Constraint Network relationship once (it is on every
	// object it constrains), and each object's internal ConstraintGeometry ----
	std::vector<NetworkRef> refs;
	std::unordered_set<std::string> seenRels;
	for ( int i = 0; i < objects.entries(); ++i )
	{
		SIM_Object* obj = objects( i );
		for ( const bool inGroup : { true, false } )
			for ( int r = 0; r < obj->getNumRelationships( inGroup ); ++r )
			{
				const SIM_Relationship* rel = obj->getRelationship( inGroup, r );
				if ( !networkData( rel ) )
					continue;
				NetworkRef ref;
				ref.object = obj;
				ref.source.inGroup = inGroup;
				const UT_String relName = rel->getName();
				ref.source.relName = relName.isstring() ? std::string( relName.buffer() ) : std::string();
				if ( ref.source.relName.empty() || !seenRels.insert( ref.source.relName ).second )
					continue;
				ref.key = b3dop::mixHash(
					b3dop::hashBytes( b3dop::kHashSeed, ref.source.relName.data(), ref.source.relName.size() ), 1 );
				refs.push_back( ref );
			}
		if ( obj->getConstNamedSubData( kInternalGeometry ) )
		{
			NetworkRef ref;
			ref.object = obj;
			ref.key = b3dop::mixHash( static_cast<uint64_t>( static_cast<uint32_t>( obj->getObjectId() ) ), 2 );
			refs.push_back( ref );
		}
	}
	counts.networks = static_cast<int>( refs.size() );

	st.glueBroken.clear();

	// Whether any joint may have come or gone since the last sync: a network read
	// again, or one that went away. Without that (and without a joint that broke
	// last step: glueDirty) the removal loop and the Glue graph are left as they
	// are.
	bool changed = false;
	if ( !refs.empty() )
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Reading Networks" );
		// A Spring whose bodies' masses changed since it was made is reprocessed
		// (its Hz and damping ratio follow the masses): the networks to read again.
		// Only while there are Springs (counted by the removal loop last step).
		std::unordered_set<uint64_t> massChanged;
		if ( st.springEntries > 0 )
			st.joints.forEach( [&]( const Box3DJointEntry& e ) {
				if ( e.massDependent && e.extra && !e.broken && st.world.isJointValid( e.handle ) &&
					 ( !sameSideFXBody( e.extra->massA, sideFXBody( st.world, e.bodyA ) ) ||
					   !sameSideFXBody( e.extra->massB, sideFXBody( st.world, e.bodyB ) ) ) )
					massChanged.insert( e.network );
			} );
		// The networks with a joint on a body removed this sync.
		std::unordered_set<uint64_t> removedOn;
		if ( !st.removedBodies.empty() )
		{
			const std::unordered_set<b3dop::BodyHandle> gone( st.removedBodies.begin(), st.removedBodies.end() );
			st.joints.forEach( [&]( const Box3DJointEntry& e ) {
				if ( gone.count( e.bodyA ) || gone.count( e.bodyB ) )
					removedOn.insert( e.network );
			} );
		}
		const Anchors anchors( st, objects );
		for ( const NetworkRef& ref : refs )
			changed |= processNetwork( st, ref, anchors, massChanged.count( ref.key ) != 0,
									   removedOn.count( ref.key ) != 0, counts );
	}
	for ( const auto& kv : st.jointNetworks )
		changed = changed || kv.second.visited != st.syncStamp;

	// ---- remove: joints whose primitive or network went away; list the Glue
	// bonds and count the Springs of the rest ----
	// Bonds that only broke are taken out of the lists in place, and those of
	// joints made from appended lines alone are put in.
	const bool rebuild = changed || st.glueFull || ( st.glueDirty && st.glueRemoved.empty() );
	if ( !rebuild && ( st.glueDirty || !st.jointsAppended.empty() ) )
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Updating Glue Graph" );
		if ( st.glueDirty )
		{
			st.glueDirty = false;
			removeGlueBonds( st );
		}
		addGlueBonds( st );
	}
	else if ( rebuild )
	{
		UT_PerfMonAutoSolveEvent perf( solver, "Pre-Solve}/{Updating Constraints}/{Updating Glue Graph" );
		st.glueDirty = false;
		st.glueFull = false;
		st.touchGlueBonds();
		st.glueRemoved.clear();
		st.glueTouched.clear();
		st.glueOrphans = 0;
		st.networkEntriesDirty = true; // joints may have come or gone
		st.groupsRecheck = true;	   // a piece may have gained or lost a joint
		st.glueGroupKnown = false;	   // by node: the same bonds can list them in another order
		st.glueNodes.clear();
		st.glueNodeOf.clear();
		++st.glueNodesVersion;
		++st.glueCutVersion;
		st.glueBonds.clear();
		st.glueBondNodes.clear();
		auto nodeOf = [&st]( b3dop::BodyHandle h ) {
			const auto ins = st.glueNodeOf.try_emplace( h, static_cast<int>( st.glueNodes.size() ) );
			if ( ins.second )
			{
				st.glueNodes.emplace_back();
				st.glueNodes.back().body = h;
			}
			return ins.first->second;
		};
		size_t springs = 0;
		st.joints.forEach( [&]( Box3DJointEntry& e ) {
			const auto net = st.jointNetworks.find( e.network );
			const bool live = net != st.jointNetworks.end() && net->second.visited == st.syncStamp &&
							  e.stamp == net->second.liveStamp;
			e.glueIndex = -1;
			if ( live )
			{
				if ( e.massDependent && !e.broken )
					++springs;
				// Glue to the world is not a bond (Bullet does not support it either).
				if ( inGlueGraph( e ) && e.extra && !e.broken && e.bodyA && e.bodyB &&
					 st.world.isJointValid( e.handle ) )
				{
					const int a = nodeOf( e.bodyA ), b = nodeOf( e.bodyB );
					st.glueNodes[static_cast<size_t>( a )].partners.push_back( e.bodyB );
					st.glueNodes[static_cast<size_t>( b )].partners.push_back( e.bodyA );
					e.glueIndex = static_cast<int>( st.glueBonds.size() );
					st.glueNodes[static_cast<size_t>( a )].bonds.push_back( &e );
					st.glueNodes[static_cast<size_t>( b )].bonds.push_back( &e );
					st.glueBonds.push_back( &e );
					st.glueBondNodes.emplace_back( a, b );
				}
				return;
			}
			dropCarried( st.world, e );
			if ( st.world.isJointValid( e.handle ) )
			{
				st.world.destroyJoint( e.handle );
				++counts.removed;
			}
			releaseWorldAnchor( st, e );
			if ( e.reaimListed )
				st.reaimEntries.erase( std::remove( st.reaimEntries.begin(), st.reaimEntries.end(), &e ),
									   st.reaimEntries.end() );
			st.joints.erase( e );
		} );
		st.springEntries = springs;
		st.glueSignature = st.computeGlueSignature();
	}
	st.jointsAppended.clear();
	addNetworkEntries( st );
	for ( auto it = st.jointNetworks.begin(); it != st.jointNetworks.end(); )
		it = ( it->second.visited == st.syncStamp ) ? std::next( it ) : st.jointNetworks.erase( it );
}

void releaseWorldAnchor( Box3DSharedState& st, Box3DJointEntry& e )
{
	if ( !e.anchorBody )
		return;
	st.world.destroyBody( e.anchorBody );
	e.anchorBody = 0;
	st.anchorEntries.erase( std::remove( st.anchorEntries.begin(), st.anchorEntries.end(), &e ),
							st.anchorEntries.end() );
}

void driveWorldAnchors( Box3DSharedState& st )
{
	b3dop::Box3DWorld& w = st.world;
	// A joint that broke (or went with a body) leaves its anchor body behind.
	for ( size_t i = st.anchorEntries.size(); i-- > 0; )
	{
		Box3DJointEntry& e = *st.anchorEntries[i];
		if ( e.broken || !w.isJointValid( e.handle ) )
			releaseWorldAnchor( st, e );
	}
	for ( Box3DJointEntry* e : st.anchorEntries )
	{
		const Box3DJointExtra& x = *e->extra;
		b3dop::JointFrame now;
		if ( !w.getTransformByHandle( e->anchorBody, now.pos, now.rot ) )
			continue;
		float q[4] = { x.anchorTarget.rot[0], x.anchorTarget.rot[1], x.anchorTarget.rot[2], x.anchorTarget.rot[3] };
		b3dop::sanitizeQuat( q );
		// An anchor that stays put is stopped without waking its body (a target
		// wakes it, which would keep it and its piece awake for good).
		if ( !frameEdited( x.anchorTarget, now ) || !( st.stepDt > 0.0f ) )
		{
			const float zero[3] = { 0.0f, 0.0f, 0.0f };
			w.setVelocityByHandle( e->anchorBody, zero, zero );
			continue;
		}
		// Reached by the end of the frame.
		w.setTargetTransformByHandle( e->anchorBody, x.anchorTarget.pos, q, st.stepDt );
		const b3dop::BodyHandle other = e->anchorOnA ? e->bodyB : e->bodyA;
		if ( other )
			w.wakeByHandle( other );
	}
}

bool jointLocalFramesOf( const b3dop::Box3DWorld& world, const Box3DJointEntry& e, b3dop::JointFrame& a,
						 b3dop::JointFrame& b )
{
	if ( !world.jointLocalFrames( e.handle, a, b ) )
		return false;
	if ( e.anchorBody )
	{
		b3dop::JointFrame& f = e.anchorOnA ? a : b;
		b3dop::JointFrame inWorld;
		if ( world.localToWorld( e.anchorBody, f, inWorld ) )
			f = inWorld;
	}
	return true;
}

void driveJointMotors( Box3DSharedState& st )
{
	// Every network's motors in one list, driven on the thread pool: a motor reads
	// its own joint and two bodies and sets its own joint. What wakes a body is not
	// thread safe, so it is left to a pass after.
	thread_local std::vector<Box3DJointEntry*> entryStore;
	thread_local std::vector<char> wakeStore;
	std::vector<Box3DJointEntry*>& entries = entryStore;
	std::vector<char>& wakes = wakeStore;
	entries.clear();
	for ( auto& kv : st.jointNetworks )
		entries.insert( entries.end(), kv.second.motorEntries.begin(), kv.second.motorEntries.end() );
	if ( entries.empty() )
		return;
	wakes.assign( entries.size(), 0 );
	b3dop::Box3DWorld& w = st.world;
	const float dt = st.stepDt;
	Box3DJointEntry* const* const list = entries.data();
	char* const wake = wakes.data();
	const auto drive = [&w, dt, list, wake]( size_t i ) {
		Box3DJointEntry* e = list[i];
		// On a parked piece the copy on its compound is driven (carryCompoundJoints): its frames are where the
		// joint's are, and its bodies are the ones that move.
		const b3dop::JointHandle h = activeJoint( *e );
		if ( e->broken || !e->extra || e->type != b3dop::JointType::Spherical || !w.isJointValid( h ) )
			return;
		Box3DJointExtra& x = *e->extra;
		b3dop::JointFrame fa, fb;
		if ( !x.motor.on || !w.jointWorldFrames( h, fa, fb ) )
		{
			if ( x.motorDriven )
			{
				const float zero[3] = { 0.0f, 0.0f, 0.0f };
				w.setSphericalMotor( h, false, zero, 0.0f );
				x.motorDriven = false;
			}
			return;
		}
		// Frame B relative to frame A now: what the motor turns.
		float inv[4], rel[4];
		b3dop::quatConj( fa.rot, inv );
		b3dop::quatMul( inv, fb.rot, rel );
		b3dop::sanitizeQuat( rel );
		float v[3];
		b3dop::coneTwistMotorVelocity( x.motor, rel, dt, v );
		// The bodies matter only to a motor whose strength follows their inertia.
		b3dop::SideFXBody bodyA, bodyB;
		if ( x.motor.normalize && x.motor.maxImpulse > 0.0f )
		{
			bodyA = sideFXBodyAbout( w, e->carried ? x.carriedA : e->bodyA, fa.pos );
			bodyB = sideFXBodyAbout( w, e->carried ? x.carriedB : e->bodyB, fb.pos );
		}
		const float torque = b3dop::coneTwistMotorTorque( x.motor, bodyA, bodyB, dt );
		x.motorDriven = w.setSphericalMotor( h, true, v, torque );
		// A motor that turns the joint wakes its bodies; one that only holds (or
		// has arrived) lets them sleep.
		if ( v[0] * v[0] + v[1] * v[1] + v[2] * v[2] > kMotorWakeSpeed * kMotorWakeSpeed )
			wake[i] = 1;
	};
	box3dParallelFor( entries.size(), drive, box3dsolver::minParallelMotors(), 64 );
	for ( size_t i = 0; i < entries.size(); ++i )
		if ( wakes[i] )
		{
			const Box3DJointEntry& e = *entries[i];
			const bool carried = e.carried && e.extra;
			for ( const b3dop::BodyHandle h :
				  { carried ? e.extra->carriedA : e.bodyA, carried ? e.extra->carriedB : e.bodyB } )
				if ( h )
					w.wakeByHandle( h );
		}
}

void reaimJoints( Box3DSharedState& st )
{
	// An entry whose joint is gone or no longer re-aimed leaves the list.
	st.reaimEntries.erase( std::remove_if( st.reaimEntries.begin(), st.reaimEntries.end(),
										   [&]( Box3DJointEntry* e ) {
											   const bool keep =
												   e->reaim && !e->broken && st.world.isJointValid( e->handle );
											   if ( !keep && !e->reaim )
												   e->reaimListed = false;
											   return !e->reaim;
										   } ),
						   st.reaimEntries.end() );
	for ( Box3DJointEntry* e : st.reaimEntries )
	{
		if ( e->broken || !st.world.isJointValid( e->handle ) )
			continue;
		// A joint nothing moves is left alone (moving its frame would wake it).
		if ( !( ( e->bodyA && st.world.isAwakeByHandle( e->bodyA ) ) ||
				( e->bodyB && st.world.isAwakeByHandle( e->bodyB ) ) ) )
			continue;
		double shift[3] = { e->adjA.pos[0], e->adjA.pos[1], e->adjA.pos[2] };
		if ( st.world.reaimJointFrameA( e->handle, e->reaimRest, b3dop::kSideFXAimMinDistance, shift ) )
			std::copy( shift, shift + 3, e->adjA.pos );
	}
}
