// Box3DAgent.cpp
//
// Crowd agents as ragdolls: one body per rig transform that has a shape in the agent's
// collision layer (docs/agents/agent-ragdolls.md). An agent point is a ragdoll when its
// `active_agent` array has elements; the point itself gets no body (a ragdoll agent is
// not a piece). Also writes the per-transform arrays and the agent's pose back
// (writeAgentArrays).
#include "solver/Box3DAgent.h"

#include "core/Box3DAffectorMath.h" // mulMatrix4
#include "solver/Box3DPointBody.h"
#include "solver/Box3DPointSync.h"
#include "solver/Box3DShapeBuild.h"
#include "solver/Box3DSolverInternal.h"
#include "solver/Box3DWholeObject.h"

#include <GA/GA_PrimitiveTypes.h>
#include <GEO/GEO_Primitive.h>
#include <GU/GU_Agent.h>
#include <GU/GU_AgentDefinition.h>
#include <GU/GU_AgentLayer.h>
#include <GU/GU_AgentRig.h>
#include <GU/GU_AgentShapeLib.h>
#include <UT/UT_Matrix3.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_Quaternion.h>
#include <algorithm>
#include <array>
#include <vector>

namespace box3dsolver
{

namespace
{

// The bodies of one agent point take ids above every point id: the point's id
// times kAgentTransforms plus the rig transform's index.
constexpr int64_t kAgentIdBase = static_cast<int64_t>( 1 ) << 40;
constexpr int64_t kAgentTransforms = 4096;

// Bullet's `mass_agent` for the Agent Collision Layer's capsule shape (a Tube
// primitive with a `tubeCapt` attribute) is this times the density times its
// volume (the Tube's `measuredvolume`, its cylinder, in the agent's units):
// measured on the mocap biped of the PinnedRagdolls and PartialRagdolls
// examples, the same for every shape of it and for capsules twice as long; not
// derived. For a sphere, box or Custom shape (a Tube in one included) it is the
// density times the volume (measured the same way).
constexpr double kAgentMassScale = 5.0 / 3.0;

// The shape's own volume is used for its mass while it is within these of its
// hull's (planBody), else the hull's.
constexpr double kMinVolumeOfHull = 0.05;
constexpr double kMaxVolumeOfHull = 1.5;

const GU_Agent* agentOf( const GU_PrimPacked* prim )
{
	return prim ? dynamic_cast<const GU_Agent*>( prim->sharedImplementation() ) : nullptr;
}

int64_t agentBodyId( int64_t pointId, int transform )
{
	return kAgentIdBase + pointId * kAgentTransforms + transform;
}

// One rig transform with a collision shape: its geometry in the transform's own
// space (a Tube primitive on one point, which is the body's centre of mass).
struct TransformShape
{
	int transform = -1;
	GU_ConstDetailHandle geometry;
};

// The shapes of the agent's first collision layer, one per transform with a
// shape (a second shape on a transform is left out). False: no collision layer.
bool collectShapes( const GU_Agent& agent, std::vector<TransformShape>& out )
{
	const UT_Array<GU_AgentLayerConstPtr>& layers = agent.getCollisionLayers();
	if ( layers.entries() == 0 || !layers( 0 ) )
		return false;
	const GU_AgentShapeLibConstPtr& lib = agent.definition().shapeLibrary();
	if ( !lib )
		return false;
	const int count = static_cast<int>( agent.transformCount() );
	std::vector<char> seen( static_cast<size_t>( std::max( count, 0 ) ), 0 );
	for ( const GU_AgentLayer::ShapeBinding& b : *layers( 0 ) )
	{
		const int t = b.transformId();
		if ( t < 0 || t >= count || seen[static_cast<size_t>( t )] || !b.shape() )
			continue;
		TransformShape s;
		s.transform = t;
		s.geometry = b.shape()->shapeGeometry( *lib );
		if ( !s.geometry.isValid() )
			continue;
		seen[static_cast<size_t>( t )] = 1;
		out.push_back( std::move( s ) );
	}
	return !out.empty();
}

// The body of one transform: its pose is the transform's world pose (the
// agent's own transform times the transform's world transform in the agent)
// with the origin at the shape's point.
struct BodyPlan
{
	Box3DBodyPose pose;
	BuiltShapes shapes;
	// The shape's own volume (a Tube's, exactly, not its sampled hull's) in the
	// body's units, and what Bullet's `mass_agent` is of the density times it.
	double volume = 0.0;
	double massScale = 1.0;
};

// Where the body's centre is in the shape's own space, as Bullet has it: the
// point of a lone Tube or Sphere primitive, else the centroid of the convex
// hull of the shape's points, packed geometry unpacked as its hull is built (a
// box's centre; Bullet samples a Custom shape's and lands near it), else, for
// a flat shape, the centre of its bounding box.
void shapeCentre( const GU_Detail& sgdp, double out[3] )
{
	if ( sgdp.getNumPrimitives() == 1 && sgdp.getNumPoints() == 1 &&
		 sgdp.countPrimitiveType( GA_PRIMTUBE ) + sgdp.countPrimitiveType( GA_PRIMSPHERE ) == 1 )
	{
		box3dPos( &sgdp, *GA_Iterator( sgdp.getPointRange() ), out );
		return;
	}
	static const double kIdentity[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
	geometryCentreOfMass( &sgdp, kIdentity, out );
}

// The Agent Collision Layer's capsule shape: a Tube with a `tubeCapt`
// attribute (a Tube in a Custom shape has none).
bool layerCapsule( const GU_Detail& sgdp )
{
	return sgdp.countPrimitiveType( GA_PRIMTUBE ) > 0 && sgdp.findPrimitiveAttribute( "tubeCapt" ) != nullptr;
}

// The body of a shape at its transform's world matrix `world4`, centred on
// `pivot` (shapeCentre's, in the shape's own space).
bool planBody( b3dop::Box3DWorld& world, const TransformShape& shape, const double world4[16], const double pivot[3],
			   BodyPlan& out )
{
	GU_DetailHandleAutoReadLock lock( shape.geometry );
	const GU_Detail* sgdp = lock.getGdp();
	if ( !sgdp || sgdp->getNumPoints() == 0 )
		return false;
	// The transform's world matrix M carries the agent's units: the body's
	// rotation R (splitPackedMatrix's) times a scale, and any shear or mirroring.
	// The shape's points are in the transform's own space, so the body-local
	// points are those times M times R transposed, which keeps all of it (but a
	// Sphere primitive, which stays round, sized by M's first row).
	double m3[9], scale[3];
	b3dop::upper3x3( world4, m3 );
	if ( !splitPackedMatrix( m3, out.pose.rot, scale ) )
		return false;
	UT_DMatrix3 rot;
	UT_QuaternionD( out.pose.rot[0], out.pose.rot[1], out.pose.rot[2], out.pose.rot[3] ).getRotationMatrix( rot );
	double toBody[16] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };
	for ( int i = 0; i < 3; ++i )
		for ( int j = 0; j < 3; ++j )
			for ( int k = 0; k < 3; ++k )
				toBody[i * 4 + j] += m3[i * 3 + k] * rot( static_cast<unsigned>( j ), static_cast<unsigned>( k ) );
	double bodyPivot[3];
	b3dop::xformPoint( toBody, pivot, bodyPivot );
	out.shapes = buildWholeObjectShapes( world, sgdp, toBody, bodyPivot, b3dop::ShapeType::Convex, false );
	if ( out.shapes.pieces.empty() )
		return false;
	// Each primitive's volume about one point: a closed polygon mesh's faces sum
	// to its volume, a Tube's or Sphere's is its own. Faces that do not close a
	// volume, or close it with mixed winding, sum to something far from the
	// hull's (at most it, a sampled Tube's a little less): then the hull's.
	for ( GA_Iterator it( sgdp->getPrimitiveRange() ); !it.atEnd(); ++it )
		out.volume += sgdp->getGEOPrimitive( *it )->calcVolume( UT_Vector3( 0, 0, 0 ) );
	const double det = m3[0] * ( m3[4] * m3[8] - m3[5] * m3[7] ) - m3[1] * ( m3[3] * m3[8] - m3[5] * m3[6] ) +
					   m3[2] * ( m3[3] * m3[7] - m3[4] * m3[6] );
	out.volume = std::fabs( out.volume * det );
	const double hull = out.shapes.totalVolume;
	if ( !( out.volume > kMinVolumeOfHull * hull && out.volume < kMaxVolumeOfHull * hull ) )
		out.volume = hull;
	out.massScale = layerCapsule( *sgdp ) ? kAgentMassScale : 1.0;
	b3dop::xformPoint( world4, pivot, out.pose.pos );
	return true;
}

// The shape's point in its transform's own space: the body's centre of mass.
bool shapePivot( const TransformShape& shape, double out[3] )
{
	GU_DetailHandleAutoReadLock lock( shape.geometry );
	const GU_Detail* sgdp = lock.getGdp();
	if ( !sgdp || sgdp->getNumPoints() == 0 )
		return false;
	shapeCentre( *sgdp, out );
	return true;
}

// The frame an anchor on a transform with this world matrix has.
Box3DAgentFrame frameOf( const double world4[16] )
{
	Box3DAgentFrame frame;
	double m3[9], sc[3];
	b3dop::upper3x3( world4, m3 );
	float q[4];
	if ( splitPackedMatrix( m3, q, sc ) )
		frame.rot = { q[0], q[1], q[2], q[3] };
	const double det = m3[0] * ( m3[4] * m3[8] - m3[5] * m3[7] ) - m3[1] * ( m3[3] * m3[8] - m3[5] * m3[6] ) +
					   m3[2] * ( m3[3] * m3[7] - m3[4] * m3[6] );
	frame.mirrored = det < 0.0;
	return frame;
}

// The agent's rig at rest, from its transforms' world matrices now (`now`).
// Its first bodies are made at rest, so rest is now, unless the point's arrays
// (pivot_agent, trans_agent, orient_agent, mass_agent, as writeAgentArrays
// writes them) describe the pose it has now: a simulation reloaded or rebuilt
// mid-way. Then each transform is moved back by the motion since rest of its
// body, or of its closest ancestor's (the inverse of writeAgentPose: axes
// times the turn's transpose, origin less the body's centre now, turned back,
// plus its centre at rest), so its bodies, arrays and pose carry on. True when
// the arrays were used: the bodies then also start at v_agent / w_agent.
bool restOfAgent( const GU_Detail* gdp, GA_Offset off, const GU_AgentRig& rig,
				  const std::vector<std::array<double, 16>>& now, const std::vector<TransformShape>& shapes,
				  Box3DAgentRest& rest )
{
	rest.world = now;
	const size_t n = now.size();
	// Each shape's centre, once for the agent (a hull for most shapes).
	rest.pivots.assign( n, { 0.0, 0.0, 0.0 } );
	rest.hasPivot.assign( n, 0 );
	for ( const TransformShape& shape : shapes )
	{
		const size_t t = static_cast<size_t>( shape.transform );
		if ( t < n && shapePivot( shape, rest.pivots[t].data() ) )
			rest.hasPivot[t] = 1;
	}
	const auto arrayOf = [&]( const char* name, UT_Fpreal32Array& out ) {
		const GA_ROHandleFA h( gdp->findFloatArray( GA_ATTRIB_POINT, name ) );
		if ( h.isValid() )
			h.get( off, out );
		return h.isValid();
	};
	UT_Fpreal32Array pivot, trans, orient, mass;
	const bool arrays = arrayOf( "pivot_agent", pivot ) && arrayOf( "trans_agent", trans ) &&
						arrayOf( "orient_agent", orient ) && arrayOf( "mass_agent", mass ) &&
						static_cast<size_t>( pivot.entries() ) >= 3 * n &&
						static_cast<size_t>( trans.entries() ) >= 3 * n &&
						static_cast<size_t>( orient.entries() ) >= 4 * n && static_cast<size_t>( mass.entries() ) >= n;
	bool any = false;
	for ( const TransformShape& shape : shapes )
	{
		const size_t t = static_cast<size_t>( shape.transform );
		double centre[3];
		if ( !arrays || t >= n || !( mass( static_cast<exint>( t ) ) > 0.0f ) || !rest.hasPivot[t] )
			continue;
		b3dop::xformPoint( now[t].data(), rest.pivots[t].data(), centre );
		double d2 = 0.0, scale = 1.0;
		for ( int k = 0; k < 3; ++k )
		{
			const double at = static_cast<double>( pivot( static_cast<exint>( 3 * t + k ) ) ) +
							  static_cast<double>( trans( static_cast<exint>( 3 * t + k ) ) );
			d2 += ( centre[k] - at ) * ( centre[k] - at );
			scale = std::max( scale, std::fabs( at ) );
		}
		if ( d2 > ( 1e-3 * scale ) * ( 1e-3 * scale ) )
			return false; // the arrays are of another pose: rest is now
		any = true;
	}
	if ( !any )
		return false;
	for ( size_t t = 0; t < n; ++t )
	{
		exint b = static_cast<exint>( t );
		while ( b >= 0 && !( mass( b ) > 0.0f ) )
			b = rig.parentIndex( b );
		if ( b < 0 )
			continue;
		const UT_QuaternionD q( orient( 4 * b ), orient( 4 * b + 1 ), orient( 4 * b + 2 ), orient( 4 * b + 3 ) );
		UT_Matrix3D turn;
		q.getRotationMatrix( turn );
		const double at[3] = { static_cast<double>( pivot( 3 * b ) + trans( 3 * b ) ),
							   static_cast<double>( pivot( 3 * b + 1 ) + trans( 3 * b + 1 ) ),
							   static_cast<double>( pivot( 3 * b + 2 ) + trans( 3 * b + 2 ) ) };
		const double from[3] = { static_cast<double>( pivot( 3 * b ) ), static_cast<double>( pivot( 3 * b + 1 ) ),
								 static_cast<double>( pivot( 3 * b + 2 ) ) };
		const std::array<double, 16>& m = now[t];
		std::array<double, 16>& out = rest.world[t];
		// A row-vector v moved back: v * turn^T, so out = m * turn^T per row.
		for ( int r = 0; r < 4; ++r )
		{
			const double v[3] = { r < 3 ? m[static_cast<size_t>( r * 4 )] : m[12] - at[0],
								  r < 3 ? m[static_cast<size_t>( r * 4 + 1 )] : m[13] - at[1],
								  r < 3 ? m[static_cast<size_t>( r * 4 + 2 )] : m[14] - at[2] };
			for ( int k = 0; k < 3; ++k )
				out[static_cast<size_t>( r * 4 + k )] =
					v[0] * turn( k, 0 ) + v[1] * turn( k, 1 ) + v[2] * turn( k, 2 ) + ( r < 3 ? 0.0 : from[k] );
		}
	}
	return true;
}

} // namespace

namespace
{

// An animated transform's kinematic body to where the animation has the
// transform now (its shape's point through the transform's matrix), reached
// over the step as Box3D drives a kinematic body to a target, so it moves with
// the animation's velocity; when the animation stops, that velocity is
// cleared. `retyped`: the body was simulated until now, so the velocity it had
// then goes too (else it would coast on it for a step).
void followAnimation( b3dop::Box3DWorld& world, const double local[3], const double now4[16], float stepDt,
					  bool retyped, Box3DBodyMirror& entry )
{
	double m3[9], sc[3];
	Box3DBodyPose target;
	b3dop::upper3x3( now4, m3 );
	if ( !splitPackedMatrix( m3, target.rot, sc ) )
		return;
	b3dop::xformPoint( now4, local, target.pos );
	double d2 = 0.0;
	for ( int k = 0; k < 3; ++k )
		d2 += ( target.pos[k] - entry.pos[k] ) * ( target.pos[k] - entry.pos[k] );
	if ( d2 > 1e-14 || b3dop::quatsDiffer( target.rot, entry.rot ) )
	{
		world.setTargetTransform( entry.handle, target.pos, target.rot, stepDt );
		entry.setPose( target );
		entry.driven = true;
	}
	else if ( entry.driven || retyped )
	{
		const float zero[3] = { 0.0f, 0.0f, 0.0f };
		world.setVelocity( entry.handle, zero, zero );
		entry.driven = false;
	}
}

} // namespace

bool hasAgentPrims( const GU_Detail* gdp )
{
	return gdp && gdp->countPrimitiveType( GU_Agent::typeId() ) > 0;
}

bool isAgentPrim( const PackedInfo& pk )
{
	return pk.prim && pk.prim->getTypeId() == GU_Agent::typeId();
}

bool isRagdollAgent( const PackedInfo& pk, const GA_ROHandleIA& active, GA_Offset off )
{
	if ( !pk.prim || !active.isValid() || !agentOf( pk.prim ) )
		return false;
	UT_Int32Array values;
	active.get( off, values );
	return values.entries() > 0;
}

namespace
{

// The first collision layer and the shape library the agent's shapes come from.
// The rest keeps them (Box3DAgentRest::layerHold), so their addresses, which tell
// whether they changed, cannot be reused by others while they are cached. False:
// it has none.
bool shapeSources( const GU_Agent& agent, GU_AgentLayerConstPtr& layer, GU_AgentShapeLibConstPtr& lib )
{
	const UT_Array<GU_AgentLayerConstPtr>& layers = agent.getCollisionLayers();
	if ( layers.entries() == 0 || !layers( 0 ) )
		return false;
	const GU_AgentShapeLibConstPtr& shapeLib = agent.definition().shapeLibrary();
	if ( !shapeLib )
		return false;
	layer = layers( 0 );
	lib = shapeLib;
	return true;
}

// The names an agent holds in the object's agentByName, agentRest and
// agentWithoutBody, taken out again: an entry only if it is still the agent's
// own (a second agent of the same name may hold it).
void releaseAgentNames( Box3DObjectSync& os, Box3DAgentRest& rest )
{
	for ( size_t t = 0; t < rest.names.size(); ++t )
	{
		const std::string& name = rest.names[t];
		const auto anchor = os.agentRest.find( name );
		if ( anchor != os.agentRest.end() && anchor->second.rest == &rest )
			os.agentRest.erase( anchor );
		if ( t >= rest.registered.size() || !rest.registered[t] )
			continue;
		if ( rest.owners[t] )
		{
			const auto byName = os.agentByName.find( name );
			if ( byName != os.agentByName.end() && byName->second == rest.owners[t] )
				os.agentByName.erase( byName );
		}
		else
			os.agentWithoutBody.erase( name );
	}
	rest.names.clear();
	rest.registered.clear();
	rest.owners.clear();
	rest.namesOf.clear();
	rest.nameStamp = 0;
}

// Brings the names the agent holds up to date with the bodies its transforms
// map to now (`owners`: per transform the body of its own or of its closest
// ancestor's that has one, else null). The names are made once, and a step in
// which no transform changed hands touches no map.
void updateAgentNames( Box3DObjectSync& os, Box3DAgentRest& rest, const GU_AgentRig& rig, const std::string& agentName,
					   const std::vector<Box3DBodyMirror*>& owners, uint64_t stamp )
{
	const size_t n = owners.size();
	if ( rest.names.size() != n || rest.namesOf != agentName )
	{
		releaseAgentNames( os, rest );
		rest.namesOf = agentName;
		rest.names.resize( n );
		rest.registered.assign( n, 0 );
		rest.owners.assign( n, nullptr );
		for ( size_t t = 0; t < n; ++t )
		{
			rest.names[t] = agentName + "/" + std::string( rig.transformName( static_cast<exint>( t ) ).c_str() );
			os.agentRest[rest.names[t]] = { &rest, t };
		}
	}
	for ( size_t t = 0; t < n; ++t )
	{
		if ( rest.registered[t] && rest.owners[t] == owners[t] )
			continue;
		const std::string& name = rest.names[t];
		if ( rest.registered[t] )
		{
			if ( rest.owners[t] )
			{
				const auto byName = os.agentByName.find( name );
				if ( byName != os.agentByName.end() && byName->second == rest.owners[t] )
					os.agentByName.erase( byName );
			}
			else
				os.agentWithoutBody.erase( name );
		}
		if ( owners[t] )
		{
			// A name another agent holds stays that agent's (the first wins): this one
			// is tried again next scan, as the other may let go of it.
			const auto [held, inserted] = os.agentByName.emplace( name, owners[t] );
			if ( !inserted && held->second != owners[t] )
			{
				rest.registered[t] = 0;
				continue;
			}
		}
		else
			os.agentWithoutBody.insert( name );
		rest.owners[t] = owners[t];
		rest.registered[t] = 1;
	}
	rest.nameStamp = stamp;
}

// One agent's shapes and transforms as a scan reads them: each part on first use
// only, as a step in which nothing changed needs neither.
class AgentReader
{
public:
	AgentReader( const GU_Agent& agent, const GU_PrimPacked& prim )
		: myAgent( agent )
		, myPrim( prim )
	{
	}

	// The shapes themselves (their geometry), only read to make bodies and the
	// rest. False: none.
	bool readShapes()
	{
		if ( !myHaveShapes )
			myHaveShapes = collectShapes( myAgent, myShapes );
		return myHaveShapes;
	}
	const std::vector<TransformShape>& shapes() const
	{
		return myShapes;
	}
	const TransformShape* shapeOf( int transform )
	{
		if ( readShapes() )
			for ( const TransformShape& shape : myShapes )
				if ( shape.transform == transform )
					return &shape;
		return nullptr;
	}

	bool readTransforms()
	{
		return myAgent.computeWorldTransforms( myXforms ) && myXforms;
	}
	size_t transformCount() const
	{
		return static_cast<size_t>( myXforms->size() );
	}
	// The agent's transforms in the object's space: each one's world transform
	// in the agent times the agent's own (row vectors). After readTransforms.
	const std::vector<std::array<double, 16>>& now()
	{
		if ( myHaveNow )
			return myNow;
		myHaveNow = true;
		myNow.resize( transformCount() );
		double full[16];
		fetchFull4( myPrim, full );
		for ( size_t t = 0; t < myNow.size(); ++t )
		{
			double local[16];
			box3dToArray( ( *myXforms )( static_cast<exint>( t ) ), local );
			b3dop::mulMatrix4( local, full, myNow[t].data() );
		}
		return myNow;
	}

private:
	const GU_Agent& myAgent;
	const GU_PrimPacked& myPrim;
	std::vector<TransformShape> myShapes;
	bool myHaveShapes = false;
	GU_Agent::Matrix4ArrayConstPtr myXforms;
	std::vector<std::array<double, 16>> myNow;
	bool myHaveNow = false;
};

// One scan of an object's agents (syncAgentBodies).
class AgentScan
{
public:
	AgentScan( Box3DSharedState& st, Box3DObjectSync& os, int objectId, const GU_Detail* gdp, const PointAttrs& a,
			   const b3dop::BodySettings& node, SyncCounts& c )
		: myState( st )
		, myWorld( st.world )
		, mySync( os )
		, myObjectId( objectId )
		, myGdp( gdp )
		, myAttrs( a )
		, myNode( node )
		, myCounts( c )
		, myActive( gdp->findIntArray( GA_ATTRIB_POINT, "active_agent" ) )
		, myMassArrays( gdp->findFloatArray( GA_ATTRIB_POINT, "mass_agent" ) )
		, myPrimName( gdp, GA_ATTRIB_PRIMITIVE, "name" )
		, myPointName( gdp, GA_ATTRIB_POINT, "name" )
	{
	}

	void noteNotRagdoll( const Box3DPointSlot& s );
	void syncRagdoll( const Box3DPointSlot& s );
	void finish();

private:
	// A ragdoll while its bodies are synced.
	struct Ragdoll
	{
		const Box3DPointSlot& slot;
		AgentReader& reader;
		Box3DAgentRest& rest;
		bool restored; // the rest came from the arrays: so do velocities
		// What a new body is made with: read once for the agent, and only if one is.
		b3dop::BodyProps props;
		bool haveProps = false;
	};

	std::string agentName( const Box3DPointSlot& s ) const;
	Box3DAgentRest& makeRest( const Box3DPointSlot& s, const GU_AgentRig& rig, const std::string& name,
							  AgentReader& reader, bool& restored );
	Box3DAgentRecord& nextRecord( const Box3DPointSlot& s, size_t transforms );
	Box3DBodyMirror* syncBody( Ragdoll& r, int t );
	Box3DBodyMirror* createBody( Ragdoll& r, int t, b3dop::BodySettings::Type want, uint64_t key );
	void restoreVelocity( GA_Offset off, int t, Box3DBodyMirror& entry );
	void updateBody( Ragdoll& r, int t, b3dop::BodySettings::Type want, Box3DBodyMirror& entry );
	void stampBody( Box3DBodyMirror& entry, int64_t pointId );
	void updateOwners( const Box3DAgentRecord& record, const std::vector<int>& parents );

	Box3DSharedState& myState;
	b3dop::Box3DWorld& myWorld;
	Box3DObjectSync& mySync;
	const int myObjectId;
	const GU_Detail* myGdp;
	const PointAttrs& myAttrs;
	const b3dop::BodySettings& myNode;
	SyncCounts& myCounts;
	const GA_ROHandleIA myActive;
	const GA_ROHandleFA myMassArrays;
	const GA_ROHandleS myPrimName;
	const GA_ROHandleS myPointName;
	size_t myRecordCount = 0;
	// Reused from one agent to the next: its active_agent, and per transform the
	// body a constraint naming it joins (updateOwners).
	UT_Int32Array myFlags;
	std::vector<Box3DBodyMirror*> myOwners;
};

// What constraints call the agent: its primitive's `name`, else its point's.
std::string AgentScan::agentName( const Box3DPointSlot& s ) const
{
	std::string name;
	if ( myPrimName.isValid() )
		name = myPrimName.get( static_cast<GA_Offset>( s.primOff ) );
	if ( name.empty() && myPointName.isValid() )
		name = myPointName.get( s.off );
	return name;
}

// An agent with no bodies: a constraint naming it makes no joint.
void AgentScan::noteNotRagdoll( const Box3DPointSlot& s )
{
	const std::string name = agentName( s );
	if ( name.empty() )
		return;
	mySync.agentsNotRagdoll.insert( name );
	// Bodies still listed in its arrays: it was a ragdoll (they stay as
	// they were last written when it leaves the state, as Bullet's).
	UT_Fpreal32Array mass;
	if ( myMassArrays.isValid() )
		myMassArrays.get( s.off, mass );
	if ( std::any_of( mass.begin(), mass.end(), []( float m ) { return m > 0.0f; } ) )
		mySync.agentsLeftRagdoll.insert( name );
}

void AgentScan::syncRagdoll( const Box3DPointSlot& s )
{
	const GA_Primitive* gp = myGdp->getPrimitive( static_cast<GA_Offset>( s.primOff ) );
	const GU_PrimPacked* prim =
		gp && GU_PrimPacked::isPackedPrimitive( *gp ) ? static_cast<const GU_PrimPacked*>( gp ) : nullptr;
	const GU_Agent* agent = agentOf( prim );
	if ( !agent )
		return;
	// Still in the crowd, whether or not its bodies can be made this scan.
	const auto restIt = mySync.agentRestWorld.find( s.bid );
	Box3DAgentRest* rest = restIt != mySync.agentRestWorld.end() ? &restIt->second : nullptr;
	if ( rest )
		rest->seenStamp = myState.syncStamp;
	const std::string name = agentName( s );
	myActive.get( s.off, myFlags );

	// The transforms with a shape: kept with the agent's rest while its collision
	// layer and shape library are the ones they were read from.
	GU_AgentLayerConstPtr layer;
	GU_AgentShapeLibConstPtr lib;
	if ( !shapeSources( *agent, layer, lib ) )
	{
		myState.diagnostics.add( Warning::AgentNoShapes );
		return;
	}
	AgentReader reader( *agent, *prim );
	const bool sameSources = rest && rest->layerHold == layer && rest->libHold == lib;
	const bool collect = !sameSources || rest->shapeTransforms.empty();
	if ( collect && !reader.readShapes() )
	{
		myState.diagnostics.add( Warning::AgentNoShapes );
		return;
	}
	if ( !reader.readTransforms() )
	{
		myState.diagnostics.add( Warning::AgentNoBody );
		return;
	}

	const GU_AgentRig& rig = *agent->getRig();
	bool restored = false;
	if ( !rest )
		rest = &makeRest( s, rig, name, reader, restored );
	if ( collect )
	{
		rest->layerHold = layer;
		rest->libHold = lib;
		rest->shapeTransforms.clear();
		for ( const TransformShape& shape : reader.shapes() )
			rest->shapeTransforms.push_back( shape.transform );
	}

	const size_t n = reader.transformCount();
	Box3DAgentRecord& record = nextRecord( s, n );
	Ragdoll ragdoll{ s, reader, *rest, restored, {} };
	for ( const int t : rest->shapeTransforms )
		if ( static_cast<size_t>( t ) < n && rest->world.size() == n )
			record.bodies[static_cast<size_t>( t )] = syncBody( ragdoll, t );
	if ( !name.empty() && rest->parents.size() == n && rest->frames.size() == n )
	{
		updateOwners( record, rest->parents );
		updateAgentNames( mySync, *rest, rig, name, myOwners, myState.syncStamp );
	}
}

// The rest of an agent seen for the first time (or again), from the reader's
// shapes. `restored`: it came from the point's arrays (restOfAgent).
Box3DAgentRest& AgentScan::makeRest( const Box3DPointSlot& s, const GU_AgentRig& rig, const std::string& name,
									 AgentReader& reader, bool& restored )
{
	Box3DAgentRest made;
	made.name = name;
	restored = restOfAgent( myGdp, s.off, rig, reader.now(), reader.shapes(), made );
	const size_t n = reader.transformCount();
	made.frames.resize( n );
	made.parents.resize( n );
	for ( size_t t = 0; t < n; ++t )
	{
		made.frames[t] = frameOf( made.world[t].data() );
		made.parents[t] = static_cast<int>( rig.parentIndex( static_cast<exint>( t ) ) );
	}
	made.seenStamp = myState.syncStamp;
	return mySync.agentRestWorld.emplace( s.bid, std::move( made ) ).first->second;
}

// The records are reused from one scan to the next (their arrays keep their
// capacity).
Box3DAgentRecord& AgentScan::nextRecord( const Box3DPointSlot& s, size_t transforms )
{
	if ( myRecordCount == mySync.agents.size() )
		mySync.agents.emplace_back();
	Box3DAgentRecord& record = mySync.agents[myRecordCount++];
	record.pointOff = static_cast<int64_t>( s.off );
	record.primOff = s.primOff;
	record.agentId = s.bid;
	record.bodies.assign( transforms, nullptr );
	return record;
}

// The body of the ragdoll's transform `t`, made or brought up to date. Null if
// it could not be made.
Box3DBodyMirror* AgentScan::syncBody( Ragdoll& r, int t )
{
	// An `active_agent` 0 transform follows the animation: a kinematic body
	// that the ragdoll's joints hang from.
	const b3dop::BodySettings::Type want =
		( t < myFlags.entries() && myFlags( t ) == 0 ) ? b3dop::BodySettings::Type::Kinematic : myNode.type;
	const int64_t id = agentBodyId( r.slot.bid, t );
	const uint64_t key = b3dop::makeBodyKey( myObjectId, id );
	Box3DBodyMirror* entry = myState.mirror.find( key );
	if ( !entry )
	{
		entry = createBody( r, t, want, key );
		if ( !entry )
		{
			myState.diagnostics.add( Warning::AgentNoBody );
			return nullptr;
		}
	}
	else if ( entry->handle )
		updateBody( r, t, want, *entry );
	stampBody( *entry, id );
	return entry;
}

// Made where the transform is now; its rest (pivot, rotation) is the rig's at
// rest, which the arrays and the pose measure from. Null if it has no usable
// shape or Box3D made no body.
Box3DBodyMirror* AgentScan::createBody( Ragdoll& r, int t, b3dop::BodySettings::Type want, uint64_t key )
{
	const size_t ti = static_cast<size_t>( t );
	const Box3DAgentRest& rest = r.rest;
	const TransformShape* shape = r.reader.shapeOf( t );
	BodyPlan plan;
	if ( !shape || ti >= rest.hasPivot.size() || !rest.hasPivot[ti] ||
		 !planBody( myWorld, *shape, r.reader.now()[ti].data(), rest.pivots[ti].data(), plan ) )
		return nullptr;
	if ( !r.haveProps )
	{
		r.props = readDynamicProps( myNode, myAttrs, r.slot.off );
		r.props.computeCom = false;
		r.props.computeMass = true;
		r.haveProps = true;
	}
	// Mass: the density times the shape's own volume, spread over the hull
	// that stands for it.
	b3dop::BodyProps bodyProps = r.props;
	if ( plan.volume > 0.0 )
	{
		bodyProps.computeMass = false;
		bodyProps.mass = static_cast<float>( r.props.density * plan.volume * plan.massScale );
	}
	const Box3DMirrorMap::Ref res = myState.mirror.tryEmplace( key );
	Box3DBodyMirror* entry = res.entry;
	entry->props = bodyProps;
	entry->shapes.volume = plan.shapes.totalVolume;
	b3dop::BodySettings b = myNode;
	b.type = want;
	b.props = bodyProps;
	b.props.density = boxDensity( bodyProps, plan.shapes.totalVolume );
	entry->awake = b.startAwake;
	const b3dop::BodyHandle h =
		createBodyWithShapes( myWorld, b, plan.pose, plan.shapes, false, bodyProps, true, *entry );
	if ( !h )
	{
		myState.mirror.erase( res.index );
		return nullptr;
	}
	entry->setPose( plan.pose );
	entry->handle = h;
	entry->type = want;
	entry->kind = Box3DBodyKind::AgentTransform;
	entry->agentFreshStamp = r.restored ? 0 : myState.syncStamp;
	b3dop::xformPoint( rest.world[ti].data(), rest.pivots[ti].data(), entry->pivot );
	b3dop::copy4( entry->restRot, rest.frames[ti].rot.data() );
	if ( r.restored )
		restoreVelocity( r.slot.off, t, *entry );
	++myCounts.added;
	return entry;
}

// A new body's velocity from the point's v_agent / w_agent.
void AgentScan::restoreVelocity( GA_Offset off, int t, Box3DBodyMirror& entry )
{
	const GA_ROHandleFA vh( myGdp->findFloatArray( GA_ATTRIB_POINT, "v_agent" ) );
	const GA_ROHandleFA wh( myGdp->findFloatArray( GA_ATTRIB_POINT, "w_agent" ) );
	if ( !vh.isValid() || !wh.isValid() )
		return;
	UT_Fpreal32Array v, w;
	vh.get( off, v );
	wh.get( off, w );
	if ( v.entries() < 3 * ( t + 1 ) || w.entries() < 3 * ( t + 1 ) )
		return;
	const float lin[3] = { v( 3 * t ), v( 3 * t + 1 ), v( 3 * t + 2 ) };
	const float ang[3] = { w( 3 * t ), w( 3 * t + 1 ), w( 3 * t + 2 ) };
	myWorld.setVelocity( entry.handle, lin, ang );
	std::copy( lin, lin + 3, entry.lin );
	std::copy( ang, ang + 3, entry.ang );
	// An animated body: the velocity is the animation's, cleared (as one
	// followAnimation set) if the animation holds still.
	if ( entry.type == b3dop::BodySettings::Type::Kinematic )
		entry.driven = true;
}

// Simulated or animation-driven: retyped when the agent's flag flips (turned
// dynamic, the body keeps the animation's velocity).
void AgentScan::updateBody( Ragdoll& r, int t, b3dop::BodySettings::Type want, Box3DBodyMirror& entry )
{
	const bool retyped = entry.type != want;
	if ( retyped )
	{
		retypeBody( myWorld, entry, want );
		++myCounts.retyped;
	}
	const size_t ti = static_cast<size_t>( t );
	const Box3DAgentRest& rest = r.rest;
	if ( entry.type == b3dop::BodySettings::Type::Kinematic && ti < rest.hasPivot.size() && rest.hasPivot[ti] )
		followAnimation( myWorld, rest.pivots[ti].data(), r.reader.now()[ti].data(), myState.options.stepDt, retyped,
						 entry );
}

void AgentScan::stampBody( Box3DBodyMirror& entry, int64_t pointId )
{
	entry.pointOff = -1;
	entry.pointId = pointId;
	entry.pointIndex = -1;
	entry.objectId = myObjectId;
	entry.stamp = myState.syncStamp;
	entry.sync = &mySync;
	entry.packed = false;
	++myState.stampedCount;
	++mySync.entryCount;
	mySync.bodies.push_back( &entry );
}

// The body a constraint naming each transform joins: its own, else (a
// transform with no shape) the closest ancestor's that has one (the anchor
// still sits at its own authored position).
void AgentScan::updateOwners( const Box3DAgentRecord& record, const std::vector<int>& parents )
{
	const size_t n = record.bodies.size();
	myOwners.assign( n, nullptr );
	for ( size_t t = 0; t < n; ++t )
	{
		int at = static_cast<int>( t );
		while ( at >= 0 && !record.bodies[static_cast<size_t>( at )] )
			at = parents[static_cast<size_t>( at )];
		if ( at >= 0 )
			myOwners[t] = record.bodies[static_cast<size_t>( at )];
	}
}

// After the last agent. An agent that is no longer a ragdoll (or gone) starts
// again from its pose if it comes back; one whose point went is noted as gone.
// One that was not updated this scan (no collision shapes, say) holds no names.
void AgentScan::finish()
{
	mySync.agents.resize( myRecordCount );
	for ( auto it = mySync.agentRestWorld.begin(); it != mySync.agentRestWorld.end(); )
	{
		Box3DAgentRest& rest = it->second;
		if ( rest.seenStamp != myState.syncStamp )
		{
			if ( !rest.name.empty() && !mySync.agentsNotRagdoll.count( rest.name ) )
				mySync.agentsGone.insert( rest.name );
			releaseAgentNames( mySync, rest );
			it = mySync.agentRestWorld.erase( it );
			continue;
		}
		if ( rest.nameStamp != myState.syncStamp )
			releaseAgentNames( mySync, rest );
		++it;
	}
}

} // namespace

void syncAgentBodies( Box3DSharedState& st, Box3DObjectSync& os, int objectId, const GU_Detail* gdp,
					  const std::vector<Box3DPointSlot>& slots, const PointAttrs& a, const b3dop::BodySettings& node,
					  SyncCounts& c )
{
	// The maps of names (agentByName, agentRest, agentWithoutBody) are kept from
	// one scan to the next, and updated per agent when a transform's body changes.
	os.agentsNotRagdoll.clear();
	os.agentsLeftRagdoll.clear();
	os.agentsGone.clear();
	AgentScan scan( st, os, objectId, gdp, a, node, c );
	for ( const Box3DPointSlot& s : slots )
	{
		if ( !s.agent() )
			continue;
		os.anyAgents = true;
		if ( s.kind == Box3DPointKind::AgentRagdoll )
			scan.syncRagdoll( s );
		else
			scan.noteNotRagdoll( s );
	}
	scan.finish();
}

namespace
{

// The agent point's array attribute of this name, made if the geometry has none
// (one float per element).
GA_Attribute* arrayAttribute( GU_Detail* gdp, const char* name )
{
	GA_Attribute* attr = gdp->findFloatArray( GA_ATTRIB_POINT, name );
	return attr ? attr : gdp->addFloatArray( GA_ATTRIB_POINT, name, 1 );
}

// An array of `count` zeros, in storage kept from one agent to the next.
void zeroedArray( UT_Fpreal32Array& array, size_t count )
{
	array.setSize( static_cast<exint>( count ) );
	std::fill( array.data(), array.data() + count, 0.0f );
}

UT_Matrix4D matrixOf( const std::array<double, 16>& a )
{
	UT_Matrix4D m;
	for ( int r = 0; r < 4; ++r )
		for ( int c = 0; c < 4; ++c )
			m( r, c ) = a[static_cast<size_t>( r * 4 + c )];
	return m;
}

// The agent's pose from its bodies' motion since they were made. A body's
// transform moves rigidly with it: its origin to the body's centre plus its
// rest offset turned by the rotation since, its axes turned by it. The root
// body (the one with no body among its ancestors) gives the agent point's P /
// orient, as the agent's own space follows it; every other body's transform is
// placed in that space, and a transform without a body keeps its local
// transform under its parent.
//
// It is done in three parts: `prepareAgentPose` reads what Houdini holds (on the
// calling thread: it hardens the agent and builds its transforms),
// `poseAgent` is plain arithmetic over those and the bodies (the agents' own
// threads), `applyAgentPose` writes the result. What it wrote, for the caller
// to bump the data ids of: kPosedPoint (P and `orient`), kPosedAgent (the agent
// primitive's transforms).
enum : unsigned
{
	kPosedPoint = 1,
	kPosedAgent = 2
};

struct AgentPoseJob
{
	const Box3DAgentRecord* record = nullptr;
	const Box3DAgentRest* rest = nullptr;
	GU_Agent* agent = nullptr;
	GU_Agent::Matrix4ArrayConstPtr localPtr, worldPtr; // the local ones only if a transform has no body
	double full[16] = {};							   // the agent primitive's own transform
	bool follow = true;								   // the point's bullet_updateagentxform is not 0
	// poseAgent's result.
	bool root = false;		 // a root body was found
	bool wrotePoint = false; // `point` and `heading` are the agent point's P / orient
	bool worldsSet = false;	 // `worlds` are the agent's new transforms
	UT_Vector3D point;
	UT_QuaternionD heading;
	GU_Agent::Matrix4Array worlds;
};

bool simulated( const Box3DBodyMirror* e )
{
	// Only simulated bodies pose their transforms: a static one (its
	// `active_agent` 0) leaves the animation's.
	return e && e->handle && e->dynamic();
}

bool prepareAgentPose( GU_Detail* gdp, const Box3DObjectSync& os, const Box3DAgentRecord& r, const GA_ROHandleI& follow,
					   AgentPoseJob& job )
{
	const auto restIt = os.agentRestWorld.find( r.agentId );
	if ( restIt == os.agentRestWorld.end() )
		return false;
	GA_Primitive* gp = gdp->getPrimitive( static_cast<GA_Offset>( r.primOff ) );
	if ( !gp || !GU_PrimPacked::isPackedPrimitive( *gp ) )
		return false;
	GU_PrimPacked* prim = static_cast<GU_PrimPacked*>( gp );
	GU_Agent* agent = dynamic_cast<GU_Agent*>( prim->hardenImplementation() );
	if ( !agent )
		return false;
	const size_t n = static_cast<size_t>( agent->transformCount() );
	const Box3DAgentRest& rest = restIt->second;
	if ( n != r.bodies.size() || n != rest.world.size() || n != rest.parents.size() )
		return false;
	// With every transform on a simulated body, none keeps a local transform.
	bool needLocal = false;
	for ( size_t i = 0; i < n && !needLocal; ++i )
		needLocal = !simulated( r.bodies[i] );
	if ( ( needLocal && ( !agent->computeLocalTransforms( job.localPtr ) || !job.localPtr ) ) ||
		 !agent->computeWorldTransforms( job.worldPtr ) || !job.worldPtr )
		return false;
	fetchFull4( *prim, job.full );
	job.follow = !( follow.isValid() && follow.get( static_cast<GA_Offset>( r.pointOff ) ) == 0 );
	job.record = &r;
	job.rest = &rest;
	job.agent = agent;
	return true;
}

void poseAgent( AgentPoseJob& job )
{
	const Box3DAgentRecord& r = *job.record;
	const std::vector<std::array<double, 16>>& rest = job.rest->world;
	const std::vector<int>& parents = job.rest->parents;
	const size_t n = r.bodies.size();

	// Each body's transform now, in the simulation's space.
	std::vector<UT_Matrix4D> now( n );
	std::vector<char> hasBody( n, 0 );
	for ( size_t i = 0; i < n; ++i )
	{
		const Box3DBodyMirror* e = r.bodies[i];
		if ( !simulated( e ) )
			continue;
		float q[4];
		box3dAbsoluteToRest( e->restRot, e->rot, q );
		UT_Matrix3D turn;
		UT_QuaternionD( q[0], q[1], q[2], q[3] ).getRotationMatrix( turn );
		const UT_Matrix4D j0 = matrixOf( rest[i] );
		UT_Matrix3D axes( j0 );
		axes *= turn;
		const UT_Vector3D offset = ( UT_Vector3D( j0( 3, 0 ), j0( 3, 1 ), j0( 3, 2 ) ) -
									 UT_Vector3D( e->pivot[0], e->pivot[1], e->pivot[2] ) ) *
								   turn;
		UT_Matrix4D m( 1.0 );
		for ( int a = 0; a < 3; ++a )
			for ( int b = 0; b < 3; ++b )
				m( a, b ) = axes( a, b );
		m( 3, 0 ) = e->pos[0] + offset.x();
		m( 3, 1 ) = e->pos[1] + offset.y();
		m( 3, 2 ) = e->pos[2] + offset.z();
		now[i] = m;
		hasBody[i] = 1;
	}
	// The root body: none of its ancestors has a simulated one.
	int root = -1;
	for ( size_t i = 0; i < n && root < 0; ++i )
	{
		if ( !hasBody[i] )
			continue;
		bool top = true;
		for ( int a = parents[i]; a >= 0; a = parents[static_cast<size_t>( a )] )
			top = top && !hasBody[static_cast<size_t>( a )];
		if ( top )
			root = static_cast<int>( i );
	}
	if ( root < 0 )
		return;
	job.root = true;

	// The agent's own transform: when the root body is the rig's topmost (nothing
	// above it has a body, simulated or not), the one that puts the root's
	// transform, as it is in the agent, where its body has it. Under a body that
	// is not simulated the agent keeps the transform the crowd gave it, and so it
	// does when the Crowd Solver's bullet_updateagentxform is 0 (1 for a whole
	// ragdoll, 0 for a partial one), as RBD Bullet Solver reads it.
	bool topmost = job.follow;
	for ( int a = parents[static_cast<size_t>( root )]; a >= 0 && topmost; a = parents[static_cast<size_t>( a )] )
		topmost = !r.bodies[static_cast<size_t>( a )];
	UT_Matrix4D agentXform;
	if ( topmost )
	{
		UT_Matrix4D rootWorld( ( *job.worldPtr )( root ) ), rootInv;
		if ( rootWorld.invert( rootInv ) != 0 )
		{
			job.root = false;
			return;
		}
		agentXform = rootInv * now[static_cast<size_t>( root )];
	}
	else
	{
		for ( int a = 0; a < 4; ++a )
			for ( int b = 0; b < 4; ++b )
				agentXform( a, b ) = job.full[a * 4 + b];
	}
	UT_Matrix3D rot( agentXform );
	for ( int i = 0; i < 3; ++i )
	{ // the agent's units are in its transforms
		UT_Vector3D row( rot( i, 0 ), rot( i, 1 ), rot( i, 2 ) );
		row.normalize();
		for ( int j = 0; j < 3; ++j )
			rot( i, j ) = row( j );
	}
	job.heading.updateFromRotationMatrix( rot );
	if ( topmost )
	{
		job.wrotePoint = true;
		job.point = UT_Vector3D( agentXform( 3, 0 ), agentXform( 3, 1 ), agentXform( 3, 2 ) );
	}
	UT_Matrix4D agentInv;
	if ( agentXform.invert( agentInv ) != 0 )
		return;

	// The transforms in the agent's space, parents first.
	std::vector<UT_Matrix4D> target( n );
	std::vector<char> done( n, 0 );
	const auto place = [&]( const auto& self, size_t i ) -> void {
		if ( done[i] )
			return;
		done[i] = 1;
		if ( hasBody[i] )
		{
			target[i] = now[i] * agentInv;
			return;
		}
		const int p = parents[i];
		if ( p < 0 )
		{
			target[i] = UT_Matrix4D( ( *job.worldPtr )( static_cast<exint>( i ) ) );
			return;
		}
		self( self, static_cast<size_t>( p ) );
		target[i] = UT_Matrix4D( ( *job.localPtr )( static_cast<exint>( i ) ) ) * target[static_cast<size_t>( p )];
	};
	job.worlds.setSize( static_cast<exint>( n ) );
	for ( size_t i = 0; i < n; ++i )
	{
		place( place, i );
		UT_Matrix4F f;
		for ( int a = 0; a < 4; ++a )
			for ( int b = 0; b < 4; ++b )
				f( a, b ) = static_cast<float>( target[i]( a, b ) );
		job.worlds( static_cast<exint>( i ) ) = f;
	}
	job.worldsSet = true;
}

unsigned applyAgentPose( GU_Detail* gdp, AgentPoseJob& job, GA_RWHandleQ& orient )
{
	if ( !job.root )
		return 0;
	unsigned wrote = 0;
	const GA_Offset off = static_cast<GA_Offset>( job.record->pointOff );
	if ( job.wrotePoint )
	{
		gdp->setPos3( off, job.point );
		wrote |= kPosedPoint;
		if ( orient.isValid() )
			orient.set(
				off, UT_QuaternionF( static_cast<float>( job.heading.x() ), static_cast<float>( job.heading.y() ),
									 static_cast<float>( job.heading.z() ), static_cast<float>( job.heading.w() ) ) );
	}
	if ( job.worldsSet )
	{
		job.agent->setWorldTransforms( job.worlds );
		wrote |= kPosedAgent;
	}
	return wrote;
}

} // namespace

void writeAgentArrays( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	// Kept from one step to the next: the arrays' storage.
	UT_Fpreal32Array pivot, trans, orient, vel, ang, mass;
	std::vector<AgentPoseJob> jobs;
	for ( auto& [objectId, os] : st.objectSync )
	{
		if ( os.visited != st.syncStamp || os.agents.empty() )
			continue;
		SIM_Object* obj = box3dObjectById( objects, objectId );
		if ( !obj )
			continue;
		SIM_GeometryCopy* geo = box3dWritableGeometry( *obj, SIM_GEOMETRY_DATANAME );
		if ( !geo )
			continue;
		SIM_GeometryAutoWriteLock lock( geo );
		GU_Detail* gdp = &lock.getGdp();
		// What was written, so its data ids are bumped once (anything caching the
		// geometry by them, the viewport or a DOP Import, sees the new pose).
		GA_Attribute* const attrs[6] = { arrayAttribute( gdp, "pivot_agent" ),	arrayAttribute( gdp, "trans_agent" ),
										 arrayAttribute( gdp, "orient_agent" ), arrayAttribute( gdp, "v_agent" ),
										 arrayAttribute( gdp, "w_agent" ),		arrayAttribute( gdp, "mass_agent" ) };
		GA_RWHandleFA pivotH( attrs[0] ), transH( attrs[1] ), orientH( attrs[2] ), velH( attrs[3] ), angH( attrs[4] ),
			massH( attrs[5] );
		if ( !pivotH.isValid() || !transH.isValid() || !orientH.isValid() || !velH.isValid() || !angH.isValid() ||
			 !massH.isValid() )
			continue;
		const GA_ROHandleI follow( gdp, GA_ATTRIB_POINT, "bullet_updateagentxform" );
		GA_RWHandleQ orientQ( gdp, GA_ATTRIB_POINT, "orient" );
		jobs.clear();
		jobs.reserve( os.agents.size() );
		for ( const Box3DAgentRecord& r : os.agents )
		{
			const size_t n = r.bodies.size();
			zeroedArray( pivot, 3 * n );
			zeroedArray( trans, 3 * n );
			zeroedArray( orient, 4 * n );
			zeroedArray( vel, 3 * n );
			zeroedArray( ang, 3 * n );
			zeroedArray( mass, n );
			for ( size_t i = 0; i < n; ++i )
			{
				const Box3DBodyMirror* e = r.bodies[i];
				if ( !e || !e->handle )
					continue;
				for ( size_t k = 0; k < 3; ++k )
				{
					pivot( static_cast<exint>( 3 * i + k ) ) = static_cast<float>( e->pivot[k] );
					trans( static_cast<exint>( 3 * i + k ) ) = static_cast<float>( e->pos[k] - e->pivot[k] );
					vel( static_cast<exint>( 3 * i + k ) ) = e->lin[k];
					ang( static_cast<exint>( 3 * i + k ) ) = e->ang[k];
				}
				float q[4];
				box3dAbsoluteToRest( e->restRot, e->rot, q );
				for ( size_t k = 0; k < 4; ++k )
					orient( static_cast<exint>( 4 * i + k ) ) = q[k];
				mass( static_cast<exint>( i ) ) = effectiveMass( e->props, e->shapes.volume );
			}
			const GA_Offset off = static_cast<GA_Offset>( r.pointOff );
			pivotH.set( off, pivot );
			transH.set( off, trans );
			orientH.set( off, orient );
			velH.set( off, vel );
			angH.set( off, ang );
			massH.set( off, mass );
			AgentPoseJob job;
			if ( prepareAgentPose( gdp, os, r, follow, job ) )
				jobs.push_back( std::move( job ) );
		}
		box3dParallelFor( jobs.size(), [&jobs]( size_t i ) { poseAgent( jobs[i] ); }, minParallelAgents() );
		unsigned posed = 0;
		for ( AgentPoseJob& job : jobs )
			posed |= applyAgentPose( gdp, job, orientQ );
		for ( GA_Attribute* a : attrs )
			if ( a )
				a->bumpDataId();
		if ( posed & kPosedPoint )
		{
			gdp->getP()->bumpDataId();
			if ( GA_Attribute* q = gdp->findPointAttribute( "orient" ) )
				q->bumpDataId();
		}
		// setWorldTransforms changes the agent primitive in place: the primitive
		// list carries the change, as for packed transforms.
		if ( posed & kPosedAgent )
			gdp->getPrimitiveList().bumpDataId();
	}
}

} // namespace box3dsolver
