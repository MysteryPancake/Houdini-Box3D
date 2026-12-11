// Box3DJointNetwork.cpp
//
// Access to a constraint network's geometry, for every part of the solver that
// reads or writes it: where it is, what the next sync makes of our own writes,
// and the attributes of the lines the solver appends.
#include "solver/joints/Box3DJointNetwork.h"

#include "dop/SIM_Box3DWorld.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/joints/Box3DJointSyncInternal.h"

#include <GA/GA_Defaults.h>
#include <GU/GU_Detail.h>
#include <SIM/SIM_ConstraintNetworkRelationship.h>
#include <SIM/SIM_Geometry.h>
#include <SIM/SIM_GeometryCopy.h>
#include <SIM/SIM_Object.h>
#include <SIM/SIM_ObjectArray.h>
#include <SIM/SIM_Relationship.h>
#include <SIM/SIM_RelationshipArray.h>
#include <UT/UT_PerfMonAutoEvent.h>
#include <optional>

using namespace jointsync;

namespace
{

NetworkSource sourceOf( const Box3DJointNetwork& net )
{
	return NetworkSource{ net.inGroup, net.relName };
}

} // namespace

const SIM_Relationship* networkRelationship( const SIM_Object& obj, const NetworkSource& src )
{
	return src.relName.empty() ? nullptr : obj.getRelationship( src.inGroup, src.relName.c_str() );
}

const SIM_Geometry* networkGeometry( const SIM_Object& obj, const NetworkSource& src )
{
	if ( src.relName.empty() )
		return SIM_DATA_GETCONST( obj, kInternalGeometry, SIM_Geometry );
	const SIM_ConstraintNetworkRelationship* cn = networkData( networkRelationship( obj, src ) );
	return cn ? cn->getGeometry() : nullptr;
}

const SIM_Geometry* networkGeometry( const SIM_ObjectArray& objects, const Box3DJointNetwork& net )
{
	const SIM_Object* obj = box3dObjectById( objects, net.objectId );
	return obj ? networkGeometry( *obj, sourceOf( net ) ) : nullptr;
}

SIM_GeometryCopy* writableNetworkGeometry( const SIM_ObjectArray& objects, const Box3DJointNetwork& net )
{
	SIM_Object* obj = box3dObjectById( objects, net.objectId );
	if ( !obj )
		return nullptr;
	if ( net.relName.empty() )
		return box3dWritableGeometry( *obj, kInternalGeometry );
	SIM_Relationship* rel = obj->getRelationships( net.inGroup ).findRelationshipByName( net.relName.c_str() );
	SIM_Data* type = rel ? rel->getRelationshipTypeData() : nullptr;
	SIM_ConstraintNetworkRelationship* cn = type ? SIM_DATA_CAST( type, SIM_ConstraintNetworkRelationship ) : nullptr;
	return cn ? cn->getGeometry() : nullptr;
}

void forEachNetworkGeometry(
	const Box3DSharedState& st, const SIM_ObjectArray& objects,
	const std::function<void( uint64_t key, const Box3DJointNetwork& net, const GU_Detail& gdp )>& f )
{
	for ( const auto& [key, net] : st.joints.networks )
	{
		if ( net.visited != st.syncStamp )
			continue;
		const SIM_Geometry* geo = networkGeometry( objects, net );
		if ( !geo )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		if ( const GU_Detail* gdp = lock.getGdp() )
			f( key, net, *gdp );
	}
}

void keepNetworkRead( const SIM_ObjectArray& objects, Box3DJointNetwork& net, const SIM_Solver* solver )
{
	// A full read still to come stays to come.
	if ( net.fingerprint == 0 )
		return;
	const SIM_Geometry* geo = networkGeometry( objects, net );
	if ( !geo )
		return;
	SIM_GeometryAutoReadLock lock( geo );
	const GU_Detail* gdp = lock.getGdp();
	if ( !gdp )
		return;
	net.fingerprint = networkFingerprint( gdp );
	if ( !net.trackValues )
		return;
	std::optional<UT_PerfMonAutoSolveEvent> perf;
	if ( solver )
		perf.emplace( solver, "Post-Solve}/{Updating Constraint States}/{Writing Joints}/{Hashing Values" );
	net.valueHash = networkValueHash( gdp );
	net.valueKnown = true;
}

void rereadNetwork( Box3DJointNetwork& net )
{
	net.fingerprint = 0;
	net.valueKnown = false;
	net.appended.clear();
}

bool networkAsRead( const Box3DJointNetwork& net, const GU_Detail* gdp )
{
	return net.fingerprint != 0 && networkFingerprint( gdp ) == net.fingerprint;
}

bool ensureLineAttributes( GU_Detail* gdp )
{
	bool added = false;
	if ( !gdp->findPointAttribute( "name" ) )
	{
		gdp->addStringTuple( GA_ATTRIB_POINT, "name", 1 );
		added = true;
	}
	if ( !gdp->findPrimitiveAttribute( kConstraintName ) )
	{
		gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, kConstraintName, 1 );
		added = true;
	}
	return added;
}

bool ensureCurrentFrameAttributes( GU_Detail* gdp )
{
	bool added = false;
	if ( !gdp->findPointAttribute( kCurrentP ) )
	{
		gdp->addFloatTuple( GA_ATTRIB_POINT, kCurrentP, 3, GA_Defaults( 0.0 ) );
		added = true;
	}
	if ( !gdp->findPointAttribute( kCurrentOrient ) )
	{
		gdp->addFloatTuple( GA_ATTRIB_POINT, kCurrentOrient, 4, GA_Defaults( 0.0 ) );
		if ( GA_Attribute* a = gdp->findPointAttribute( kCurrentOrient ) )
			a->setTypeInfo( GA_TYPE_QUATERNION );
		added = true;
	}
	return added;
}

bool ensureFloatPrimAttribute( GU_Detail* gdp, const char* name, int size, double def )
{
	if ( gdp->findPrimitiveAttribute( name ) )
		return false;
	gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, name, size, GA_Defaults( def ) );
	return true;
}

void bumpLineDataIds( GU_Detail* gdp, std::initializer_list<const char*> points,
					  std::initializer_list<const char*> prims )
{
	gdp->getP()->bumpDataId();
	for ( const char* name : points )
		if ( GA_Attribute* a = gdp->findPointAttribute( name ) )
			a->bumpDataId();
	for ( const char* name : prims )
		if ( GA_Attribute* a = gdp->findPrimitiveAttribute( name ) )
			a->bumpDataId();
}
