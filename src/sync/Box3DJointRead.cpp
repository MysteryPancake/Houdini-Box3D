// Box3DJointRead.cpp
//
// Reading a constraint network: its geometry and fingerprint, the settings
// attributes of the joint nodes and of SideFX data, and the table of constraint
// kinds.
#include "Box3DHoudiniUtil.h"
#include "Box3DJointNetwork.h"
#include "Box3DJointSync.h"
#include "Box3DJointSyncInternal.h"
#include "core/Box3DDebug.h"
#include "dop/SIM_Box3DConRel.h"
#include "dop/SIM_Box3DWorld.h"

#include <GA/GA_AIFSharedStringTuple.h>
#include <GA/GA_Handle.h>
#include <GA/GA_Iterator.h>
#include <GA/GA_PageIterator.h>
#include <GA/GA_Primitive.h>
#include <GA/GA_SplittableRange.h>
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
#include <UT/UT_ParallelUtil.h>
#include <UT/UT_Quaternion.h>
#include <UT/UT_String.h>
#include <UT/UT_StringHolder.h>
#include <UT/UT_ThreadSpecificValue.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_XXHash.h>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

using namespace jointsync;

namespace jointsync
{

// The Constraint Network data a relationship carries, or null for other
// relationships.
const SIM_ConstraintNetworkRelationship* networkData( const SIM_Relationship* rel )
{
	const SIM_Data* type = rel ? rel->getConstRelationshipTypeData() : nullptr;
	return type ? SIM_DATA_CASTCONST( type, SIM_ConstraintNetworkRelationship ) : nullptr;
}

} // namespace jointsync

namespace
{

const SIM_Relationship* findRelationship( const SIM_Object& obj, const NetworkSource& src )
{
	return src.relName.empty() ? nullptr : obj.getRelationship( src.inGroup, src.relName.c_str() );
}

} // namespace

const SIM_Geometry* networkGeometry( const SIM_Object& obj, const NetworkSource& src )
{
	if ( src.relName.empty() )
		return SIM_DATA_GETCONST( obj, kInternalGeometry, SIM_Geometry );
	const SIM_ConstraintNetworkRelationship* cn = networkData( findRelationship( obj, src ) );
	return cn ? cn->getGeometry() : nullptr;
}

SIM_GeometryCopy* writableNetworkGeometry( SIM_Object& obj, const NetworkSource& src )
{
	if ( src.relName.empty() )
		return box3dWritableGeometry( obj, kInternalGeometry );
	SIM_Relationship* rel = obj.getRelationships( src.inGroup ).findRelationshipByName( src.relName.c_str() );
	SIM_Data* type = rel ? rel->getRelationshipTypeData() : nullptr;
	SIM_ConstraintNetworkRelationship* cn = type ? SIM_DATA_CAST( type, SIM_ConstraintNetworkRelationship ) : nullptr;
	return cn ? cn->getGeometry() : nullptr;
}

namespace
{

// A SideFX constraint data's options (b3dop::sideFXParams), over Houdini's
// defaults. Their classes are not in the HDK: read by name (box3dDataOption).
b3dop::SideFXSettings readSideFXSettings( const SIM_Data& data, b3dop::SideFXType type )
{
	using b3dop::SideFXParam;
	b3dop::SideFXSettings s = b3dop::defaultSideFXSettings( type );
	for ( const SideFXParam& p : b3dop::sideFXParams() )
	{
		if ( !p.usedBy( type ) )
			continue;
		if ( p.kind == SideFXParam::Vec3 )
		{
			UT_Vector3D v;
			if ( box3dDataOption( data, p.name, v ) )
				for ( unsigned k = 0; k < 3; ++k )
					( s.*p.v )[k] = static_cast<float>( v( k ) );
			continue;
		}
		if ( p.kind == SideFXParam::Quat )
		{
			UT_QuaternionD q;
			if ( box3dDataOption( data, p.name, q ) )
			{
				( s.*p.q )[0] = static_cast<float>( q.x() );
				( s.*p.q )[1] = static_cast<float>( q.y() );
				( s.*p.q )[2] = static_cast<float>( q.z() );
				( s.*p.q )[3] = static_cast<float>( q.w() );
			}
			continue;
		}
		fpreal64 v = 0.0;
		if ( !box3dDataOption( data, p.name, v ) )
			continue;
		if ( p.kind == SideFXParam::Float )
			s.*p.f = static_cast<float>( v );
		else
			s.*p.i = static_cast<int>( v );
	}
	return s;
}

} // namespace

namespace jointsync
{

// The Box3D constraint relationships a network's `constraint_name` can refer
// to, by data name. The Constraint Network DOP attaches the nodes wired into
// its second input under the network's relationship; the relationship, its
// Constraint Network data and the geometry are all searched (the first name
// found wins), and for an internal network the geometry and the object.
// SideFX's Glue / Hard / Spring / Bullet Soft / Cone Twist data count too
// (mapped per primitive).
std::unordered_map<std::string, Box3DJointKind> networkKinds( const SIM_Object& obj, const NetworkSource& src )
{
	std::vector<const SIM_Data*> roots;
	if ( src.relName.empty() )
	{
		roots.push_back( obj.getConstNamedSubData( kInternalGeometry ) );
		roots.push_back( &obj );
	}
	else if ( const SIM_Relationship* rel = findRelationship( obj, src ) )
	{
		roots.push_back( rel );
		const SIM_ConstraintNetworkRelationship* cn = networkData( rel );
		roots.push_back( cn );
		roots.push_back( cn ? cn->getGeometry() : nullptr );
	}

	std::unordered_map<std::string, Box3DJointKind> kinds;
	for ( const SIM_Data* root : roots )
	{
		if ( !root )
			continue;
		for ( int i = 0; i < root->getNumSubData(); ++i )
		{
			const SIM_Data* sub = root->getConstSubData( i );
			if ( !sub )
				continue;
			const SIM_Box3DConRel* conrel = SIM_DATA_CASTCONST( sub, SIM_Box3DConRel );
			b3dop::SideFXType sideFXType = b3dop::SideFXType::Glue;
			const bool sideFX = !conrel && b3dop::sideFXTypeFromDataType( sub->getDataType().c_str(), sideFXType );
			if ( !conrel && !sideFX )
				continue;
			const UT_StringHolder& name = root->getSubDataName( i );
			if ( !name.isstring() || kinds.count( std::string( name.c_str() ) ) )
				continue;
			Box3DJointKind k;
			if ( conrel )
			{
				k.type = conrel->jointType();
				k.settings = conrel->settings();
				k.attributesReplace = conrel->attributesReplace();
			}
			else
			{
				k.sideFX = true;
				k.sideFXType = sideFXType;
				k.sideFXSettings = readSideFXSettings( *sub, sideFXType );
			}
			kinds.emplace( std::string( name.c_str() ), k );
		}
	}
	return kinds;
}

bool sameKinds( const std::unordered_map<std::string, Box3DJointKind>& a,
				const std::unordered_map<std::string, Box3DJointKind>& b )
{
	if ( a.size() != b.size() )
		return false;
	for ( const auto& kv : a )
	{
		const auto it = b.find( kv.first );
		if ( it == b.end() || it->second.sideFX != kv.second.sideFX )
			return false;
		if ( kv.second.sideFX )
		{
			if ( it->second.sideFXType != kv.second.sideFXType ||
				 !b3dop::sameSideFXSettings( kv.second.sideFXType, kv.second.sideFXSettings,
											 it->second.sideFXSettings ) )
				return false;
		}
		else if ( it->second.type != kv.second.type || it->second.attributesReplace != kv.second.attributesReplace ||
				  !b3dop::sameJointSettings( kv.second.type, kv.second.settings, it->second.settings ) )
			return false;
	}
	return true;
}

} // namespace jointsync

namespace
{

uint64_t idOf( const GA_Attribute* a )
{
	return a ? static_cast<uint64_t>( a->getDataId() ) : ~0ull;
}

// Every attribute the sync reads besides P (null where absent), in a fixed
// order: what networkFingerprint takes the data ids of and networkValueHash
// the values of.
template <typename Fn> void forNetworkAttributes( const GU_Detail* gdp, Fn&& fn )
{
	fn( gdp->findPointAttribute( "name" ) );
	fn( gdp->findPointAttribute( "orient" ) );
	fn( gdp->findPointAttribute( kCurrentP ) );
	fn( gdp->findPointAttribute( kCurrentOrient ) );
	fn( gdp->findPointAttribute( kAnchorId ) );
	fn( gdp->findPointAttribute( kAnchorType ) );
	fn( gdp->findPrimitiveAttribute( kConstraintName ) );
	fn( gdp->findPrimitiveAttribute( kAutoRestLength ) );
	fn( gdp->findPrimitiveAttribute( kConstraintType ) );
	fn( gdp->findGlobalAttribute( kPropagateIteration ) );
	for ( const b3dop::JointParam& p : b3dop::jointParams() )
		fn( gdp->findPrimitiveAttribute( p.name ) );
	// (not the per-step ones: a motor's target changes every step, and
	// readJointMotors reads them)
	for ( const b3dop::SideFXParam& p : b3dop::sideFXParams() )
		if ( !p.perStep )
			fn( gdp->findPrimitiveAttribute( p.name ) );
}

// Words a page buffer (ValueBytes) reserves on its first use: a page of
// primitives with a few attributes fits without growing.
constexpr size_t kValueBytesReserve = 16384;

// A string attribute's values are hashed through its string table (each entry
// once) when the table has at most 1 / kStringTableShare as many entries as the
// attribute has elements; otherwise each value is hashed where it is read, on
// the pages' threads (a `name` per piece).
constexpr size_t kStringTableShare = 8;

// A page's values as bytes for networkValueHash, each block of them at an 8-byte
// boundary (the bytes between blocks zeroed).
class ValueBytes
{
public:
	void clear()
	{
		mySize = 0;
	}

	// Room for `count` values of T, written by the caller.
	template <typename T> T* grow( size_t count )
	{
		const size_t at = ( mySize + 7 ) & ~static_cast<size_t>( 7 );
		const size_t end = at + count * sizeof( T );
		if ( myWords.capacity() == 0 )
			myWords.reserve( kValueBytesReserve );
		if ( end > myWords.size() * sizeof( uint64_t ) )
			myWords.resize( ( end + 7 ) / 8 );
		unsigned char* bytes = reinterpret_cast<unsigned char*>( myWords.data() );
		std::memset( bytes + mySize, 0, at - mySize );
		mySize = end;
		return reinterpret_cast<T*>( bytes + at );
	}

	void put( uint64_t v )
	{
		*grow<uint64_t>( 1 ) = v;
	}

	uint64_t hash() const
	{
		return XXH3_64bits_withSeed( myWords.data(), mySize, b3dop::kHashSeed );
	}

private:
	std::vector<uint64_t> myWords;
	size_t mySize = 0;
};

// One attribute's values, read a run of elements at a time for
// networkValueHash: numbers as stored, strings by a hash of their bytes (never
// by their table index: two copies can number the same strings differently).
// Any other kind (arrays, dictionaries) is its data id.
struct ValueReader
{
	enum Kind
	{
		Int,
		Float,
		Double,
		String,
		Other,
	};
	Kind kind = Other;
	int tuple = 1;
	GA_ROHandleID i;
	GA_ROHandleF f;
	GA_ROHandleD d;
	GA_ROHandleS s;
	// By string index: the hash of its bytes (empty: hashed where read; see
	// kStringTableShare).
	std::vector<uint64_t> strings;

	explicit ValueReader( const GA_Attribute* a )
		: tuple( a->getTupleSize() )
	{
		const GA_StorageClass storage = a->getStorageClass();
		if ( storage == GA_STORECLASS_INT )
		{
			i = GA_ROHandleID( a );
			if ( i.isValid() )
				kind = Int;
			return;
		}
		if ( storage == GA_STORECLASS_FLOAT )
		{
			const GA_AIFTuple* t = a->getAIFTuple();
			if ( t && t->getStorage( a ) == GA_STORE_REAL64 )
			{
				d = GA_ROHandleD( a );
				if ( d.isValid() )
				{
					kind = Double;
					return;
				}
			}
			f = GA_ROHandleF( a );
			if ( f.isValid() )
				kind = Float;
			return;
		}
		s = GA_ROHandleS( a );
		if ( !s.isValid() )
			return;
		kind = String;
		const GA_AIFSharedStringTuple* aif = a->getAIFSharedStringTuple();
		const size_t entries = aif ? static_cast<size_t>( std::max<GA_Size>( 0, aif->getTableEntries( a ) ) ) : 0;
		if ( aif && entries * kStringTableShare <= static_cast<size_t>( a->getIndexMap().indexSize() ) )
		{
			strings.assign( entries, 0 );
			for ( auto it = aif->begin( a ); !it.atEnd(); it.advance() )
				if ( const char* str = it.getString() )
					strings[static_cast<size_t>( it.getIndex() )] = stringHash( str, std::strlen( str ) );
		}
	}

	static uint64_t stringHash( const char* str, size_t length )
	{
		return XXH3_64bits_withSeed( str, length, b3dop::kHashSeed );
	}

	// Appends the values of the `n` elements from `start` (a run with no holes).
	void read( GA_Offset start, GA_Size n, ValueBytes& out ) const
	{
		const size_t count = static_cast<size_t>( n ) * static_cast<size_t>( tuple );
		switch ( kind )
		{
			case Int:
			{
				int64* dst = out.grow<int64>( count );
				for ( int c = 0; c < tuple; ++c )
					i.getBlock( start, n, dst + c, tuple, c );
				return;
			}
			case Float:
			{
				float* dst = out.grow<float>( count );
				for ( int c = 0; c < tuple; ++c )
					f.getBlock( start, n, dst + c, tuple, c );
				return;
			}
			case Double:
			{
				fpreal64* dst = out.grow<fpreal64>( count );
				for ( int c = 0; c < tuple; ++c )
					d.getBlock( start, n, dst + c, tuple, c );
				return;
			}
			case String:
			{
				uint64_t* dst = out.grow<uint64_t>( count );
				for ( GA_Size e = 0; e < n; ++e )
					for ( int c = 0; c < tuple; ++c )
					{
						const GA_StringIndexType idx = s.getIndex( start + e, c );
						if ( idx >= 0 && static_cast<size_t>( idx ) < strings.size() )
							*dst++ = strings[static_cast<size_t>( idx )];
						else
						{
							const UT_StringHolder& str = s.get( start + e, c );
							*dst++ = stringHash( str.c_str(), str.length() );
						}
					}
				return;
			}
			case Other:
				return;
		}
	}
};

// The hash of one page of a point or primitive list's offsets (0: none of them
// in use). `page` appends the values of a run of elements (no holes).
template <typename Fn>
uint64_t hashPage( const GA_IndexMap& map, GA_PageNum pageNum, ValueBytes& bytes, const Fn& page )
{
	bytes.clear();
	const GA_Offset first = static_cast<GA_Offset>( static_cast<exint>( pageNum ) << GA_PAGE_BITS );
	const GA_Offset last = std::min( first + GA_PAGE_SIZE, map.offsetSize() );
	bool any = false;
	GA_Offset start, end;
	for ( GA_Iterator it( GA_Range( map, first, last ) ); it.blockAdvance( start, end ); )
	{
		any = true;
		bytes.put( static_cast<uint64_t>( start ) );
		bytes.put( static_cast<uint64_t>( end - start ) );
		page( start, end, bytes );
	}
	return any ? bytes.hash() : 0;
}

// The pages of the points and then the primitives, each hashed on its own and
// all in parallel, joined in order: the result does not depend on the threads.
template <typename PointFn, typename PrimFn>
uint64_t hashPages( const GU_Detail* gdp, const PointFn& pointRun, const PrimFn& primRun )
{
	const auto pagesOf = []( GA_Offset offsets ) {
		return static_cast<size_t>( ( offsets + GA_PAGE_SIZE - 1 ) >> GA_PAGE_BITS );
	};
	const size_t pointPages = pagesOf( gdp->getNumPointOffsets() );
	std::vector<uint64_t> out( pointPages + pagesOf( gdp->getNumPrimitiveOffsets() ), 0 );
	UT_ThreadSpecificValue<ValueBytes> buffers; // one per thread, kept across its pages
	UTparallelForEachNumber( out.size(), [&]( const UT_BlockedRange<size_t>& r ) {
		ValueBytes& bytes = buffers.get();
		for ( size_t k = r.begin(); k < r.end(); ++k )
			out[k] = k < pointPages ? hashPage( gdp->getPointMap(), static_cast<GA_PageNum>( k ), bytes, pointRun )
									: hashPage( gdp->getPrimitiveMap(), static_cast<GA_PageNum>( k - pointPages ),
												bytes, primRun );
	} );
	uint64_t h = b3dop::mixHash( b3dop::kHashSeed, static_cast<uint64_t>( gdp->getNumPoints() ) );
	h = b3dop::mixHash( h, static_cast<uint64_t>( gdp->getNumPrimitives() ) );
	for ( const uint64_t v : out )
		h = b3dop::mixHash( h, v );
	return h;
}

} // namespace

// Everything the joints are read from: the geometry's identity, topology, and
// the data ids of every attribute and group the sync reads. Equal: nothing to
// re-read. Not the detail's unique id: the engine copies the geometry into a
// new detail every timestep, and the copy has the same contents.
uint64_t networkFingerprint( const GU_Detail* gdp )
{
	using b3dop::mixHash;
	uint64_t h = geometryIdentity( gdp, false );
	forNetworkAttributes( gdp, [&h]( const GA_Attribute* a ) { h = mixHash( h, idOf( a ) ); } );
	const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
	return mixHash( h, broken ? static_cast<uint64_t>( broken->getDataId() ) : ~0ull );
}

// What networkFingerprint covers, by value: P, each primitive's type and
// points, the attributes and the broken group's members. Also the offsets (the
// joints keep their primitives' and points'), and the attributes the read takes
// that the fingerprint leaves out as the solver's own writes (local_P,
// local_orient, impact): an edit of them after the solver is still read.
uint64_t networkValueHash( const GU_Detail* gdp )
{
	using b3dop::mixHash;
	std::vector<ValueReader> points, prims;
	uint64_t h = b3dop::kHashSeed;
	if ( const GA_Attribute* P = gdp->getP() )
		points.emplace_back( P );
	ValueBytes detail;
	const auto hashAttribute = [&]( const GA_Attribute* a ) {
		if ( !a )
		{
			h = mixHash( h, ~0ull );
			return;
		}
		const GA_AttributeOwner owner = a->getOwner();
		const bool perElement = owner == GA_ATTRIB_POINT || owner == GA_ATTRIB_PRIMITIVE;
		std::vector<ValueReader>& list = owner == GA_ATTRIB_POINT ? points : prims;
		const ValueReader& r = list.emplace_back( a );
		h = mixHash( h, ( static_cast<uint64_t>( r.kind ) << 32 ) | static_cast<uint64_t>( r.tuple ) );
		if ( r.kind == ValueReader::Other )
			h = mixHash( h, idOf( a ) );
		else if ( !perElement )
		{
			detail.clear();
			r.read( static_cast<GA_Offset>( 0 ), 1, detail );
			h = mixHash( h, detail.hash() );
		}
		if ( r.kind == ValueReader::Other || !perElement )
			list.pop_back();
	};
	forNetworkAttributes( gdp, hashAttribute );
	hashAttribute( gdp->findPointAttribute( "local_P" ) );
	hashAttribute( gdp->findPointAttribute( "local_orient" ) );
	hashAttribute( gdp->findPrimitiveAttribute( kImpact ) );
	const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
	h = mixHash( h, broken ? 1 : 0 );
	return mixHash( h, hashPages(
						   gdp,
						   [&]( GA_Offset start, GA_Offset end, ValueBytes& out ) {
							   for ( const ValueReader& r : points )
								   r.read( start, end - start, out );
						   },
						   [&]( GA_Offset start, GA_Offset end, ValueBytes& out ) {
							   for ( GA_Offset off = start; off < end; ++off )
							   {
								   const GA_OffsetListRef vertices = gdp->getPrimitiveVertexList( off );
								   const exint nv = vertices.size();
								   uint64_t* w = out.grow<uint64_t>( static_cast<size_t>( nv ) + 2 );
								   w[0] = ( static_cast<uint64_t>( gdp->getPrimitiveTypeId( off ) ) << 32 ) |
										  static_cast<uint64_t>( nv );
								   for ( exint v = 0; v < nv; ++v )
									   w[v + 1] = static_cast<uint64_t>( gdp->vertexPoint( vertices( v ) ) );
								   w[nv + 1] = broken && broken->contains( off ) ? 1 : 0;
							   }
							   for ( const ValueReader& r : prims )
								   r.read( start, end - start, out );
						   } ) );
}

namespace jointsync
{

std::vector<SettingReader> bindSettings( const GU_Detail* gdp )
{
	std::vector<SettingReader> out;
	for ( const b3dop::JointParam& p : b3dop::jointParams() )
	{
		if ( !gdp->findPrimitiveAttribute( p.name ) )
			continue;
		SettingReader r;
		r.param = &p;
		switch ( p.kind )
		{
			case b3dop::JointParam::Toggle:
				r.i = GA_ROHandleI( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				if ( !r.i.isValid() )
					continue;
				break;
			case b3dop::JointParam::Float:
			case b3dop::JointParam::Angle:
				r.f = GA_ROHandleF( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				if ( !r.f.isValid() )
					continue;
				break;
			default:
				r.v = GA_ROHandleV3( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				if ( !r.v.isValid() )
					continue;
				break;
		}
		out.push_back( r );
	}
	return out;
}

// The primitive's attributes on top of its constraint data's settings, as the
// Constraint Network DOP documents: a float attribute multiplies the setting
// (angles too: it is a factor, not degrees), any other kind replaces it
// (vectors and Euler angles in Houdini units). With `replaceFloats` (the node's
// Attributes Replace Values) floats replace too, in Houdini units.
void applyOverrides( const std::vector<SettingReader>& readers, b3dop::JointType type, GA_Offset prim,
					 bool replaceFloats, b3dop::JointSettings& s )
{
	using b3dop::JointParam;
	for ( const SettingReader& r : readers )
	{
		const JointParam& p = *r.param;
		if ( !p.usedBy( type ) )
			continue;
		if ( p.kind == JointParam::Float || p.kind == JointParam::Angle )
		{
			const float value = r.f.get( prim );
			if ( !b3dop::isUnsetFloat( value ) )
				b3dop::applyFloatAttribute( s, p, type, value, replaceFloats );
			continue;
		}
		float v[3] = { 0, 0, 0 };
		if ( p.kind == JointParam::Toggle )
		{
			const int value = static_cast<int>( r.i.get( prim ) );
			if ( value < 0 )
				continue; // not set
			v[0] = static_cast<float>( value );
		}
		else
		{
			const UT_Vector3 a = r.v.get( prim );
			if ( b3dop::isUnsetFloat( a.x() ) )
				continue;
			v[0] = a.x();
			v[1] = a.y();
			v[2] = a.z();
		}
		b3dop::setJointParam( s, p, type, v, box3dEulerToQuat );
	}
}

std::vector<SideFXReader> bindSideFX( const GU_Detail* gdp )
{
	using b3dop::SideFXParam;
	std::vector<SideFXReader> out;
	for ( const SideFXParam& p : b3dop::sideFXParams() )
	{
		if ( !gdp->findPrimitiveAttribute( p.name ) )
			continue;
		SideFXReader r;
		r.param = &p;
		bool ok = false;
		switch ( p.kind )
		{
			case SideFXParam::Float:
				r.f = GA_ROHandleF( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				ok = r.f.isValid();
				break;
			case SideFXParam::Int:
				r.i = GA_ROHandleI( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				ok = r.i.isValid();
				break;
			case SideFXParam::Vec3:
				r.v = GA_ROHandleV3( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				ok = r.v.isValid();
				break;
			case SideFXParam::Quat:
				r.q = GA_ROHandleV4( gdp, GA_ATTRIB_PRIMITIVE, p.name );
				ok = r.q.isValid();
				break;
		}
		if ( ok )
			out.push_back( r );
	}
	return out;
}

// The Constraint Network DOP's rule on SideFX data too: floats multiply, the
// rest replace.
void applySideFXOverrides( const std::vector<SideFXReader>& readers, b3dop::SideFXType type, GA_Offset prim,
						   b3dop::SideFXSettings& s )
{
	using b3dop::SideFXParam;
	for ( const SideFXReader& r : readers )
	{
		const SideFXParam& p = *r.param;
		if ( !p.usedBy( type ) )
			continue;
		switch ( p.kind )
		{
			case SideFXParam::Float:
			{
				// "Not set" (Box3D Constraint Properties writes it on lines it does not
				// edit, under names both tables share): leave the option alone.
				const float value = r.f.get( prim );
				if ( b3dop::isUnsetFloat( value ) )
					break;
				// Glue's Strength has its own rule for negative values.
				if ( type == b3dop::SideFXType::Glue && p.f == &b3dop::SideFXSettings::strength )
					s.strength = b3dop::combineGlueStrength( s.strength, value );
				else
					s.*p.f *= value;
				break;
			}
			case SideFXParam::Int:
				s.*p.i = r.i.get( prim );
				break;
			case SideFXParam::Vec3:
			{
				const UT_Vector3 a = r.v.get( prim );
				if ( b3dop::isUnsetFloat( a.x() ) )
					break;
				( s.*p.v )[0] = a.x();
				( s.*p.v )[1] = a.y();
				( s.*p.v )[2] = a.z();
				break;
			}
			case SideFXParam::Quat:
			{
				const UT_Vector4 a = r.q.get( prim );
				if ( b3dop::isUnsetFloat( a.x() ) )
					break;
				for ( unsigned k = 0; k < 4; ++k )
					( s.*p.q )[k] = a( k );
				break;
			}
		}
	}
}

// A body as the SideFX mapping needs it: Spring converts its stiffness from the
// masses.
b3dop::SideFXBody sideFXBody( const b3dop::Box3DWorld& world, b3dop::BodyHandle h )
{
	b3dop::SideFXBody body;
	if ( !h || world.typeByHandle( h ) != b3dop::BodySettings::Type::Dynamic )
		return body; // the world, static or kinematic
	float center[3], inertia[3];
	if ( world.getMassDataByHandle( h, body.mass, center, inertia ) )
	{
		body.dynamic = body.mass > 0.0f;
		body.inertia = ( inertia[0] + inertia[1] + inertia[2] ) / 3.0f;
	}
	return body;
}

// The same with its inertia taken about `point` (world space): the mean
// principal moment plus mass times the squared distance from its centre of mass.
b3dop::SideFXBody sideFXBodyAbout( const b3dop::Box3DWorld& world, b3dop::BodyHandle h, const double point[3] )
{
	b3dop::SideFXBody body = sideFXBody( world, h );
	double pos[3];
	float rot[4], center[3], inertia[3], mass = 0.0f;
	if ( !body.dynamic || !world.getTransformByHandle( h, pos, rot ) ||
		 !world.getMassDataByHandle( h, mass, center, inertia ) )
		return body;
	double c[3];
	const double local[3] = { center[0], center[1], center[2] };
	b3dop::quatRotate( rot, local, c );
	double d2 = 0.0;
	for ( int k = 0; k < 3; ++k )
		d2 += ( pos[k] + c[k] - point[k] ) * ( pos[k] + c[k] - point[k] );
	body.inertia += static_cast<float>( static_cast<double>( body.mass ) * d2 );
	return body;
}

// Two readings of a body are the same for the Spring conversion (the same mass
// and inertia, to a part in ten thousand).
bool sameSideFXBody( const b3dop::SideFXBody& a, const b3dop::SideFXBody& b )
{
	const auto close = []( float x, float y ) {
		return std::fabs( x - y ) <= 1e-4f * std::max( std::fabs( x ), std::fabs( y ) );
	};
	return a.dynamic == b.dynamic && close( a.mass, b.mass ) && close( a.inertia, b.inertia );
}

// What decides where a SideFX joint's frames sit (not the anchors' positions:
// those are live).
uint64_t sideFXFrameSignature( const b3dop::SideFXJoint& m )
{
	uint64_t h = b3dop::hashBytes( b3dop::kHashSeed, m.rotA, sizeof( m.rotA ) );
	h = b3dop::hashBytes( h, m.rotB, sizeof( m.rotB ) );
	h = b3dop::hashBytes( h, &m.separation, sizeof( m.separation ) );
	return b3dop::mixHash( h, ( m.holdSeparation ? 1 : 0 ) | ( m.offsetOnA ? 2 : 0 ) | ( m.reaim ? 4 : 0 ) |
								  ( m.offsetOnB ? 8 : 0 ) );
}

// A joint frame from its anchor and offset, and back. Identity offsets (Box3D
// nodes) pass the frame through untouched, bit for bit.
b3dop::JointFrame jointFrameOf( const b3dop::JointFrame& anchor, const b3dop::JointFrame& adj )
{
	return b3dop::isIdentityOffset( adj ) ? anchor : b3dop::applyFrameOffset( anchor, adj );
}

} // namespace jointsync

b3dop::JointFrame anchorFrameOf( const b3dop::JointFrame& joint, const b3dop::JointFrame& adj )
{
	return b3dop::isIdentityOffset( adj ) ? joint : b3dop::removeFrameOffset( joint, adj );
}
