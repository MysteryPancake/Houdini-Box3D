// SOP_Box3DMovePieces.cpp

#include "SOP_Box3DMovePieces.h"

#include <GA/GA_AIFSharedStringTuple.h>
#include <GA/GA_Handle.h>
#include <GA/GA_PageHandle.h>
#include <GA/GA_PageIterator.h>
#include <GA/GA_SplittableRange.h>
#include <GEO/GEO_PrimType.h>
#include <GU/GU_Detail.h>
#include <GU/GU_PackedFragment.h>
#include <GU/GU_PackedGeometry.h>
#include <GU/GU_PrimPacked.h>
#include <OP/OP_AutoLockInputs.h>
#include <OP/OP_Operator.h>
#include <OP/OP_OperatorTable.h>
#include <PRM/PRM_Include.h>
#include <UT/UT_Matrix3.h>
#include <UT/UT_Matrix4.h>
#include <UT/UT_ParallelUtil.h>
#include <UT/UT_Quaternion.h>
#include <UT/UT_StringMap.h>
#include <UT/UT_StringSet.h>
#include <UT/UT_Vector3.h>
#include <UT/UT_WorkBuffer.h>
#include <algorithm>
#include <string>

namespace
{

constexpr const char* kNodeName = "box3d_move_pieces";
constexpr const char* kConstraintsParm = "constraints";
constexpr const char* kCopyParm = "attribstocopy";

// Inputs: the pieces at rest (or the constraint network), the simulation
// points, the simulated pieces and the fallback.
constexpr int kSimulatedInput = 2;
constexpr int kFallbackInput = 3;

// Constraint Network: input 0 is a constraint network moved as the asset's
// constraints output does it (Transform Pieces, then reset_world_anchors).
// Attributes to Copy: the fallback Transform Pieces' list.
PRM_Name theConstraintsName( kConstraintsParm, "Constraint Network" );
PRM_Name theCopyName( kCopyParm, "Attributes to Copy" );
PRM_Template theTemplates[] = { PRM_Template( PRM_TOGGLE, 1, &theConstraintsName, PRMzeroDefaults ),
								PRM_Template( PRM_STRING, 1, &theCopyName ), PRM_Template() };

// The names a constraint network's world anchors have: never a piece.
constexpr const char* kAnchorNames[] = { "", "-1" };

// The index of each string of a `name` attribute in a name -> value map, looked
// up once per string and not per element. -1: not in the map. No name is the
// name "", which a piece can have too (as VEX's findattribval).
class NameLookup
{
public:
	NameLookup( const GA_Attribute* attrib, const UT_StringMap<int>& values )
		: myHandle( attrib )
	{
		const auto empty = values.find( UT_StringHolder::theEmptyString );
		if ( empty != values.end() )
			myUnnamed.value = empty->second;
		const GA_AIFSharedStringTuple* strings = attrib ? attrib->getAIFSharedStringTuple() : nullptr;
		if ( !strings || !myHandle.isValid() )
			return;
		for ( GA_AIFSharedStringTuple::iterator it = strings->begin( attrib ); !it.atEnd(); ++it )
		{
			const char* text = it.getString();
			const exint index = static_cast<exint>( it.getHandle() );
			if ( index < 0 || !text || !*text )
				continue;
			if ( static_cast<size_t>( index ) >= myValue.size() )
				myValue.resize( static_cast<size_t>( index ) + 1, myUnnamed );
			const auto found = values.find( UT_StringRef( text ) );
			myValue[static_cast<size_t>( index )] = Entry{ found == values.end() ? -1 : found->second, true };
		}
	}

	bool isValid() const
	{
		return myHandle.isValid();
	}
	bool named( GA_Offset off ) const
	{
		return entry( off ).named;
	}
	int value( GA_Offset off ) const
	{
		return entry( off ).value;
	}
	UT_StringHolder text( GA_Offset off ) const
	{
		return named( off ) ? UT_StringHolder( myHandle.get( off ) ) : UT_StringHolder::theEmptyString;
	}

private:
	struct Entry
	{
		int value = -1;
		bool named = false;
	};

	Entry entry( GA_Offset off ) const
	{
		if ( !myHandle.isValid() || off == GA_INVALID_OFFSET )
			return myUnnamed;
		const exint index = static_cast<exint>( myHandle.getIndex( off ) );
		return index < 0 || static_cast<size_t>( index ) >= myValue.size() ? myUnnamed
																		   : myValue[static_cast<size_t>( index )];
	}

	GA_ROHandleS myHandle;
	Entry myUnnamed;
	std::vector<Entry> myValue;
};

void collectNames( const GA_Attribute* attrib, const GA_Range& range, UT_StringSet& names )
{
	const GA_ROHandleS handle( attrib );
	if ( !handle.isValid() )
		return;
	for ( GA_Iterator it( range ); !it.atEnd(); ++it )
		names.insert( UT_StringHolder( handle.get( *it ) ) );
}

GA_Offset mapped( const std::vector<GA_Offset>& in, GA_Offset off )
{
	if ( in.empty() )
		return off;
	return off >= 0 && static_cast<size_t>( off ) < in.size() ? in[static_cast<size_t>( off )] : GA_INVALID_OFFSET;
}

// The input's offset of each output element, both ranges being in the same
// order. Left empty when the offsets are the same.
void mapOffsets( const std::vector<GA_Offset>& kept, const GA_Range& output, GA_Size numOffsets,
				 std::vector<GA_Offset>& in )
{
	in.assign( static_cast<size_t>( numOffsets ), GA_INVALID_OFFSET );
	size_t i = 0;
	bool same = true;
	for ( GA_Iterator it( output ); !it.atEnd() && i < kept.size(); ++it, ++i )
	{
		in[static_cast<size_t>( *it )] = kept[i];
		same = same && *it == kept[i];
	}
	if ( same )
		in.clear();
}

// Whether the piece of any point in [start, end) changed.
bool anyChanged( const std::vector<int>& pointPiece, const std::vector<char>& changed, GA_Offset start, GA_Offset end )
{
	for ( GA_Offset off = start; off < end; ++off )
	{
		const int piece = pointPiece[static_cast<size_t>( off )];
		if ( piece >= 0 && changed[static_cast<size_t>( piece )] )
			return true;
	}
	return false;
}

UT_Vector3D vec( const double v[3] )
{
	return UT_Vector3D( v[0], v[1], v[2] );
}

// A unit quaternion as a row-vector matrix.
UT_Matrix3D rotation( const double q[4] )
{
	UT_Matrix3D m;
	UT_QuaternionD( q[0], q[1], q[2], q[3] ).getRotationMatrix( m );
	return m;
}

// A scale then a rotation, as a row-vector matrix: Transform Pieces' order.
UT_Matrix3D scaledRotation( const double s[3], const UT_Matrix3D& turn )
{
	UT_Matrix3D m = turn;
	for ( int row = 0; row < 3; ++row )
		for ( int col = 0; col < 3; ++col )
			m( row, col ) *= s[row];
	return m;
}

// A normal of a scaled piece: by the inverse scale, then turned, keeping the
// length it had, as Transform Pieces.
UT_Vector3D scaledNormal( const UT_Vector3D& n, const double s[3], const UT_Matrix3D& turn )
{
	UT_Vector3D out( n.x() / s[0], n.y() / s[1], n.z() / s[2] );
	const double length = out.length();
	if ( length > 0.0 )
		out *= n.length() / length;
	return out * turn;
}

// Whether a normal needs scaledNormal. A scale that is not positive gets here
// only without a fallback input (refusal), and leaves the normals turned.
bool scalesNormals( const double s[3] )
{
	const bool one = s[0] == 1.0 && s[1] == 1.0 && s[2] == 1.0;
	return !one && s[0] > 0.0 && s[1] > 0.0 && s[2] > 0.0;
}

// The point attributes of quaternion type (four floats), which Transform by
// Attribute turns with the piece.
std::vector<GA_Attribute*> quaternionAttribs( GU_Detail& gdp )
{
	std::vector<GA_Attribute*> out;
	for ( GA_AttributeDict::iterator it = gdp.pointAttribs().begin( GA_SCOPE_PUBLIC ); !it.atEnd(); ++it )
		if ( GA_Attribute* attrib = it.attrib();
			 attrib->getTypeInfo() == GA_TYPE_QUATERNION && GA_ROHandleV4D( attrib ).isValid() )
			out.push_back( attrib );
	return out;
}

// Why this node cannot give what the fallback (Transform Pieces, for a network
// then reset_world_anchors) would, or an empty string when it can. It moves P, N
// (point and vertex), v, w and point quaternions by each piece's scale and
// rotation and copies nothing, so it declines: simulation points without
// `orient` or with a `scale` that is not a positive vector (a mirrored or flat
// piece); unnamed pieces; another attribute of a type Transform by Attribute
// moves (a point quaternion is turned only in a network); an attribute to copy
// but `w`, or `age` when the points have one (the pieces must have none, as
// they would keep it); anything but polygons, or packed geometry without N (the
// pieces only, whose rotation is the packed transform).
UT_StringHolder refusal( const GU_Detail& pieces, const GU_Detail& points, bool constraints,
						 const UT_StringRef& copied )
{
	UT_WorkBuffer why;
	if ( !points.findPointAttribute( "orient" ) )
		return "the simulation points have no orient";
	if ( const GA_Attribute* attrib = points.findPointAttribute( "scale" ) )
	{
		const GA_ROHandleV3D scale( attrib );
		if ( !scale.isValid() )
			return "the simulation points' scale is not a vector";
		for ( GA_Iterator it( points.getPointRange() ); !it.atEnd(); ++it )
		{
			const UT_Vector3D s = scale.get( *it );
			if ( !( s.x() > 0.0 && s.y() > 0.0 && s.z() > 0.0 ) )
				return "a simulation point's scale is zero or negative";
		}
	}
	if ( !pieces.findPointAttribute( "name" ) && ( constraints || !pieces.findPrimitiveAttribute( "name" ) ) )
		return "the pieces have no name";
	if ( !constraints )
	{
		if ( pieces.findPointAttribute( "age" ) )
			return "the pieces have an age point attribute";
		const std::string list = copied.toStdString();
		for ( size_t start = 0; start < list.size(); )
		{
			const size_t end = std::min( list.find_first_of( " \t", start ), list.size() );
			const std::string name = list.substr( start, end - start );
			start = end + 1;
			if ( name.empty() || name == "w" || ( name == "age" && !points.findPointAttribute( "age" ) ) )
				continue;
			why.sprintf( "%s is an attribute to copy", name.c_str() );
			return UT_StringHolder( why.buffer() );
		}
	}
	const auto movedHere = [constraints]( const GA_Attribute& attrib, bool vertex ) {
		const GA_TypeInfo type = attrib.getTypeInfo();
		if ( !GAisTransformingType( type ) )
			return true;
		const UT_StringRef& name = attrib.getName();
		if ( vertex )
			return name == "N";
		return name == "P" || name == "N" || name == "v" || ( !constraints && name == "w" ) ||
			   ( constraints && type == GA_TYPE_QUATERNION );
	};
	for ( GA_AttributeDict::iterator it = pieces.pointAttribs().begin( GA_SCOPE_PUBLIC ); !it.atEnd(); ++it )
		if ( !movedHere( *it.attrib(), false ) )
		{
			why.sprintf( "the point attribute %s is of a type Transform Pieces moves", it.attrib()->getName().c_str() );
			return UT_StringHolder( why.buffer() );
		}
	for ( GA_AttributeDict::iterator it = pieces.vertexAttribs().begin( GA_SCOPE_PUBLIC ); !it.atEnd(); ++it )
		if ( !movedHere( *it.attrib(), true ) )
		{
			why.sprintf( "the vertex attribute %s is of a type Transform Pieces moves",
						 it.attrib()->getName().c_str() );
			return UT_StringHolder( why.buffer() );
		}
	const GA_Size prims = pieces.getNumPrimitives();
	if ( pieces.countPrimitiveType( GA_PrimitiveTypeId( GEO_PRIMPOLY ) ) == prims )
		return UT_StringHolder();
	if ( constraints )
		return "the network has primitives other than polygons";
	if ( pieces.countPrimitiveType( GU_PackedGeometry::typeId() ) +
			 pieces.countPrimitiveType( GU_PackedFragment::typeId() ) !=
		 prims )
		return "the pieces are not all polygons or all packed geometry";
	if ( pieces.findPointAttribute( "N" ) || pieces.findVertexAttribute( "N" ) )
		return "the packed pieces have N";
	return UT_StringHolder();
}

} // namespace

void SOP_Box3DMovePieces::registerOperator( OP_OperatorTable* table )
{
	table->addOperator( new OP_Operator( kNodeName, "Box3D Move Pieces", create, theTemplates, 2, 4 ) );
	table->addOpHidden( kNodeName );
}

const char* SOP_Box3DMovePieces::inputLabel( OP_InputIdx idx ) const
{
	switch ( idx )
	{
		case 0:
			return "Pieces at Rest or Constraint Network";
		case 1:
			return "Simulation Points";
		case kSimulatedInput:
			return "Simulated Pieces";
		case kFallbackInput:
			return "Fallback (Transform Pieces)";
		default:
			return SOP_Node::inputLabel( idx );
	}
}

OP_Node* SOP_Box3DMovePieces::create( OP_Network* net, const char* name, OP_Operator* op )
{
	return new SOP_Box3DMovePieces( net, name, op );
}

SOP_Box3DMovePieces::SOP_Box3DMovePieces( OP_Network* net, const char* name, OP_Operator* op )
	: SOP_Node( net, name, op )
{
	// Attributes nothing moved keep their data ids, so the nodes and the viewer
	// after this one have nothing to redo for them.
	mySopFlags.setManagesDataIDs( true );
}

SOP_Box3DMovePieces::Source SOP_Box3DMovePieces::sourceOf( const GU_Detail* detail )
{
	Source s;
	if ( detail )
	{
		s.id = detail->getUniqueId();
		s.count = detail->getMetaCacheCount();
	}
	return s;
}

void SOP_Box3DMovePieces::readPieces( const GU_Detail& sim, std::vector<Piece>& out )
{
	const GA_ROHandleV3D p( sim.getP() );
	const GA_ROHandleV3D pivot( &sim, GA_ATTRIB_POINT, "pivot" );
	const GA_ROHandleV3D scale( &sim, GA_ATTRIB_POINT, "scale" );
	const GA_ROHandleT<UT_Vector4D> orient( &sim, GA_ATTRIB_POINT, "orient" );
	const GA_ROHandleV3D w( &sim, GA_ATTRIB_POINT, "w" );
	const GA_ROHandleV3D v( &sim, GA_ATTRIB_POINT, "v" );
	const auto store = []( const GA_ROHandleV3D& h, GA_Offset off, double d[3] ) {
		const UT_Vector3D value = h.isValid() ? h.get( off ) : UT_Vector3D( 0.0, 0.0, 0.0 );
		for ( int i = 0; i < 3; ++i )
			d[i] = value( i );
	};
	out.resize( static_cast<size_t>( sim.getNumPoints() ) );
	UTparallelForLightItems(
		UT_BlockedRange<exint>( 0, static_cast<exint>( out.size() ) ), [&]( const UT_BlockedRange<exint>& r ) {
			for ( exint i = r.begin(); i != r.end(); ++i )
			{
				const GA_Offset off = sim.pointOffset( static_cast<GA_Index>( i ) );
				Piece& piece = out[static_cast<size_t>( i )];
				store( p, off, piece.p );
				store( pivot, off, piece.pivot );
				const UT_Vector3D s = scale.isValid() ? scale.get( off ) : UT_Vector3D( 1.0, 1.0, 1.0 );
				for ( int c = 0; c < 3; ++c )
					piece.scale[c] = s( c );
				store( w, off, piece.w );
				store( v, off, piece.v );
				UT_Vector4D q( 0.0, 0.0, 0.0, 1.0 );
				if ( orient.isValid() )
					q = orient.get( off );
				const double length = q.length();
				if ( length > 0.0 )
					q /= length;
				else
					q.assign( 0.0, 0.0, 0.0, 1.0 );
				for ( int c = 0; c < 4; ++c )
					piece.q[c] = q( c );
			}
		} );
}

bool SOP_Box3DMovePieces::updateNames( const GU_Detail& sim )
{
	const GA_Attribute* attrib = sim.findPointAttribute( "name" );
	const GA_ROHandleS handle( attrib );
	const size_t count = handle.isValid() ? static_cast<size_t>( sim.getNumPoints() ) : 0;
	const GA_DataId id = attrib ? attrib->getDataId() : GA_INVALID_DATAID;
	if ( id != GA_INVALID_DATAID && id == myNameId && count == myNames.size() )
		return false;
	myNameId = id;
	bool differ = count != myNames.size();
	myNames.resize( count );
	for ( size_t i = 0; i < count; ++i )
	{
		const UT_StringHolder& name = handle.get( sim.pointOffset( static_cast<GA_Index>( i ) ) );
		if ( myNames[i] == name )
			continue;
		myNames[i] = name;
		differ = true;
	}
	return differ;
}

void SOP_Box3DMovePieces::rebuild( const GU_Detail& src, const GU_Detail* simulated )
{
	myKept = std::make_unique<GU_Detail>();
	myKept->replaceWith( src );

	// Of several points with one name the first counts, as findattribval's.
	UT_StringMap<int> pieceOf;
	for ( size_t i = 0; i < myNames.size(); ++i )
		pieceOf.emplace( myNames[i], static_cast<int>( i ) );
	if ( myConstraints )
		for ( const char* anchor : kAnchorNames )
			pieceOf.erase( UT_StringRef( anchor ) );
	const NameLookup pointNames( src.findPointAttribute( "name" ), pieceOf );
	const NameLookup primNames( src.findPrimitiveAttribute( "name" ), pieceOf );

	// The primitives without a simulation point. With simulated pieces connected
	// only those that were simulated go: geometry that never was stays.
	GA_OffsetList gone;
	UT_StringSet simulatedNames;
	bool collected = false;
	const bool onlySimulated = simulated && simulated->getNumPoints() > 0;
	// A constraint network keeps every primitive: an end without a piece stays.
	for ( GA_Iterator it( src.getPrimitiveRange() ); !myConstraints && !it.atEnd(); ++it )
	{
		const GA_Offset prim = *it;
		const bool byPrim = primNames.named( prim );
		GA_Offset pt = GA_INVALID_OFFSET;
		if ( !byPrim && src.getPrimitiveVertexCount( prim ) > 0 )
			pt = src.vertexPoint( src.getPrimitiveVertexOffset( prim, 0 ) );
		if ( ( byPrim ? primNames.value( prim ) : pointNames.value( pt ) ) >= 0 )
			continue;
		if ( onlySimulated )
		{
			if ( !collected )
			{
				collectNames( simulated->findPrimitiveAttribute( "name" ), simulated->getPrimitiveRange(),
							  simulatedNames );
				collectNames( simulated->findPointAttribute( "name" ), simulated->getPointRange(), simulatedNames );
				collected = true;
			}
			if ( !simulatedNames.contains( byPrim ? primNames.text( prim ) : pointNames.text( pt ) ) )
				continue;
		}
		gone.append( prim );
	}

	// Deleting and the defragmenting Houdini does after a cook move elements to
	// other offsets but keep their order, so the input's are matched by order.
	std::vector<GA_Offset> inPoints, inVertices, inPrims;
	if ( gone.size() > 0 )
	{
		myKept->destroyPrimitiveOffsets( GA_Range( myKept->getPrimitiveMap(), gone ), true );
		myKept->bumpDataIdsForAddOrRemove( true, true, true );
	}
	for ( GA_Iterator it( myKept->getPointRange() ); !it.atEnd(); ++it )
		inPoints.push_back( *it );
	for ( GA_Iterator it( myKept->getPrimitiveRange() ); !it.atEnd(); ++it )
		inPrims.push_back( *it );
	for ( GA_Iterator it( myKept->getVertexRange() ); !it.atEnd(); ++it )
		inVertices.push_back( *it );
	myKept->defragment();
	mapOffsets( inPoints, myKept->getPointRange(), myKept->getNumPointOffsets(), myInPoint );
	mapOffsets( inPrims, myKept->getPrimitiveRange(), myKept->getNumPrimitiveOffsets(), myInPrim );
	mapOffsets( inVertices, myKept->getVertexRange(), myKept->getNumVertexOffsets(), myInVertex );

	// The piece of a point: by its name, else by its first primitive's, of those
	// left (the input's first may be a deleted one).
	myPointPiece.assign( static_cast<size_t>( myKept->getNumPointOffsets() ), -1 );
	UTparallelFor( GA_SplittableRange( myKept->getPointRange() ), [&]( const GA_SplittableRange& r ) {
		for ( GA_Iterator it( r ); !it.atEnd(); ++it )
		{
			int& piece = myPointPiece[static_cast<size_t>( *it )];
			if ( pointNames.isValid() )
			{
				piece = pointNames.value( mapped( myInPoint, *it ) );
				continue;
			}
			const GA_Offset vertex = myKept->pointVertex( *it );
			piece =
				primNames.value( vertex == GA_INVALID_OFFSET ? GA_INVALID_OFFSET
															 : mapped( myInPrim, myKept->vertexPrimitive( vertex ) ) );
		}
	} );

	// Transform Pieces adds v, and w only as an attribute to copy, which the
	// asset's constraints output has none of.
	for ( const char* name : { "w", "v" } )
		if ( !( myConstraints && UT_StringRef( name ) == "w" ) && !myKept->findPointAttribute( name ) )
			if ( GA_Attribute* attrib = myKept->addFloatTuple( GA_ATTRIB_POINT, name, 3 ) )
				attrib->setTypeInfo( GA_TYPE_VECTOR );
}

void SOP_Box3DMovePieces::movePoints( const GU_Detail& src, const std::vector<char>& changed )
{
	GA_Attribute* const pAttrib = myKept->getP();
	// A constraint network's w is an attribute Transform Pieces leaves alone.
	GA_Attribute* const wAttrib = myConstraints ? nullptr : myKept->findPointAttribute( "w" );
	GA_Attribute* const vAttrib = myKept->findPointAttribute( "v" );
	GA_Attribute* const nAttrib = myKept->findPointAttribute( "N" );
	const GA_ROHandleV3D inP( src.getP() );
	const GA_ROHandleV3D inN( src.findPointAttribute( "N" ) );
	// Each turned by the piece's rotation after its own: q' = qpiece * q.
	const std::vector<GA_Attribute*> quats = quaternionAttribs( *myKept );
	std::vector<GA_ROHandleV4D> inQuats;
	inQuats.reserve( quats.size() );
	for ( const GA_Attribute* attrib : quats )
		inQuats.emplace_back( src.findPointAttribute( attrib->getName() ) );
	// A task owns whole pages, so the handles may unshare them in parallel.
	UTparallelFor( GA_SplittableRange( myKept->getPointRange() ), [&]( const GA_SplittableRange& r ) {
		GA_RWPageHandleV3D p( pAttrib ), w( wAttrib ), v( vAttrib ), n( nAttrib );
		const bool hasN = n.isValid() && inN.isValid();
		std::vector<GA_RWPageHandleV4D> q;
		q.reserve( quats.size() );
		for ( GA_Attribute* attrib : quats )
			q.emplace_back( attrib );
		int last = -1;
		UT_Matrix3D turn, stretched;
		UT_QuaternionD spinBy;
		UT_Vector3D origin, pivot, spin, linear;
		const double* scale = nullptr;
		bool scaleN = false;
		for ( GA_PageIterator page = r.beginPages(); !page.atEnd(); ++page )
		{
			GA_Offset start, end;
			for ( GA_Iterator it( page.begin() ); it.blockAdvance( start, end ); )
			{
				if ( !anyChanged( myPointPiece, changed, start, end ) )
					continue;
				p.setPage( start );
				if ( w.isValid() )
					w.setPage( start );
				if ( v.isValid() )
					v.setPage( start );
				if ( hasN )
					n.setPage( start );
				for ( size_t i = 0; i < q.size(); ++i )
					if ( inQuats[i].isValid() )
						q[i].setPage( start );
				for ( GA_Offset off = start; off < end; ++off )
				{
					const int index = myPointPiece[static_cast<size_t>( off )];
					if ( index < 0 || !changed[static_cast<size_t>( index )] )
						continue;
					if ( index != last )
					{
						const Piece& piece = myPieces[static_cast<size_t>( index )];
						last = index;
						turn = rotation( piece.q );
						scale = piece.scale;
						stretched = scaledRotation( scale, turn );
						scaleN = scalesNormals( scale );
						// From the matrix, as Transform Pieces has it: q or -q, by
						// the matrix's own rule.
						spinBy.updateFromRotationMatrix( turn );
						origin = vec( piece.p );
						pivot = vec( piece.pivot );
						spin = vec( piece.w );
						linear = vec( piece.v );
					}
					const GA_Offset in = mapped( myInPoint, off );
					if ( in == GA_INVALID_OFFSET )
						continue;
					const UT_Vector3D arm = ( inP.get( in ) - pivot ) * stretched;
					p.value( off ) = arm + origin;
					if ( w.isValid() )
						w.value( off ) = spin;
					if ( v.isValid() )
						v.value( off ) = cross( spin, arm ) + linear;
					if ( hasN )
						n.value( off ) = scaleN ? scaledNormal( inN.get( in ), scale, turn ) : inN.get( in ) * turn;
					for ( size_t i = 0; i < q.size(); ++i )
					{
						if ( !inQuats[i].isValid() )
							continue;
						const UT_Vector4D was = inQuats[i].get( in );
						const UT_QuaternionD turned = spinBy * UT_QuaternionD( was[0], was[1], was[2], was[3] );
						q[i].value( off ) = UT_Vector4D( turned[0], turned[1], turned[2], turned[3] );
					}
				}
			}
		}
	} );
	for ( GA_Attribute* attrib : { pAttrib, wAttrib, vAttrib, nAttrib } )
		if ( attrib )
			attrib->bumpDataId();
	for ( GA_Attribute* attrib : quats )
		attrib->bumpDataId();
}

void SOP_Box3DMovePieces::moveVertexNormals( const GU_Detail& src, const std::vector<char>& changed )
{
	GA_Attribute* const attrib = myKept->findVertexAttribute( "N" );
	const GA_ROHandleV3D in( src.findVertexAttribute( "N" ) );
	if ( !attrib || !in.isValid() )
		return;
	UTparallelFor( GA_SplittableRange( myKept->getVertexRange() ), [&]( const GA_SplittableRange& r ) {
		GA_RWPageHandleV3D n( attrib );
		int last = -1;
		UT_Matrix3D turn;
		const double* scale = nullptr;
		bool scaleN = false;
		for ( GA_PageIterator page = r.beginPages(); !page.atEnd(); ++page )
		{
			GA_Offset start, end;
			for ( GA_Iterator it( page.begin() ); it.blockAdvance( start, end ); )
			{
				bool onPage = false;
				for ( GA_Offset off = start; off < end; ++off )
				{
					const GA_Offset pt = myKept->vertexPoint( off );
					const int index = pt == GA_INVALID_OFFSET ? -1 : myPointPiece[static_cast<size_t>( pt )];
					if ( index < 0 || !changed[static_cast<size_t>( index )] )
						continue;
					const GA_Offset inVertex = mapped( myInVertex, off );
					if ( inVertex == GA_INVALID_OFFSET )
						continue;
					if ( !onPage )
						n.setPage( start );
					onPage = true;
					if ( index != last )
					{
						const Piece& piece = myPieces[static_cast<size_t>( index )];
						turn = rotation( piece.q );
						scale = piece.scale;
						scaleN = scalesNormals( scale );
					}
					last = index;
					n.value( off ) =
						scaleN ? scaledNormal( in.get( inVertex ), scale, turn ) : in.get( inVertex ) * turn;
				}
			}
		}
	} );
	attrib->bumpDataId();
}

void SOP_Box3DMovePieces::movePacked( const GU_Detail& src, const std::vector<char>& changed )
{
	if ( !GU_PrimPacked::hasPackedPrimitives( *myKept ) )
		return;
	// Each point turns its own (first) primitive, so the tasks write different
	// ones. The HDK leaves marking the list changed to the caller.
	UTparallelFor( GA_SplittableRange( myKept->getPointRange() ), [&]( const GA_SplittableRange& r ) {
		for ( GA_Iterator it( r ); !it.atEnd(); ++it )
		{
			const int index = myPointPiece[static_cast<size_t>( *it )];
			if ( index < 0 || !changed[static_cast<size_t>( index )] )
				continue;
			const GA_Offset vertex = myKept->pointVertex( *it );
			const GA_Offset prim = vertex == GA_INVALID_OFFSET ? GA_INVALID_OFFSET : myKept->vertexPrimitive( vertex );
			if ( prim == GA_INVALID_OFFSET )
				continue;
			const GA_Offset inPrim = mapped( myInPrim, prim );
			if ( inPrim == GA_INVALID_OFFSET )
				continue;
			GA_Primitive* const out = myKept->getPrimitive( prim );
			const GA_Primitive* const in = src.getPrimitive( inPrim );
			if ( !out || !in || !GU_PrimPacked::isPackedPrimitive( *out ) || !GU_PrimPacked::isPackedPrimitive( *in ) )
				continue;
			UT_Matrix4D rest;
			static_cast<const GU_PrimPacked*>( in )->getLocalTransform4( rest );
			GU_PrimPacked* const packed = static_cast<GU_PrimPacked*>( out );
			const Piece& piece = myPieces[static_cast<size_t>( index )];
			packed->setLocalTransform( UT_Matrix3D( rest ) * scaledRotation( piece.scale, rotation( piece.q ) ) );
			packed->transformDirty();
		}
	} );
	myKept->getPrimitiveList().bumpDataId();
}

void SOP_Box3DMovePieces::releaseKept()
{
	myKept.reset();
	myPieces.clear();
	myPointPiece.clear();
	myInPoint.clear();
	myInVertex.clear();
	myInPrim.clear();
}

bool SOP_Box3DMovePieces::unloadData()
{
	const bool unloaded = SOP_Node::unloadData();
	if ( unloaded )
		releaseKept();
	return unloaded;
}

OP_ERROR SOP_Box3DMovePieces::cookMySop( OP_Context& context )
{
	// Each input is cooked only if used: the fallback only when this node cannot
	// give what it would, the simulated pieces only when it can.
	OP_AutoLockInputs inputs( this );
	if ( inputs.lockInput( 0, context ) >= UT_ERROR_ABORT || inputs.lockInput( 1, context ) >= UT_ERROR_ABORT )
		return error();
	const GU_Detail* const src = inputGeo( 0, context );
	const GU_Detail* const sim = inputGeo( 1, context );
	if ( !src || !sim )
		return error();

	const fpreal t = context.getTime();
	const bool constraints = evalInt( kConstraintsParm, 0, t ) != 0;
	if ( nInputs() > kFallbackInput && getInput( kFallbackInput ) )
	{
		UT_String copied;
		evalString( copied, kCopyParm, 0, t );
		const UT_StringHolder why = refusal( *src, *sim, constraints, UT_StringRef( copied.c_str() ) );
		if ( why.isstring() )
		{
			releaseKept();
			if ( inputs.lockInput( kFallbackInput, context ) >= UT_ERROR_ABORT )
				return error();
			const GU_Detail* const fallback = inputGeo( kFallbackInput, context );
			if ( !fallback )
			{
				addError( SOP_ERR_INVALID_SRC );
				return error();
			}
			gdp->replaceWith( *fallback );
			UT_WorkBuffer text;
			text.sprintf( "From the fallback input: %s", why.c_str() );
			addMessage( SOP_MESSAGE, text.buffer() );
			return error();
		}
	}
	const GU_Detail* simulated = nullptr;
	if ( !constraints && nInputs() > kSimulatedInput && getInput( kSimulatedInput ) )
	{
		if ( inputs.lockInput( kSimulatedInput, context ) >= UT_ERROR_ABORT )
			return error();
		simulated = inputGeo( kSimulatedInput, context );
	}
	const Source source = sourceOf( src ), simulatedSource = sourceOf( constraints ? nullptr : simulated );
	const bool namesDiffer = updateNames( *sim );
	const bool keep =
		!namesDiffer && source == mySource && simulatedSource == mySimulated && constraints == myConstraints && myKept;
	std::vector<Piece> last;
	last.swap( myPieces );
	readPieces( *sim, myPieces );
	if ( !keep )
	{
		myConstraints = constraints;
		rebuild( *src, constraints ? nullptr : simulated );
		mySource = source;
		mySimulated = simulatedSource;
	}

	std::vector<char> changed( myPieces.size(), 1 );
	bool any = !keep;
	if ( keep && last.size() == myPieces.size() )
		for ( size_t i = 0; i < changed.size(); ++i )
		{
			changed[i] = !( last[i] == myPieces[i] );
			any = any || changed[i];
		}
	if ( any )
	{
		movePoints( *src, changed );
		moveVertexNormals( *src, changed );
		movePacked( *src, changed );
	}
	// Shares the pages and the data ids.
	gdp->replaceWith( *myKept );
	return error();
}
