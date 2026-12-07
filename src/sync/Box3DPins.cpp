// Box3DPins.cpp
//
// Pins, as RBD Bullet Solver's pin solver (its `pin` SOP Solver DOP, read from Houdini 22.0): a piece whose point has
// `__pin` 1, 2 or 3 is held by a Glue, Hard or Soft constraint line from the world, which the solver adds after the
// step the piece is first pinned in, and while that line holds the piece's velocity is zeroed after every step. A Glue
// pin holds the piece as it is; a Hard or Soft pin holds its position and turns it back to its rotation at rest, as
// Bullet's do (their anchor on the piece is the rest point under its position now). When `__pin` goes back to 0 the
// line goes into the `broken` group (Bullet deletes it) and leaves `pinconstraints`, and the next joint sync drops its
// joint. A pin that Break Thresholds broke stays in the group, so the piece is pinned again only after its `__pin` was
// 0. Everything is in the lines and the point attribute: a scrub or reload pins the same pieces.
#include "Box3DJointSyncInternal.h"
#include "Box3DSolverInternal.h"

#include <GU/GU_PrimPoly.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <utility>

namespace box3dsolver
{

namespace
{

// Changes with the attribute's data id and the point count (an added or removed point moves the offsets).
uint64_t pinSignature( const GU_Detail* gdp )
{
	const GA_Attribute* a = gdp->findPointAttribute( kPinAttribName );
	const uint64_t h = b3dop::mixHash( b3dop::kHashSeed, static_cast<uint64_t>( gdp->getNumPoints() ) );
	return b3dop::mixHash( h, a ? static_cast<uint64_t>( a->getDataId() ) + 1 : 0 );
}

const Box3DPinEntry* findPin( const Box3DObjectSync& os, int64_t off )
{
	if ( off < 0 )
		return nullptr;
	const GA_Offset o = static_cast<GA_Offset>( off );
	const auto it = std::lower_bound( os.pins.begin(), os.pins.end(), o,
									  []( const Box3DPinEntry& e, GA_Offset x ) { return e.off < x; } );
	return it != os.pins.end() && it->off == o ? &*it : nullptr;
}

// The SideFX data a `__pin` value's line uses: false for a value that pins nothing.
bool pinType( int pin, b3dop::SideFXType& out )
{
	switch ( pin )
	{
		case 1:
			out = b3dop::SideFXType::Glue;
			return true;
		case 2:
			out = b3dop::SideFXType::Hard;
			return true;
		case 3:
			out = b3dop::SideFXType::Soft;
			return true;
		default:
			return false;
	}
}

const char* defaultDataName( b3dop::SideFXType t )
{
	switch ( t )
	{
		case b3dop::SideFXType::Glue:
			return "Glue";
		case b3dop::SideFXType::Hard:
			return "Hard";
		case b3dop::SideFXType::Soft:
			return "Soft";
		default:
			return "";
	}
}

// The data name a line of SideFX data `t` takes in `net`: the type's default name if a kind has it, else the first
// such kind's in name order (the kinds are a hash map). Null: the network has none.
const std::string* kindNameFor( const Box3DJointNetwork& net, b3dop::SideFXType t )
{
	const std::string* best = nullptr;
	bool bestDefault = false;
	for ( const auto& kv : net.kinds )
	{
		if ( !kv.second.sideFX || kv.second.sideFXType != t )
			continue;
		const bool isDefault = kv.first == defaultDataName( t );
		if ( !best || ( isDefault && !bestDefault ) || ( isDefault == bestDefault && kv.first < *best ) )
		{
			best = &kv.first;
			bestDefault = isDefault;
		}
	}
	return best;
}

// Where a pin of a piece in object `objectId` goes: that object's internal network (its ConstraintGeometry) if it has
// the data, else the external network with the lowest key that has it. Null: none.
const Box3DJointNetwork* pickPinNetwork( const Box3DSharedState& st, int objectId, b3dop::SideFXType t,
										 uint64_t& keyOut, const std::string*& kindOut )
{
	const Box3DJointNetwork* best = nullptr;
	bool bestInternal = false;
	for ( const auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.visited != st.syncStamp )
			continue;
		const bool internal = net.relName.empty();
		if ( internal && net.objectId != objectId )
			continue;
		const std::string* kind = kindNameFor( net, t );
		if ( !kind )
			continue;
		if ( !best || ( internal && !bestInternal ) || ( internal == bestInternal && kv.first < keyOut ) )
		{
			best = &net;
			bestInternal = internal;
			keyOut = kv.first;
			kindOut = kind;
		}
	}
	return best;
}

const SIM_Geometry* readableNetwork( const Box3DSharedState& st, SIM_ObjectArray& objects,
									 const Box3DJointNetwork& net )
{
	const SIM_Object* obj = box3dObjectById( objects, net.objectId, st.objectsSorted );
	if ( !obj )
		return nullptr;
	NetworkSource src;
	src.inGroup = net.inGroup;
	src.relName = net.relName;
	return networkGeometry( *obj, src );
}

// What a plan depends on: the bodies and their names, the pinned points, and each network's pin lines, `broken`
// group, names and primitive count (a network read again from its SOP every step loses the lines the solver added).
// Summed, so the order the maps keep does not matter.
uint64_t pinStateKey( const Box3DSharedState& st, SIM_ObjectArray& objects )
{
	uint64_t h = b3dop::mixHash( b3dop::mixHash( b3dop::kHashSeed, st.bodyVersion ), st.nameVersion );
	for ( const auto& kv : st.objectSync )
		if ( kv.second.visited == st.syncStamp && !kv.second.pins.empty() )
			h += b3dop::mixHash( static_cast<uint64_t>( kv.first ), kv.second.pinSig );
	for ( const auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.visited != st.syncStamp )
			continue;
		const SIM_Geometry* geo = readableNetwork( st, objects, net );
		if ( !geo )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		const GU_Detail* gdp = lock.getGdp();
		if ( !gdp )
			continue;
		const GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kPinGroup );
		const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
		const GA_Attribute* name = gdp->findPointAttribute( "name" );
		uint64_t n = b3dop::mixHash( b3dop::kHashSeed, kv.first );
		n = b3dop::mixHash( n, grp ? static_cast<uint64_t>( grp->getDataId() ) + 1 : 0 );
		n = b3dop::mixHash( n, broken ? static_cast<uint64_t>( broken->getDataId() ) + 1 : 0 );
		n = b3dop::mixHash( n, name ? static_cast<uint64_t>( name->getDataId() ) + 1 : 0 );
		n = b3dop::mixHash( n, static_cast<uint64_t>( gdp->getNumPrimitives() ) );
		n = b3dop::mixHash( n, static_cast<uint64_t>( net.kinds.size() ) );
		h += n;
	}
	return h;
}

// A pin line a network holds: its piece's name (the end that names one), and whether it holds (not in `broken`).
struct PinLine
{
	uint64_t network = 0;
	GA_Offset prim = GA_INVALID_OFFSET;
	std::string piece;
	bool live = false;
};

// A pin to add: the piece, its network and the data name of its line.
struct PinAdd
{
	Box3DBodyMirror* entry = nullptr;
	b3dop::SideFXType type = b3dop::SideFXType::Glue;
	const std::string* kind = nullptr;
	const std::string* piece = nullptr;
};

struct NetworkWrites
{
	std::vector<PinAdd> adds;
	std::vector<GA_Offset> releases;
};

void readPinLines( const Box3DSharedState& st, SIM_ObjectArray& objects, std::vector<PinLine>& out )
{
	for ( const auto& kv : st.jointNetworks )
	{
		const Box3DJointNetwork& net = kv.second;
		if ( net.visited != st.syncStamp )
			continue;
		const SIM_Geometry* geo = readableNetwork( st, objects, net );
		if ( !geo )
			continue;
		SIM_GeometryAutoReadLock lock( geo );
		const GU_Detail* gdp = lock.getGdp();
		if ( !gdp )
			continue;
		const GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kPinGroup );
		if ( !grp || grp->isEmpty() )
			continue;
		const GA_ROHandleS nameH( gdp, GA_ATTRIB_POINT, "name" );
		const GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
		const GA_Range lineRange( *grp );
		for ( GA_Iterator it( lineRange ); !it.atEnd(); ++it )
		{
			const GA_Offset prim = *it;
			PinLine line;
			line.network = kv.first;
			line.prim = prim;
			line.live = !( broken && broken->containsOffset( prim ) );
			if ( nameH.isValid() )
				for ( GA_Size k = 0; k < gdp->getPrimitiveVertexCount( prim ) && line.piece.empty(); ++k )
				{
					const char* name = nameH.get( gdp->vertexPoint( gdp->getPrimitiveVertexOffset( prim, k ) ) );
					if ( name && *name )
						line.piece = name;
				}
			out.push_back( std::move( line ) );
		}
	}
}

// Appends the pins' lines to `gdp`, in kPinGroup: point 0 on the piece, point 1 the world (Bullet's order), both at the
// piece's position. Glue: current_P / current_orient there with no turn, so the joint holds the piece as it is (as a
// sticky line). Hard and Soft: the piece's anchor is its rest point under that position, so the joint made from P /
// orient at rest turns the piece back to its rest rotation, and their current_orient (when the network has it) is 0,
// "not written". The settings are Bullet's pin lines'; a float attribute made here is "not set" on the other lines.
void writePinLines( GU_Detail* gdp, const std::vector<PinAdd>& adds, const b3dop::Box3DWorld& world )
{
	bool glue = false, soft = false, positioned = false; // positioned: Hard or Soft
	for ( const PinAdd& a : adds )
	{
		glue = glue || a.type == b3dop::SideFXType::Glue;
		soft = soft || a.type == b3dop::SideFXType::Soft;
		positioned = positioned || a.type != b3dop::SideFXType::Glue;
	}
	const auto ensureFloatPrim = [&]( const char* name ) {
		if ( !gdp->findPrimitiveAttribute( name ) )
			gdp->addFloatTuple( GA_ATTRIB_PRIMITIVE, name, 1,
								GA_Defaults( static_cast<double>( b3dop::kUnsetFloat ) ) );
	};
	if ( !gdp->findPointAttribute( "name" ) )
		gdp->addStringTuple( GA_ATTRIB_POINT, "name", 1 );
	if ( !gdp->findPrimitiveAttribute( kConstraintName ) )
		gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, kConstraintName, 1 );
	if ( glue )
	{
		ensureFloatPrim( "strength" );
		if ( !gdp->findPointAttribute( kCurrentP ) )
			gdp->addFloatTuple( GA_ATTRIB_POINT, kCurrentP, 3, GA_Defaults( 0.0 ) );
		if ( !gdp->findPointAttribute( kCurrentOrient ) )
		{
			gdp->addFloatTuple( GA_ATTRIB_POINT, kCurrentOrient, 4, GA_Defaults( 0.0 ) );
			if ( GA_Attribute* a = gdp->findPointAttribute( kCurrentOrient ) )
				a->setTypeInfo( GA_TYPE_QUATERNION );
		}
	}
	if ( positioned )
	{
		if ( !gdp->findPrimitiveAttribute( jointsync::kConstraintType ) )
			gdp->addStringTuple( GA_ATTRIB_PRIMITIVE, jointsync::kConstraintType, 1 );
		ensureFloatPrim( "restlength" );
	}
	if ( soft )
	{
		ensureFloatPrim( "stiffness" );
		ensureFloatPrim( "dampingratio" );
	}

	GA_RWHandleV3D pH( gdp->getP() );
	GA_RWHandleS nameH( gdp, GA_ATTRIB_POINT, "name" );
	GA_RWHandleQD orientH( gdp, GA_ATTRIB_POINT, "orient" );
	GA_RWHandleV3D currentPH( gdp, GA_ATTRIB_POINT, kCurrentP );
	GA_RWHandleQD currentQH( gdp, GA_ATTRIB_POINT, kCurrentOrient );
	GA_RWHandleS kindH( gdp, GA_ATTRIB_PRIMITIVE, kConstraintName );
	GA_RWHandleS typeH( gdp, GA_ATTRIB_PRIMITIVE, jointsync::kConstraintType );
	GA_RWHandleF strengthH( gdp, GA_ATTRIB_PRIMITIVE, "strength" );
	GA_RWHandleF restH( gdp, GA_ATTRIB_PRIMITIVE, "restlength" );
	GA_RWHandleF stiffnessH( gdp, GA_ATTRIB_PRIMITIVE, "stiffness" );
	GA_RWHandleF dampingH( gdp, GA_ATTRIB_PRIMITIVE, "dampingratio" );
	// Bullet's pin lines have -1: no primitive of the input (Update from Input finds a constraint by it).
	GA_RWHandleI primIdH( gdp, GA_ATTRIB_PRIMITIVE, kPrimId );
	GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kPinGroup );
	if ( !grp )
		grp = gdp->newPrimitiveGroup( kPinGroup );

	const UT_QuaternionD identity( 0.0, 0.0, 0.0, 1.0 );
	const UT_QuaternionD unwritten( 0.0, 0.0, 0.0, 0.0 );
	for ( const PinAdd& a : adds )
	{
		GU_PrimPoly* poly = GU_PrimPoly::build( gdp, 2, GU_POLY_OPEN, 1 );
		if ( !poly )
			continue;
		const Box3DBodyMirror& m = *a.entry;
		double now[3] = { m.pos[0], m.pos[1], m.pos[2] };
		float rot[4];
		world.getTransformByHandle( m.handle, now, rot ); // leaves `now` as the mirror's if it fails
		double rest[3] = { now[0], now[1], now[2] };
		jointsync::AnchorBody body;
		body.handle = m.handle;
		body.entry = &m;
		jointsync::nowToRest( world, body, rest );
		const bool isGlue = a.type == b3dop::SideFXType::Glue;
		const GA_Offset piece = poly->getPointOffset( 0 ), fixed = poly->getPointOffset( 1 );
		pH.set( piece, UT_Vector3D( rest[0], rest[1], rest[2] ) );
		pH.set( fixed, UT_Vector3D( now[0], now[1], now[2] ) );
		nameH.set( piece, a.piece->c_str() );
		nameH.set( fixed, "" );
		for ( const GA_Offset pt : { piece, fixed } )
		{
			if ( orientH.isValid() )
				orientH.set( pt, identity );
			if ( isGlue )
				currentPH.set( pt, UT_Vector3D( now[0], now[1], now[2] ) );
			if ( currentQH.isValid() )
				currentQH.set( pt, isGlue ? identity : unwritten );
		}
		const GA_Offset prim = poly->getMapOffset();
		kindH.set( prim, a.kind->c_str() );
		if ( isGlue )
		{
			strengthH.set( prim, -1.0f ); // never breaks
		}
		else
		{
			typeH.set( prim, "all" );
			restH.set( prim, 0.0f );
			if ( a.type == b3dop::SideFXType::Soft )
			{
				stiffnessH.set( prim, 1e10f );
				dampingH.set( prim, 1.0f );
			}
		}
		if ( primIdH.isValid() )
			primIdH.set( prim, -1 );
		grp->addOffset( prim );
	}
	for ( GA_Attribute* attr :
		  { gdp->getP(), gdp->findPointAttribute( "name" ), gdp->findPointAttribute( "orient" ),
			gdp->findPointAttribute( kCurrentP ), gdp->findPointAttribute( kCurrentOrient ),
			gdp->findPrimitiveAttribute( kConstraintName ), gdp->findPrimitiveAttribute( jointsync::kConstraintType ),
			gdp->findPrimitiveAttribute( "strength" ), gdp->findPrimitiveAttribute( "restlength" ),
			gdp->findPrimitiveAttribute( "stiffness" ), gdp->findPrimitiveAttribute( "dampingratio" ),
			gdp->findPrimitiveAttribute( kPrimId ) } )
		if ( attr )
			attr->bumpDataId();
	grp->bumpDataId();
}

// Released pins: into `broken`, out of kPinGroup.
void releasePinLines( GU_Detail* gdp, const std::vector<GA_Offset>& prims )
{
	GA_PrimitiveGroup* grp = gdp->findPrimitiveGroup( kPinGroup );
	GA_PrimitiveGroup* broken = gdp->findPrimitiveGroup( kBrokenGroup );
	if ( !broken )
		broken = gdp->newPrimitiveGroup( kBrokenGroup );
	const GA_IndexMap& map = gdp->getPrimitiveMap();
	for ( const GA_Offset prim : prims )
	{
		if ( !map.isOffsetActive( prim ) )
			continue;
		broken->addOffset( prim );
		if ( grp )
			grp->removeOffset( prim );
	}
	broken->bumpDataId();
	if ( grp )
		grp->bumpDataId();
}

// Works out which pins to add and release and which pieces the lines hold (st.pinHeld), and writes the lines.
PinStats planPins( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	PinStats stats;
	std::vector<PinLine> lines;
	readPinLines( st, objects, lines );
	// Each piece's lines, by network and name (another object's piece may share the name): whether one holds.
	using PieceKey = std::pair<uint64_t, std::string>;
	std::map<PieceKey, bool> lineHolds;
	for ( const PinLine& l : lines )
	{
		bool& holds = lineHolds[{ l.network, l.piece }];
		holds = holds || l.live;
	}

	st.pinHeld.clear();
	st.pinIdle.clear();
	std::map<uint64_t, NetworkWrites> writes; // by network key: written in the same order every time
	std::set<PieceKey> pinned;
	bool namesUnknown = false;
	const std::unordered_map<int, std::string> noObjectNames; // whole objects are not pinned
	for ( auto& kv : st.objectSync )
	{
		Box3DObjectSync& os = kv.second;
		if ( os.visited != st.syncStamp || os.wholeObject || os.pins.empty() )
			continue;
		preparePieceNames( &os );
		for ( Box3DBodyMirror* m : os.bodies )
		{
			const Box3DPinEntry* pin = findPin( os, m->pointOff );
			b3dop::SideFXType type;
			if ( !pin || !pinType( pin->pin, type ) )
				continue;
			if ( !m->dynamic() )
			{ // a static or animated piece is not pinned (its line, if any, is released)
				st.pinIdle.push_back( m );
				continue;
			}
			uint64_t key = 0;
			const std::string* kind = nullptr;
			if ( !pickPinNetwork( st, m->objectId, type, key, kind ) )
			{
				++stats.noNetwork;
				continue;
			}
			const std::string* name = pieceName( noObjectNames, *m );
			if ( !name )
			{
				namesUnknown = namesUnknown || !os.namesKnown;
				++stats.noName;
				continue;
			}
			PieceKey piece{ key, *name };
			pinned.insert( piece );
			const auto has = lineHolds.find( piece );
			if ( has != lineHolds.end() )
			{
				// Its line holds, or Break Thresholds broke it: pinned again only after `__pin` was 0.
				if ( has->second )
					st.pinHeld.push_back( m );
				continue;
			}
			writes[key].adds.push_back( { m, type, kind, name } );
			lineHolds.emplace( std::move( piece ), true ); // a piece that shares its name is pinned once
		}
	}
	// The lines of pieces no longer pinned. Not while some object's names are unknown: its pieces' lines could be any.
	size_t released = 0;
	if ( !namesUnknown )
		for ( const PinLine& l : lines )
			if ( !pinned.count( { l.network, l.piece } ) )
			{
				writes[l.network].releases.push_back( l.prim );
				++released;
			}

	size_t added = 0;
	for ( auto& kv : writes )
	{
		const auto netIt = st.jointNetworks.find( kv.first );
		if ( netIt == st.jointNetworks.end() )
			continue;
		Box3DJointNetwork& net = netIt->second;
		SIM_Object* obj = box3dObjectById( objects, net.objectId, st.objectsSorted );
		NetworkSource src;
		src.inGroup = net.inGroup;
		src.relName = net.relName;
		SIM_GeometryCopy* geo = obj ? writableNetworkGeometry( *obj, src ) : nullptr;
		if ( !geo )
		{
			stats.noNetwork += static_cast<int>( kv.second.adds.size() );
			continue;
		}
		{
			SIM_GeometryAutoWriteLock lock( geo );
			GU_Detail* gdp = &lock.getGdp();
			if ( !kv.second.adds.empty() )
				writePinLines( gdp, kv.second.adds, st.world );
			if ( !kv.second.releases.empty() )
				releasePinLines( gdp, kv.second.releases );
		}
		added += kv.second.adds.size();
		// Held once their lines are written: a piece whose line could not be is left alone.
		for ( const PinAdd& a : kv.second.adds )
			st.pinHeld.push_back( a.entry );
		// The whole network to read next step: the fingerprint is not ours to keep.
		net.fingerprint = 0;
		net.valueKnown = false;
		net.appended.clear();
	}
	st.pinLines = lines.size() - released + added > 0;
	return stats;
}

// The pieces the pins hold stop, as Bullet's pin solver zeroes `v` and `w` after its step: in Box3D, the mirror and
// the point, so the next sync sees no edit. A sleeping piece already has none; a glued piece's compound moves it.
void zeroHeldPieces( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	std::vector<Box3DBodyMirror*> moving;
	for ( Box3DBodyMirror* m : st.pinHeld )
	{
		if ( m->inCompound || !m->dynamic() )
			continue;
		bool any = false;
		for ( int k = 0; k < 3; ++k )
			any = any || m->lin[k] != 0.0f || m->ang[k] != 0.0f;
		if ( any )
			moving.push_back( m );
	}
	if ( moving.empty() )
		return;
	std::sort( moving.begin(), moving.end(),
			   []( const Box3DBodyMirror* a, const Box3DBodyMirror* b ) { return a->objectId < b->objectId; } );
	const float zero[3] = { 0.0f, 0.0f, 0.0f };
	for ( size_t i = 0; i < moving.size(); )
	{
		const int objectId = moving[i]->objectId;
		size_t end = i;
		while ( end < moving.size() && moving[end]->objectId == objectId )
			++end;
		SIM_Object* obj = box3dObjectById( objects, objectId, st.objectsSorted );
		SIM_GeometryCopy* geo = obj ? box3dWritableGeometry( *obj, SIM_GEOMETRY_DATANAME ) : nullptr;
		if ( geo )
		{
			{
				SIM_GeometryAutoWriteLock lock( geo );
				GU_Detail* gdp = &lock.getGdp();
				GA_RWHandleV3 vH( gdp, GA_ATTRIB_POINT, "v" );
				GA_RWHandleV3 wH( gdp, GA_ATTRIB_POINT, "w" );
				const GA_IndexMap& map = gdp->getPointMap();
				for ( size_t k = i; k < end; ++k )
				{
					Box3DBodyMirror* m = moving[k];
					st.world.setVelocityByHandle( m->handle, zero, zero );
					std::fill( m->lin, m->lin + 3, 0.0f );
					std::fill( m->ang, m->ang + 3, 0.0f );
					const GA_Offset off = static_cast<GA_Offset>( m->pointOff );
					if ( m->pointOff < 0 || !map.isOffsetActive( off ) )
						continue;
					if ( vH.isValid() )
						vH.set( off, UT_Vector3( 0.0f, 0.0f, 0.0f ) );
					if ( wH.isValid() )
						wH.set( off, UT_Vector3( 0.0f, 0.0f, 0.0f ) );
				}
				if ( vH.isValid() )
					vH.bumpDataId();
				if ( wH.isValid() )
					wH.bumpDataId();
			}
			noteOwnWrite( st, *obj );
		}
		i = end;
	}
}

} // namespace

void readPinsOf( Box3DObjectSync& os, const GU_Detail* gdp )
{
	const uint64_t sig = pinSignature( gdp );
	if ( sig == os.pinSig )
		return;
	os.pinSig = sig;
	os.pins.clear();
	const GA_Attribute* attr = gdp->findPointAttribute( kPinAttribName );
	// An int handle also binds a float attribute (truncating), so a float one is read as a float and rounded.
	const bool isFloat = attr && attr->getStorageClass() == GA_STORECLASS_FLOAT;
	const GA_ROHandleI intH( isFloat ? nullptr : attr );
	const GA_ROHandleF floatH( isFloat ? attr : nullptr );
	if ( !intH.isValid() && !floatH.isValid() )
		return;
	for ( GA_Iterator it( gdp->getPointRange() ); !it.atEnd(); ++it )
	{
		const int pin = isFloat ? static_cast<int>( std::lround( floatH.get( *it ) ) ) : intH.get( *it );
		if ( pin > 0 )
			os.pins.push_back( { *it, pin } );
	}
}

void refreshPins( Box3DSharedState& st )
{
	bool any = false;
	for ( const auto& kv : st.objectSync )
		any = any || ( kv.second.visited == st.syncStamp && !kv.second.pins.empty() );
	st.anyPins = any;
}

PinStats updatePins( Box3DSharedState& st, SIM_ObjectArray& objects )
{
	PinStats stats;
	if ( !st.anyPins && !st.pinLines )
	{
		st.pinHeld.clear();
		st.pinIdle.clear();
		st.pinKnown = false;
		return stats;
	}
	// The held pieces stand while the bodies do (bodyVersion is in the key); a piece that stopped or started being
	// dynamic plans again.
	bool plan = !st.pinKnown || pinStateKey( st, objects ) != st.pinKey;
	for ( size_t i = 0; !plan && i < st.pinHeld.size(); ++i )
		plan = !st.pinHeld[i]->dynamic();
	for ( size_t i = 0; !plan && i < st.pinIdle.size(); ++i )
		plan = st.pinIdle[i]->dynamic();
	if ( plan )
	{
		stats = planPins( st, objects );
		// After the writes (every lock released): they are not a change.
		st.pinKey = pinStateKey( st, objects );
		st.pinKnown = true;
		st.pinNoName = stats.noName;
		st.pinNoNetwork = stats.noNetwork;
	}
	else
	{
		stats.noName = st.pinNoName;
		stats.noNetwork = st.pinNoNetwork;
	}
	zeroHeldPieces( st, objects );
	return stats;
}

} // namespace box3dsolver
