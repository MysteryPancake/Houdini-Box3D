// Box3DPieceNames.cpp
//
// Piece names for the constraint lines the solver adds (sticky lines, pins):
// Box3DObjectSync::byName read the other way round.
#include "solver/Box3DPieceNames.h"

#include "solver/Box3DSolverInternal.h"

namespace box3dsolver
{

// Box3DObjectSync::byName reversed into pieceNames, again only when byName changed.
void preparePieceNames( Box3DObjectSync* os )
{
	if ( !os || os->wholeObject || !os->namesKnown || os->pieceNamesSig == os->nameSig )
		return;
	os->pieceNames.clear();
	os->pieceNames.reserve( os->byName.size() );
	for ( const auto& [name, mirror] : os->byName )
		os->pieceNames.emplace( mirror, name );
	os->pieceNamesSig = os->nameSig;
}

// As the joint sync finds the piece again.
const std::string* pieceName( const std::unordered_map<int, std::string>& objectNames, const Box3DBodyMirror& m )
{
	const Box3DObjectSync* os = m.sync;
	if ( !os )
		return nullptr;
	// An RBD Object style body is its object, which the joint sync finds by the object's name.
	if ( os->wholeObject )
	{
		const auto it = objectNames.find( m.objectId );
		return it != objectNames.end() && !it->second.empty() ? &it->second : nullptr;
	}
	if ( !os->namesKnown )
		return nullptr;
	const auto it = os->pieceNames.find( &m );
	return it == os->pieceNames.end() ? nullptr : &it->second;
}

} // namespace box3dsolver
