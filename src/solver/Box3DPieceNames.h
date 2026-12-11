// Box3DPieceNames.h
//
// A piece's name as a constraint line names it (Box3DPieceNames.cpp).
#pragma once

#include <string>
#include <unordered_map>

struct Box3DBodyMirror;
struct Box3DObjectSync;

namespace box3dsolver
{

// A piece's `name` as a constraint line names it (sticky lines, pins): its point's, if it is the first with it, else
// null. preparePieceNames makes the object's names (Box3DObjectSync::pieceNames) again when byName changed; call it
// on the solve thread before pieceName, which only reads. objectNames: an RBD Object style body's object name.
void preparePieceNames( Box3DObjectSync* os );
const std::string* pieceName( const std::unordered_map<int, std::string>& objectNames, const Box3DBodyMirror& m );

} // namespace box3dsolver
