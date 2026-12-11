// Box3DShapeExportState.h
//
// The state of Export Collision Shapes (Box3DGuide.cpp), Box3DSharedState::shapeExport.
#pragma once

#include "solver/Box3DMemory.h"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

// One body's outline in body space (xyz per point; `idx` the points of every
// polyline, `ends` the cumulative count of it after each) and where its points
// and polylines sit in the object's exported geometry.
struct Box3DShapeExportBody
{
	std::vector<float> pts;
	std::vector<int> idx;
	std::vector<uint32_t> ends;
	uint32_t pointStart = 0, lineStart = 0;
};

// What the last full export of one object wrote. `sig` says which bodies and
// shapes it was made for (also stored in the geometry, which is what decides
// whether the lines can be moved instead of rebuilt).
struct Box3DShapeExport
{
	uint64_t sig = 0;
	uint32_t points = 0, lines = 0;
	std::vector<Box3DShapeExportBody> bodies;
};

struct Box3DShapeExportState
{
	// The outlines of each object's bodies, by object id (exportCollisionShapes).
	std::unordered_map<int, Box3DShapeExport> objects;
	// The last step wrote the exported shapes, for the bodies of Box3DSharedState::bodyVersion `bodyVersion`: a step
	// with no move, no scan and the same bodies leaves them as they are.
	bool fresh = false;
	uint64_t bodyVersion = 0;

	size_t bytes() const
	{
		using box3dsolver::bufferBytes;
		size_t n = box3dsolver::hashBytes( objects );
		for ( const auto& [id, object] : objects )
		{
			n += bufferBytes( object.bodies );
			for ( const Box3DShapeExportBody& b : object.bodies )
				n += bufferBytes( b.pts ) + bufferBytes( b.idx ) + bufferBytes( b.ends );
		}
		return n;
	}
};
