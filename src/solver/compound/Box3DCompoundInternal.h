// Box3DCompoundInternal.h
//
// What the Box3DCompound*.cpp files share (the sync, the carried joints, the
// per-step queries): helpers that used to be local to one file.
// Only those files, Box3DGlueEstimate.cpp and Box3DSticky.cpp (memberOfHit) include it.
#pragma once

#include "core/Box3DCompound.h"
#include "solver/Box3DHoudiniUtil.h"
#include "solver/Box3DState.h"
#include "solver/compound/Box3DCompoundSync.h"

#include <algorithm>
#include <cstddef>
#include <unordered_map>
#include <vector>

namespace compoundsync
{

using b3dop::BodyHandle;
using Pose = b3dop::BodyPose;

bool bodyPose( const b3dop::Box3DWorld& w, BodyHandle h, Pose& out );

// Where a piece is when its compound body is at `body`.
Pose placed( const Pose& body, const Box3DCompoundMember& m );

// The centre of mass of a piece placed at `pp`.
void centreOf( const Pose& pp, const Box3DCompoundMember& m, double out[3] );

// A body's centre of mass and velocity, as the rigid body pieceVelocity needs.
bool bodyMotion( const b3dop::Box3DWorld& w, BodyHandle h, b3dop::MergedBody& mb, bool& awake );

// A move event for a piece of `entry` put at `pp`.
b3dop::BodyMove moveAt( Box3DBodyMirror& entry, BodyHandle body, const Pose& pp, bool asleep,
						const float lin[3] = nullptr, const float ang[3] = nullptr );

// Every joint that is not a bond with an end on a parked piece gets a copy on the compound's body
// (Box3DJointEntry::carried, Box3DCompoundJoints.cpp), made again when the compounds or those joints changed. True if
// a joint that cannot be carried (carriable, filtersBodies) has an end on a parked piece: its group must be worked out
// again.
bool carryCompoundJoints( Box3DSharedState& st );

// The member a shape of the compound's body is a copy of (by the key
// shapeKeysByHandle names it with), -1 if none. c.shapeMembers is made again
// when a key is missing, once per `remade` (shapes recreated with the same count
// leave it stale).
int memberOfHit( const Box3DSharedState& st, Box3DCompound& c, uint64_t key, bool& remade );

// Pieces summed at once by mergeInBlocks.
inline constexpr size_t kMassBlock = 1024;

// The mass properties of `count` pieces at rest, summed in blocks on several threads: they add up, so each block's sum
// is a piece of the whole. `pieceAt( i )` gives piece i. Not ok if a piece has no mass.
template <class F> b3dop::MergedBody mergeInBlocks( size_t count, const F& pieceAt )
{
	const size_t blocks = ( count + kMassBlock - 1 ) / kMassBlock;
	std::vector<b3dop::RigidPiece> sums( blocks );
	std::vector<char> summed( blocks, 0 );
	box3dParallelFor(
		blocks,
		[&]( size_t block ) {
			const size_t first = block * kMassBlock;
			std::vector<b3dop::RigidPiece> pieces( std::min( kMassBlock, count - first ) );
			for ( size_t i = 0; i < pieces.size(); ++i )
				pieces[i] = pieceAt( first + i );
			const b3dop::MergedBody mb = b3dop::mergePieces( pieces );
			b3dop::RigidPiece& sum = sums[block];
			for ( int k = 0; k < 3; ++k )
			{
				sum.pos[k] = mb.com[k];
				sum.inertia[k] = static_cast<float>( mb.inertia[4 * k] );
			}
			sum.inertiaOff[0] = static_cast<float>( mb.inertia[1] ); // xy
			sum.inertiaOff[1] = static_cast<float>( mb.inertia[2] ); // xz
			sum.inertiaOff[2] = static_cast<float>( mb.inertia[5] ); // yz
			sum.mass = mb.mass;
			summed[block] = mb.ok;
		},
		2 );
	const bool all = std::find( summed.begin(), summed.end(), static_cast<char>( 0 ) ) == summed.end();
	return all ? b3dop::mergePieces( sums ) : b3dop::MergedBody();
}

} // namespace compoundsync
