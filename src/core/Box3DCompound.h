// Box3DCompound.h
//
// Header-only, Houdini-free: the maths of gluing pieces into one rigid body
// (a compound) and splitting it again.
//   * glueComponents: the groups of nodes joined by glue bonds (union-find).
//   * mergePieces: the one body that carries the pieces' momentum: its centre
//     of mass, mass, inertia, and the linear and angular velocity that keep the
//     pieces' total linear and angular momentum.
//   * pieceVelocity: a piece's velocity on a rigid body, v + w x r. Used to
//     write the pieces back after a step, and to start the bodies a compound
//     splits into.
// A piece's position is its centre of mass and its inertia is about it, in its
// own axes.
#pragma once

#include "core/Box3DGlue.h"
#include "core/Box3DMath.h"
#include "core/Box3DWorld.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace b3dop
{

// The nodes (bodies) joined by bonds. `of[node]` is the component's number,
// counted in order of each component's first node, so the result does not
// depend on the bond order. A bond with an end out of range is ignored.
struct GlueComponents
{
	std::vector<int> of;
	std::vector<int> size; // nodes per component
	int count = 0;
};

inline GlueComponents glueComponents( size_t nodeCount, const std::vector<GlueBond>& bonds )
{
	std::vector<int> parent( nodeCount );
	for ( size_t i = 0; i < nodeCount; ++i )
		parent[i] = static_cast<int>( i );
	auto find = [&]( int x ) {
		while ( parent[static_cast<size_t>( x )] != x )
		{
			parent[static_cast<size_t>( x )] = parent[static_cast<size_t>( parent[static_cast<size_t>( x )] )];
			x = parent[static_cast<size_t>( x )];
		}
		return x;
	};
	for ( const GlueBond& b : bonds )
	{
		if ( b.a < 0 || b.b < 0 || static_cast<size_t>( b.a ) >= nodeCount || static_cast<size_t>( b.b ) >= nodeCount )
			continue;
		const int ra = find( b.a ), rb = find( b.b );
		if ( ra != rb )
			parent[static_cast<size_t>( std::max( ra, rb ) )] = std::min( ra, rb );
	}
	GlueComponents out;
	out.of.assign( nodeCount, -1 );
	std::vector<int> number( nodeCount, -1 );
	for ( size_t i = 0; i < nodeCount; ++i )
	{
		const size_t root = static_cast<size_t>( find( static_cast<int>( i ) ) );
		if ( number[root] < 0 )
		{
			number[root] = out.count++;
			out.size.push_back( 0 );
		}
		out.of[i] = number[root];
		++out.size[static_cast<size_t>( number[root] )];
	}
	return out;
}

// A number for each node's component that stays the same while components
// split and join, so few nodes change theirs. `of` is GlueComponents::of,
// `previous` each node's number before (0: none). A component takes the number
// most of its nodes had, and a number wanted by several goes to the one with the
// most of its nodes; the rest get new ones, counted up from `last`. A node alone
// has 0.
inline std::vector<int> stableGroupNumbers( const std::vector<int>& of, const std::vector<int>& previous, int& last )
{
	const size_t n = std::min( of.size(), previous.size() );
	int count = 0;
	for ( size_t i = 0; i < n; ++i )
		count = std::max( count, of[i] + 1 );
	std::vector<int> size( static_cast<size_t>( count ), 0 );
	std::unordered_map<uint64_t, int> shared; // (component, number) -> nodes
	for ( size_t i = 0; i < n; ++i )
	{
		if ( of[i] < 0 )
			continue;
		++size[static_cast<size_t>( of[i] )];
		if ( previous[i] > 0 )
			++shared[static_cast<uint64_t>( of[i] ) << 32 | static_cast<uint32_t>( previous[i] )];
	}
	std::vector<std::pair<int, uint64_t>> claims; // (-nodes, key): the largest first
	claims.reserve( shared.size() );
	for ( const auto& kv : shared )
		if ( size[static_cast<size_t>( kv.first >> 32 )] > 1 )
			claims.emplace_back( -kv.second, kv.first );
	std::sort( claims.begin(), claims.end() );
	std::vector<int> number( static_cast<size_t>( count ), 0 );
	std::unordered_set<int> taken;
	for ( const auto& claim : claims )
	{
		int& mine = number[static_cast<size_t>( claim.second >> 32 )];
		const int wanted = static_cast<int>( claim.second & 0xffffffffu );
		if ( mine == 0 && taken.insert( wanted ).second )
			mine = wanted;
	}
	std::vector<int> out( of.size(), 0 );
	for ( size_t i = 0; i < n; ++i )
	{
		if ( of[i] < 0 || size[static_cast<size_t>( of[i] )] < 2 )
			continue;
		int& mine = number[static_cast<size_t>( of[i] )];
		if ( mine == 0 )
			mine = ++last;
		out[i] = mine;
	}
	return out;
}

struct RigidPiece
{
	double pos[3] = { 0, 0, 0 }; // centre of mass
	float rot[4] = { 0, 0, 0, 1 };
	float mass = 0.0f;
	// The inertia tensor about the centre of mass in the piece's own axes: xx yy
	// zz, and the off-diagonal terms xy xz yz (zero for principal axes).
	float inertia[3] = { 0, 0, 0 };
	float inertiaOff[3] = { 0, 0, 0 };
	float lin[3] = { 0, 0, 0 };
	float ang[3] = { 0, 0, 0 };
};

// The body the pieces make together.
struct MergedBody
{
	bool ok = false; // false: no mass, or something was not finite
	double com[3] = { 0, 0, 0 };
	float mass = 0.0f;
	double inertia[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 }; // world axes, about com
	float lin[3] = { 0, 0, 0 };						   // of the centre of mass
	float ang[3] = { 0, 0, 0 };
};

// The body-level settings of the one body that carries the pieces (each with its mass): friction, bounce (as Bullet's
// glue clusters), damping, gravity scale and the sleep and continuous collision thresholds are the mass-weighted means.
// Sleep, fast object, fast rotation and fixed rotation are on if any piece has them, contact recycling is off if any
// piece has it off. The rest are the first piece's. Pieces alike give exactly their own values. A negative threshold
// means the default, and is averaged as that.
inline BodyProps mergedBodyProps( const std::vector<std::pair<const BodyProps*, float>>& pieces )
{
	if ( pieces.empty() )
		return BodyProps();
	const BodyProps& first = *pieces[0].first;
	BodyProps out = first;
	constexpr float BodyProps::* kMeans[] = {
		&BodyProps::friction,	  &BodyProps::restitution,	  &BodyProps::linearDamping, &BodyProps::angularDamping,
		&BodyProps::gravityScale, &BodyProps::sleepThreshold, &BodyProps::ccdThreshold };
	const BodyProps defaults;
	const auto value = [&defaults]( const BodyProps& p, float BodyProps::* field ) {
		const bool threshold = field == &BodyProps::sleepThreshold || field == &BodyProps::ccdThreshold;
		return static_cast<double>( threshold && p.*field < 0.0f ? defaults.*field : p.*field );
	};
	double total = 0.0;
	// Summed as differences from the first piece, so no rounding where they agree.
	double sums[std::size( kMeans )] = {};
	for ( const auto& [props, mass] : pieces )
	{
		const double m = mass > 0.0f ? mass : 0.0f;
		total += m;
		for ( size_t k = 0; k < std::size( kMeans ); ++k )
			sums[k] += m * ( value( *props, kMeans[k] ) - value( first, kMeans[k] ) );
		out.enableSleep = out.enableSleep || props->enableSleep;
		out.fastObject = out.fastObject || props->fastObject;
		out.fastRotation = out.fastRotation || props->fastRotation;
		out.fixedRotation = out.fixedRotation || props->fixedRotation;
		out.contactRecycling = out.contactRecycling && props->contactRecycling;
	}
	if ( total > 0.0 )
		for ( size_t k = 0; k < std::size( kMeans ); ++k )
			out.*kMeans[k] = static_cast<float>( value( first, kMeans[k] ) + sums[k] / total );
	return out;
}

namespace compound_detail
{

// out = m^-1 * v for a row-major 3x3; false if it is singular.
inline bool solve3( const double m[9], const double v[3], double out[3] )
{
	const double c0 = m[4] * m[8] - m[5] * m[7];
	const double c1 = m[5] * m[6] - m[3] * m[8];
	const double c2 = m[3] * m[7] - m[4] * m[6];
	const double det = m[0] * c0 + m[1] * c1 + m[2] * c2;
	// Relative to the matrix's size, so a tiny piece (small inertia, any units)
	// still gets a spin. The determinant scales with the cube of the entries.
	double biggest = 0.0;
	for ( int i = 0; i < 9; ++i )
		biggest = std::max( biggest, std::fabs( m[i] ) );
	if ( !( biggest > 0.0 ) || !( std::fabs( det ) > 1e-12 * biggest * biggest * biggest ) )
		return false;
	const double inv = 1.0 / det;
	out[0] = ( c0 * v[0] + ( m[2] * m[7] - m[1] * m[8] ) * v[1] + ( m[1] * m[5] - m[2] * m[4] ) * v[2] ) * inv;
	out[1] = ( c1 * v[0] + ( m[0] * m[8] - m[2] * m[6] ) * v[1] + ( m[2] * m[3] - m[0] * m[5] ) * v[2] ) * inv;
	out[2] = ( c2 * v[0] + ( m[1] * m[6] - m[0] * m[7] ) * v[1] + ( m[0] * m[4] - m[1] * m[3] ) * v[2] ) * inv;
	return true;
}

// The rotation matrix (row-major, the columns the rotated axes) of the unit
// quaternion q, as quatRotate turns the axes.
inline void quatToMatrix( const float q[4], double out[9] )
{
	const double x = q[0], y = q[1], z = q[2], w = q[3];
	out[0] = 1.0 - 2.0 * ( y * y + z * z );
	out[1] = 2.0 * ( x * y - w * z );
	out[2] = 2.0 * ( x * z + w * y );
	out[3] = 2.0 * ( x * y + w * z );
	out[4] = 1.0 - 2.0 * ( x * x + z * z );
	out[5] = 2.0 * ( y * z - w * x );
	out[6] = 2.0 * ( x * z - w * y );
	out[7] = 2.0 * ( y * z + w * x );
	out[8] = 1.0 - 2.0 * ( x * x + y * y );
}

} // namespace compound_detail

// Merge `pieces` into one body. The centre of mass, mass and inertia follow
// from the pieces (parallel axis theorem); the velocity is the one that keeps
// their total linear momentum and their angular momentum about the centre of
// mass. A body whose pieces already move together keeps that velocity.
inline MergedBody mergePieces( const std::vector<RigidPiece>& pieces )
{
	using namespace compound_detail;
	MergedBody out;
	double mass = 0.0, c[3] = { 0, 0, 0 }, p[3] = { 0, 0, 0 };
	for ( const RigidPiece& q : pieces )
	{
		if ( !( q.mass > 0.0f ) || !std::isfinite( q.mass ) )
			return out;
		mass += q.mass;
		for ( int i = 0; i < 3; ++i )
		{
			c[i] += static_cast<double>( q.mass ) * q.pos[i];
			p[i] += static_cast<double>( q.mass ) * q.lin[i];
		}
	}
	if ( !( mass > 0.0 ) )
		return out;
	for ( int i = 0; i < 3; ++i )
	{
		c[i] /= mass;
		out.com[i] = c[i];
		out.lin[i] = static_cast<float>( p[i] / mass );
	}
	out.mass = static_cast<float>( mass );

	double inertia[9] = { 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	double angular[3] = { 0, 0, 0 };
	for ( const RigidPiece& q : pieces )
	{
		// The piece's inertia in world axes: R M R^T, M the tensor in its own axes
		// and the columns of R its axes (rot[r][k] = axis k's component r).
		const double local[9] = { q.inertia[0],	   q.inertiaOff[0], q.inertiaOff[1], q.inertiaOff[0], q.inertia[1],
								  q.inertiaOff[2], q.inertiaOff[1], q.inertiaOff[2], q.inertia[2] };
		double rot[9];
		quatToMatrix( q.rot, rot );
		// Two 3x3 products (R M, then its product with R^T) instead of the four
		// nested sums over the axes: this runs once per piece of a glue group, per
		// break estimate.
		double rm[9];
		for ( int r = 0; r < 3; ++r )
			for ( int l = 0; l < 3; ++l )
				rm[3 * r + l] = rot[3 * r] * local[l] + rot[3 * r + 1] * local[3 + l] + rot[3 * r + 2] * local[6 + l];
		double iw[9];
		for ( int r = 0; r < 3; ++r )
			for ( int s = 0; s < 3; ++s )
				iw[3 * r + s] =
					rm[3 * r] * rot[3 * s] + rm[3 * r + 1] * rot[3 * s + 1] + rm[3 * r + 2] * rot[3 * s + 2];
		const double r[3] = { q.pos[0] - c[0], q.pos[1] - c[1], q.pos[2] - c[2] };
		const double rr = dot3( r, r );
		for ( int a = 0; a < 3; ++a )
			for ( int b = 0; b < 3; ++b )
				inertia[3 * a + b] += iw[3 * a + b] + q.mass * ( ( a == b ? rr : 0.0 ) - r[a] * r[b] );
		const double w[3] = { q.ang[0], q.ang[1], q.ang[2] };
		const double v[3] = { q.lin[0], q.lin[1], q.lin[2] };
		double rxv[3];
		cross3( r, v, rxv );
		for ( int a = 0; a < 3; ++a )
			angular[a] += iw[3 * a] * w[0] + iw[3 * a + 1] * w[1] + iw[3 * a + 2] * w[2] + q.mass * rxv[a];
	}
	for ( int i = 0; i < 9; ++i )
		out.inertia[i] = inertia[i];
	double omega[3] = { 0, 0, 0 };
	solve3( inertia, angular, omega ); // singular: the body does not spin
	for ( int i = 0; i < 3; ++i )
		out.ang[i] = static_cast<float>( omega[i] );
	out.ok = true;
	for ( int i = 0; i < 3; ++i )
		out.ok = out.ok && std::isfinite( out.lin[i] ) && std::isfinite( out.ang[i] );
	return out;
}

// The velocity of a point at `pos` that rides on `body`: v + w x (pos - com).
inline void pieceVelocity( const MergedBody& body, const double pos[3], float lin[3], float ang[3] )
{
	using namespace compound_detail;
	const double r[3] = { pos[0] - body.com[0], pos[1] - body.com[1], pos[2] - body.com[2] };
	const double w[3] = { body.ang[0], body.ang[1], body.ang[2] };
	double wxr[3];
	cross3( w, r, wxr );
	for ( int i = 0; i < 3; ++i )
	{
		lin[i] = static_cast<float>( static_cast<double>( body.lin[i] ) + wxr[i] );
		ang[i] = body.ang[i];
	}
}

} // namespace b3dop
