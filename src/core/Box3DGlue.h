// Box3DGlue.h
//
// Header-only, Houdini-free: SideFX Glue's impulse model (the Glue Constraint
// Relationship help, as the Bullet solver runs it). A glued pair moves as one
// until things colliding with it put enough impulse on the bond:
//   * every body collects the impulse of its contacts (hits) over the step;
//   * that impulse spreads over the bond network, `iterations` rounds: a body
//     keeps a share of 1 and gives each neighbour a share of the bond's
//     propagation rate (0 to 1), all divided by the sum of the shares;
//   * each bond adds the impulses its two bodies ended up with to its `impact`,
//     after that has decayed by the half-life;
//   * a bond whose impact passes its strength (< 0: never) breaks. So does one
//     whose decayed impact plus the spread estimates (core/Box3DGlueEstimateMath.h:
//     what Bullet breaks glue on before the step, from every contact point of
//     the glued body) passes it, and that impact is what it reports then.
// A hit is the normal impulse of a body's contacts, as in Bullet, so a body
// resting on something adds its weight every step. A piece hanging from its
// bond has no contacts and holds at any strength.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace b3dop
{

// An impact below this (N*s) is zero: a decayed impact would otherwise halve
// for minutes before it underflowed, and the frame would not be idle until it
// did. Far below anything a bond's strength is set against.
inline constexpr float kGlueImpactFloor = 1e-6f;

// The most rounds of propagation a bond may ask for: each costs a pass over
// every bond every frame, so a typo (1e6) must not freeze the solve.
inline constexpr int kMaxGlueIterations = 1000;

struct GlueParams
{
	float strength = 10000.0f; // impulse to break; < 0 never
	float halfLife = 0.1f;	   // seconds for the impact to halve
	float rate = 1.0f;		   // propagation rate, clamped to 0..1
	int iterations = 1;		   // rounds of propagation; < 1 counts as 1
};

// A propagation rate kept to 0..1. A non-finite one (std::clamp would pass a
// NaN on, and every share it touches would become NaN) takes the default.
inline float glueRate( float rate )
{
	if ( !std::isfinite( rate ) )
		return GlueParams().rate;
	return std::clamp( rate, 0.0f, 1.0f );
}

// One bond between two nodes (bodies). `impact` is the Glue's `impact`
// attribute: it persists from step to step.
struct GlueBond
{
	int a = -1, b = -1;
	GlueParams params;
	float impact = 0.0f;
};

// The impulse each node ends up with after `rounds` rounds of propagation.
// `hits` per node; bonds with fewer iterations than the round stop carrying
// (an impulse never travels more bonds than the bond's iterations).
inline void glueSpread( const std::vector<GlueBond>& bonds, std::vector<float>& hits )
{
	int rounds = 1;
	for ( const GlueBond& bond : bonds )
		rounds = std::min( std::max( rounds, bond.params.iterations ), kMaxGlueIterations );
	const size_t n = hits.size();
	// Kept between calls (every frame): no allocation. `next` trades buffers
	// with `hits` below; both are fully overwritten each round.
	thread_local std::vector<float> next, weight;
	next.resize( n );
	weight.resize( n );
	for ( int round = 0; round < rounds; ++round )
	{
		// Each node's total share: itself (1) and its bonds' rates.
		std::fill( weight.begin(), weight.end(), 1.0f );
		for ( const GlueBond& bond : bonds )
		{
			if ( bond.params.iterations <= round )
				continue;
			const float r = glueRate( bond.params.rate );
			weight[static_cast<size_t>( bond.a )] += r;
			weight[static_cast<size_t>( bond.b )] += r;
		}
		for ( size_t i = 0; i < n; ++i )
			next[i] = hits[i] / weight[i];
		for ( const GlueBond& bond : bonds )
		{
			if ( bond.params.iterations <= round )
				continue;
			const float r = glueRate( bond.params.rate );
			const size_t a = static_cast<size_t>( bond.a ), b = static_cast<size_t>( bond.b );
			next[b] += hits[a] * r / weight[a];
			next[a] += hits[b] * r / weight[b];
		}
		hits.swap( next );
	}
}

// The bonds around each node, so a spread can start from the few nodes that
// have an impulse (a wall at rest: its base row) instead of passing over every
// bond. It depends on the bonds' ends, rates and iterations only: whoever keeps
// one between calls clears it when any of those changes, as nothing checks them.
// glueAdvance builds it when it is not built or its bond or node count differs.
struct GlueGraph
{
	bool built = false;
	// Every bond carries in every round, so `weight` holds for all of them;
	// otherwise the spread passes over every bond as glueSpread does.
	bool uniform = false;
	int rounds = 1;
	size_t nodes = 0, bonds = 0;
	std::vector<float> weight;	  // per node: 1 + its bonds' rates
	std::vector<uint32_t> first;  // per node, and one past the last: its run in `around`
	std::vector<uint32_t> around; // bond indices, a node's in increasing order
	void clear()
	{
		built = false;
	}
};

// A bond whose ends are both among `nodes` nodes.
inline bool glueUsable( const GlueBond& bond, size_t nodes )
{
	return bond.a >= 0 && bond.b >= 0 && static_cast<size_t>( bond.a ) < nodes && static_cast<size_t>( bond.b ) < nodes;
}

inline void glueBuildGraph( const std::vector<GlueBond>& bonds, size_t nodes, GlueGraph& g )
{
	g.built = true;
	g.nodes = nodes;
	g.bonds = bonds.size();
	int rounds = 1;
	for ( const GlueBond& bond : bonds )
		if ( glueUsable( bond, nodes ) )
			rounds = std::min( std::max( rounds, bond.params.iterations ), kMaxGlueIterations );
	g.rounds = rounds;
	g.uniform = std::all_of( bonds.begin(), bonds.end(), [&]( const GlueBond& bond ) {
		return !glueUsable( bond, nodes ) || bond.params.iterations >= rounds;
	} );
	if ( !g.uniform )
		return;
	// The weights summed in bond order, as glueSpread sums them, so the two
	// spreads give the same bits.
	g.weight.assign( nodes, 1.0f );
	g.first.assign( nodes + 1, 0 );
	for ( const GlueBond& bond : bonds )
	{
		if ( !glueUsable( bond, nodes ) )
			continue;
		const float r = glueRate( bond.params.rate );
		g.weight[static_cast<size_t>( bond.a )] += r;
		g.weight[static_cast<size_t>( bond.b )] += r;
		++g.first[static_cast<size_t>( bond.a ) + 1];
		++g.first[static_cast<size_t>( bond.b ) + 1];
	}
	for ( size_t i = 0; i < nodes; ++i )
		g.first[i + 1] += g.first[i];
	g.around.resize( g.first[nodes] );
	std::vector<uint32_t> at( g.first.begin(), g.first.end() - 1 );
	for ( size_t k = 0; k < bonds.size(); ++k )
	{
		if ( !glueUsable( bonds[k], nodes ) )
			continue;
		g.around[at[static_cast<size_t>( bonds[k].a )]++] = static_cast<uint32_t>( k );
		g.around[at[static_cast<size_t>( bonds[k].b )]++] = static_cast<uint32_t>( k );
	}
}

// glueSpread over a uniform graph: each round carries only the bonds that have
// an end with an impulse, in bond order, so the result is glueSpread's to the
// bit. A round where that is a large share of the bonds passes over them all.
// Returns the rounds that carried only those bonds, or -1 (and leaves `hits` as
// it is) when `g` is not a uniform graph built for these bonds and nodes.
inline int glueSpreadFrom( const std::vector<GlueBond>& bonds, const GlueGraph& g, std::vector<float>& hits )
{
	const size_t n = hits.size();
	if ( !g.built || !g.uniform || g.nodes != n || g.bonds != bonds.size() )
		return -1;
	int fromHits = 0;
	thread_local std::vector<float> next;
	thread_local std::vector<uint32_t> carry;
	next.resize( n );
	const auto carryBond = [&]( const GlueBond& bond ) {
		const float r = glueRate( bond.params.rate );
		const size_t a = static_cast<size_t>( bond.a ), b = static_cast<size_t>( bond.b );
		next[b] += hits[a] * r / g.weight[a];
		next[a] += hits[b] * r / g.weight[b];
	};
	for ( int round = 0; round < g.rounds; ++round )
	{
		carry.clear();
		// Past this many listed bonds, sorting them costs more than the pass.
		const size_t most = g.around.size() / 8;
		bool all = false;
		for ( size_t i = 0; i < n; ++i )
		{
			next[i] = hits[i] / g.weight[i];
			// A NaN carries too, as in glueSpread, and so does a -0, which the
			// full pass's +0 shares turn into +0.
			if ( all || ( hits[i] == 0.0f && !std::signbit( hits[i] ) ) )
				continue;
			carry.insert( carry.end(), g.around.begin() + g.first[i], g.around.begin() + g.first[i + 1] );
			all = carry.size() > most;
		}
		if ( all )
		{
			for ( const GlueBond& bond : bonds )
				if ( glueUsable( bond, n ) )
					carryBond( bond );
		}
		else
		{
			// A bond with an impulse at both ends is listed twice.
			std::sort( carry.begin(), carry.end() );
			carry.erase( std::unique( carry.begin(), carry.end() ), carry.end() );
			for ( const uint32_t k : carry )
				carryBond( bonds[k] );
			++fromHits;
		}
		hits.swap( next );
	}
	return fromHits;
}

// One step of `dt` seconds: the bonds' impacts decay, take the propagated
// hits, and those over their strength are listed in `broken` (indices into
// `bonds`). `hits` (per node) is consumed. `estimates` (per node, or empty):
// the frame's impulse estimates (glueContactEstimate): spread the same way, a
// bond whose decayed impact plus its ends' estimates passes its strength breaks
// too, and keeps that as its impact. A bond with a < 0 or b < 0 is ignored.
// `graph` (or null): the bonds' GlueGraph, kept by the caller between steps.
inline void glueAdvance( std::vector<GlueBond>& bonds, std::vector<float> hits, std::vector<float> estimates, float dt,
						 std::vector<int>& broken, GlueGraph* graph = nullptr )
{
	broken.clear();
	// Node counts in `bonds` must fit `hits`.
	const auto usable = [&hits]( const GlueBond& bond ) { return glueUsable( bond, hits.size() ); };
	// Kept between calls: no allocation. Only filled when some bond is ignored;
	// otherwise `bonds` is spread as it is.
	thread_local std::vector<GlueBond> live;
	thread_local std::vector<int> index;
	live.clear();
	index.clear();
	const bool all = std::all_of( bonds.begin(), bonds.end(), usable );
	if ( !all )
	{
		live.reserve( bonds.size() );
		index.reserve( bonds.size() );
		for ( size_t i = 0; i < bonds.size(); ++i )
		{
			if ( !usable( bonds[i] ) )
				continue;
			live.push_back( bonds[i] );
			index.push_back( static_cast<int>( i ) );
		}
	}
	const std::vector<GlueBond>& spread = all ? bonds : live;
	if ( graph && ( !graph->built || graph->nodes != hits.size() || graph->bonds != bonds.size() ) )
		glueBuildGraph( bonds, hits.size(), *graph );
	const bool fromHits = graph && graph->uniform;
	const auto spreadOver = [&]( std::vector<float>& values ) {
		if ( fromHits )
			glueSpreadFrom( bonds, *graph, values );
		else
			glueSpread( spread, values );
	};
	spreadOver( hits );
	const bool estimated = estimates.size() == hits.size() &&
						   std::any_of( estimates.begin(), estimates.end(), []( float e ) { return e > 0.0f; } );
	if ( estimated )
		spreadOver( estimates );
	// Most bonds share a half-life: the decay is worked out once per value.
	float lastHalfLife = 0.0f, lastDecay = 0.0f;
	bool haveDecay = false;
	for ( size_t k = 0; k < spread.size(); ++k )
	{
		const size_t at = all ? k : static_cast<size_t>( index[k] );
		GlueBond& bond = bonds[at];
		const float hl = bond.params.halfLife;
		if ( !haveDecay || !( hl == lastHalfLife ) )
		{
			lastDecay = hl > 0.0f && dt > 0.0f ? std::exp2( -dt / hl ) : ( hl > 0.0f ? 1.0f : 0.0f );
			lastHalfLife = hl;
			haveDecay = true;
		}
		const float decayed = bond.impact * lastDecay;
		bond.impact = decayed + hits[static_cast<size_t>( bond.a )] + hits[static_cast<size_t>( bond.b )];
		if ( bond.impact < kGlueImpactFloor ) // not for NaN: that stays visible
			bond.impact = 0.0f;
		const bool breakable = bond.params.strength >= 0.0f && std::isfinite( bond.params.strength );
		if ( !breakable )
			continue;
		if ( bond.impact > bond.params.strength )
		{
			broken.push_back( static_cast<int>( at ) );
			continue;
		}
		if ( estimated )
		{
			const float before =
				decayed + estimates[static_cast<size_t>( bond.a )] + estimates[static_cast<size_t>( bond.b )];
			if ( before > bond.params.strength )
			{
				bond.impact = before;
				broken.push_back( static_cast<int>( at ) );
			}
		}
	}
}

// The same without estimates: a bond breaks on its propagated hits alone.
inline void glueAdvance( std::vector<GlueBond>& bonds, std::vector<float> hits, float dt, std::vector<int>& broken )
{
	glueAdvance( bonds, std::move( hits ), std::vector<float>(), dt, broken );
}

} // namespace b3dop
