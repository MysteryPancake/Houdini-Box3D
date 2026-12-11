// SideFX Glue's impulse model (core/Box3DGlue.h): propagation as the Glue help
// works it, decay by the half-life, breaking over the strength, and that a
// bond nothing hits never breaks; and the break estimate of Bullet's
// pre-breaking (core/Box3DGlueEstimateMath.h).
#include "TestUtil.h"
#include "core/Box3DGlue.h"
#include "core/Box3DGlueEstimateMath.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>

using namespace b3dop;

namespace
{

GlueBond bond( int a, int b, float rate = 1.0f, float strength = 1e9f, int iterations = 1, float halfLife = 0.1f )
{
	GlueBond g;
	g.a = a;
	g.b = b;
	g.params.rate = rate;
	g.params.strength = strength;
	g.params.iterations = iterations;
	g.params.halfLife = halfLife;
	return g;
}

} // namespace

int main()
{
	// ---- the help's example: A hit with 1000, bonds A-B (rate 1) and A-C (0.5),
	// one round: A 400, B 400, C 200; the bonds then hold 800 and 600.
	{
		std::vector<GlueBond> bonds = { bond( 0, 1, 1.0f ), bond( 0, 2, 0.5f ) };
		std::vector<float> hits = { 1000.0f, 0.0f, 0.0f };
		glueSpread( bonds, hits );
		CHECK( near( hits[0], 400.0, 1e-3 ) && near( hits[1], 400.0, 1e-3 ) && near( hits[2], 200.0, 1e-3 ) );
		std::vector<int> broken;
		bonds = { bond( 0, 1, 1.0f ), bond( 0, 2, 0.5f ) };
		glueAdvance( bonds, { 1000.0f, 0.0f, 0.0f }, 1.0f / 24.0f, broken );
		CHECK( near( bonds[0].impact, 800.0, 1e-3 ) && near( bonds[1].impact, 600.0, 1e-3 ) && broken.empty() );
	}

	// ---- rounds: an impulse goes at most `iterations` bonds along a chain
	{
		std::vector<GlueBond> chain = { bond( 0, 1, 1.0f, 1e9f, 1 ), bond( 1, 2, 1.0f, 1e9f, 1 ) };
		std::vector<float> hits = { 900.0f, 0.0f, 0.0f };
		glueSpread( chain, hits );
		CHECK( hits[2] == 0.0f && hits[1] > 0.0f );
		chain = { bond( 0, 1, 1.0f, 1e9f, 2 ), bond( 1, 2, 1.0f, 1e9f, 2 ) };
		hits = { 900.0f, 0.0f, 0.0f };
		glueSpread( chain, hits );
		CHECK( hits[2] > 0.0f );
	}

	// ---- a rate that is not a number or is out of range: the default, 0 or 1,
	// and no NaN reaches the shares, so the bond still sees the hit and breaks
	{
		const float nan = std::numeric_limits<float>::quiet_NaN();
		const float inf = std::numeric_limits<float>::infinity();
		CHECK( glueRate( nan ) == GlueParams().rate && glueRate( inf ) == GlueParams().rate );
		CHECK( glueRate( -inf ) == GlueParams().rate && glueRate( -0.5f ) == 0.0f );
		CHECK( glueRate( 2.0f ) == 1.0f && glueRate( 0.25f ) == 0.25f );
		std::vector<GlueBond> bonds = { bond( 0, 1, nan, 100.0f ) };
		std::vector<int> broken;
		glueAdvance( bonds, { 1000.0f, 0.0f }, 1.0f / 24.0f, broken );
		CHECK( std::isfinite( bonds[0].impact ) && bonds[0].impact > 0.0f );
		CHECK( broken.size() == 1 );
	}

	// ---- rate 0: nothing leaves the body; the bond only sees its own ends
	{
		std::vector<GlueBond> bonds = { bond( 0, 1, 0.0f ) };
		std::vector<float> hits = { 500.0f, 0.0f };
		glueSpread( bonds, hits );
		CHECK( near( hits[0], 500.0, 1e-3 ) && near( hits[1], 0.0, 1e-3 ) );
	}

	// ---- breaking: over the strength; -1 never; an unhit bond never
	{
		std::vector<int> broken;
		std::vector<GlueBond> bonds = { bond( 0, 1, 1.0f, 100.0f ), bond( 2, 3, 1.0f, -1.0f ) };
		glueAdvance( bonds, { 400.0f, 0.0f, 1e6f, 0.0f }, 1.0f / 24.0f, broken );
		CHECK( broken.size() == 1 && broken[0] == 0 );
		// just under and over the strength (rate 0: the bond sees its own end's
		// hits)
		bonds = { bond( 0, 1, 0.0f, 100.0f ) };
		glueAdvance( bonds, { 99.0f, 0.0f }, 0.0f, broken );
		CHECK( broken.empty() );
		bonds = { bond( 0, 1, 0.0f, 100.0f ) };
		glueAdvance( bonds, { 101.0f, 0.0f }, 0.0f, broken );
		CHECK( broken.size() == 1 );
		bonds = { bond( 0, 1, 1.0f, 1.0f ) };
		for ( int i = 0; i < 100; ++i )
			glueAdvance( bonds, { 0.0f, 0.0f }, 1.0f / 24.0f, broken );
		CHECK( broken.empty() && bonds[0].impact == 0.0f ); // weight is no hit
	}

	// ---- decay: the half-life halves the impact; summed hits accumulate
	{
		std::vector<int> broken;
		std::vector<GlueBond> bonds = { bond( 0, 1, 0.0f, 1e9f, 1, 0.5f ) };
		bonds[0].impact = 1000.0f;
		glueAdvance( bonds, { 0.0f, 0.0f }, 0.5f, broken ); // one half-life
		CHECK( near( bonds[0].impact, 500.0, 1e-2 ) );
		glueAdvance( bonds, { 100.0f, 0.0f }, 0.0f, broken ); // no time: no decay
		CHECK( near( bonds[0].impact, 600.0, 1e-2 ) );
		// a zero half-life forgets at once
		bonds = { bond( 0, 1, 0.0f, 1e9f, 1, 0.0f ) };
		bonds[0].impact = 1000.0f;
		glueAdvance( bonds, { 10.0f, 0.0f }, 0.1f, broken );
		CHECK( near( bonds[0].impact, 10.0, 1e-3 ) );
	}

	// ---- a decayed impact is zero, so a quiet frame is idle again
	{
		std::vector<int> broken;
		std::vector<GlueBond> bonds = { bond( 0, 1, 0.0f, 1e9f, 1, 0.1f ) };
		bonds[0].impact = 1e5f;
		int frames = 0;
		for ( ; frames < 1000 && bonds[0].impact > 0.0f; ++frames )
			glueAdvance( bonds, { 0.0f, 0.0f }, 1.0f / 24.0f, broken );
		// 1e5 down to 1e-6 is 37 half-lives of 0.1 s, at 24 frames a second.
		CHECK( bonds[0].impact == 0.0f && frames > 80 && frames < 100 );
		// A NaN is not hidden by it.
		bonds[0].impact = std::numeric_limits<float>::quiet_NaN();
		glueAdvance( bonds, { 0.0f, 0.0f }, 1.0f / 24.0f, broken );
		CHECK( std::isnan( bonds[0].impact ) );
	}

	// ---- estimates: a bond breaks when its decayed impact plus its ends'
	// estimates passes the strength, and reports that as its impact; the real
	// hits are tested alone
	{
		std::vector<int> broken;
		std::vector<GlueBond> bonds = { bond( 0, 1, 0.0f, 100.0f ) };
		// under: nothing breaks, the impact is the hits'
		glueAdvance( bonds, { 10.0f, 0.0f }, { 60.0f, 30.0f }, 0.0f, broken );
		CHECK( broken.empty() && near( bonds[0].impact, 10.0, 1e-4 ) );
		// over: it breaks and keeps the estimate as its impact
		bonds = { bond( 0, 1, 0.0f, 100.0f ) };
		glueAdvance( bonds, { 10.0f, 0.0f }, { 60.0f, 50.0f }, 0.0f, broken );
		CHECK( broken.size() == 1 && near( bonds[0].impact, 110.0, 1e-4 ) );
		// the decayed impact counts with it: 100 over one half-life is 50
		bonds = { bond( 0, 1, 0.0f, 100.0f, 1, 0.5f ) };
		bonds[0].impact = 100.0f;
		glueAdvance( bonds, { 0.0f, 0.0f }, { 30.0f, 30.0f }, 0.5f, broken );
		CHECK( broken.size() == 1 && near( bonds[0].impact, 110.0, 1e-4 ) );
		// estimates spread like hits: A's 1000 over a bond of rate 1 is 500 at
		// each end, so the bond sees the whole 1000
		bonds = { bond( 0, 1, 1.0f, 900.0f ) };
		glueAdvance( bonds, { 0.0f, 0.0f }, { 1000.0f, 0.0f }, 0.0f, broken );
		CHECK( broken.size() == 1 && near( bonds[0].impact, 1000.0, 1e-4 ) );
		// never-breaking and estimates of zero change nothing
		bonds = { bond( 0, 1, 0.0f, -1.0f ) };
		glueAdvance( bonds, { 0.0f, 0.0f }, { 1e9f, 1e9f }, 0.0f, broken );
		CHECK( broken.empty() );
		bonds = { bond( 0, 1, 0.0f, 100.0f ) };
		glueAdvance( bonds, { 0.0f, 0.0f }, { 0.0f, 0.0f }, 0.0f, broken );
		CHECK( broken.empty() && bonds[0].impact == 0.0f );
	}

	// ---- the estimate of Bullet's pre-breaking: (1 + e v) v / d at each contact
	// point. Two 1000 kg unit boxes in a row landing flat on the ground at 7 m/s:
	// a rigid body of 2000 kg, inertia 333.3 about x and 833.3 about y and z,
	// with eight points under it at x = -1, 0, 0, 1 and z = +-0.5. Each point's
	// denominator is 1 / 2000 + x^2 / 833.3 + z^2 / 333.3 (0.00245 at x = +-1,
	// 0.00125 at x = 0), so a point is worth 408 v and 800 v, which a pair of
	// pieces sums to 4832 v, against a body of 2000 v of momentum.
	{
		GlueBody row;
		row.moves = true;
		row.mass = 2000.0f;
		row.inertia[0] = 2000.0 * 2.0 / 12.0;
		row.inertia[4] = row.inertia[8] = 2000.0 * 5.0 / 12.0;
		GlueBody ground; // does not move
		const float down[3] = { 0.0f, -1.0f, 0.0f };
		auto landing = [&]( float approach, float restitution ) {
			double total = 0.0;
			for ( const double x : { -1.0, 0.0, 0.0, 1.0 } )
				for ( const double z : { -0.5, 0.5 } )
				{
					const double at[3] = { x, -0.5, z };
					total += glueContactEstimate( row, ground, at, at, down, approach, restitution );
				}
			return total;
		};
		CHECK( near( landing( 7.0f, 0.0f ), 4832.0 * 7.0, 4832.0 * 7.0 * 2e-3 ) );
		CHECK( near( landing( 7.0f, 0.25f ), 4832.0 * 7.0 * 2.75, 4832.0 * 7.0 * 2.75 * 2e-3 ) );
		// moving away from the ground, or not at all: no impulse
		CHECK( landing( -7.0f, 0.25f ) == 0.0 );
		CHECK( landing( 0.0f, 0.25f ) == 0.0 );
		// straight under the centre of mass only the mass counts
		const double centre[3] = { 0.0, -0.5, 0.0 };
		CHECK( near( glueContactEstimate( row, ground, centre, centre, down, 2.0f, 0.0f ), 2000.0 * 2.0,
					 4.0 * 2e-3 * 1000.0 ) );
		// two bodies that move: the denominators add
		GlueBody other = row;
		other.com[1] = -1.0;
		CHECK( near( glueContactEstimate( row, other, centre, centre, down, 7.0f, 0.0f ),
					 7.0 / ( 1.0 / 2000.0 + 1.0 / 2000.0 ), 14.0 ) );
		// nothing there takes an impulse: none
		CHECK( glueContactEstimate( ground, ground, centre, centre, down, 7.0f, 0.5f ) == 0.0 );
		// each body's own point sets its lever arm: the other's point to the side
		// of its centre gives way by turning too
		const double aside[3] = { 1.0, -0.5, 0.0 };
		CHECK( glueContactEstimate( row, other, centre, aside, down, 7.0f, 0.0f ) <
			   glueContactEstimate( row, other, centre, centre, down, 7.0f, 0.0f ) );
		// A resting weight on a side that does not move: its step of gravity closes it. On one that moves, the two fall
		// alike (approach 0). A held group's pieces move and fall, though Box3D gave their body no gravity of its own.
		CHECK( glueApproach( row, ground, 0.4f, 0.4f, 0.0f, down ) == 0.4f );
		CHECK( glueApproach( row, other, 0.0f, 0.4f, -0.4f, down ) == 0.0f );
		GlueBody held = row;
		held.fall[1] = -0.4f;
		const float up[3] = { 0.0f, 1.0f, 0.0f };
		CHECK( near( glueApproach( held, other, 0.4f, 0.0f, 0.4f, up ), 0.0, 1e-6 ) );
		CHECK( near( glueApproach( other, held, 0.4f, 0.4f, 0.0f, down ), 0.0, 1e-6 ) );
	}

	// ---- a merged body kept in its body's space, with the body moved and turned, is the merge of the pieces where
	// they then are
	{
		RigidPiece one;
		one.mass = 2.0f;
		one.inertia[0] = 0.5f;
		one.inertia[1] = 1.0f;
		one.inertia[2] = 1.5f;
		RigidPiece two = one;
		two.pos[0] = 1.0;
		two.pos[1] = 0.5;
		const double p[3] = { 3.0, -2.0, 1.0 };
		const float q[4] = { 0.5f, 0.5f, 0.5f, 0.5f };
		std::vector<RigidPiece> moved = { one, two };
		for ( RigidPiece& pc : moved )
		{
			double turned[3];
			quatRotate( q, pc.pos, turned );
			for ( int k = 0; k < 3; ++k )
				pc.pos[k] = p[k] + turned[k];
			std::memcpy( pc.rot, q, sizeof( pc.rot ) );
		}
		const GlueBody kept = glueBodyAt( mergePieces( { one, two } ), p, q );
		const GlueBody there = glueBodyOf( mergePieces( moved ) );
		CHECK( kept.moves && kept.mass == there.mass );
		for ( int i = 0; i < 3; ++i )
			CHECK( near( kept.com[i], there.com[i], 1e-6 ) );
		for ( int i = 0; i < 9; ++i )
			CHECK( near( kept.inertia[i], there.inertia[i], 1e-6 ) );
	}

	// ---- bonds naming a missing node are ignored
	{
		std::vector<int> broken;
		std::vector<GlueBond> bonds = { bond( 0, 5, 1.0f, 0.0f ) };
		glueAdvance( bonds, { 10.0f, 10.0f }, 0.1f, broken );
		CHECK( broken.empty() );
	}

	// ---- the spread from the nodes with hits (GlueGraph) gives the full pass's
	// bits: a grid wall with a few hit nodes, all of them hit, two rounds,
	// mixed iterations (the full pass), a missing node, and a graph kept across
	// steps
	{
		const int w = 20, h = 10;
		std::vector<GlueBond> wall;
		for ( int y = 0; y < h; ++y )
			for ( int x = 0; x < w; ++x )
			{
				const int i = y * w + x;
				const float rate = 0.3f + 0.05f * static_cast<float>( ( x + 2 * y ) % 7 );
				if ( x + 1 < w )
					wall.push_back( bond( i, i + 1, rate, 50.0f ) );
				if ( y + 1 < h )
					wall.push_back( bond( i, i + w, rate, 50.0f ) );
			}
		const size_t nodes = static_cast<size_t>( w * h );
		auto sameBits = [&]( std::vector<GlueBond> bonds, const std::vector<float>& hits,
							 const std::vector<float>& estimates, int steps ) {
			std::vector<GlueBond> full = bonds;
			GlueGraph graph;
			std::vector<int> brokenFull, brokenFrom;
			bool same = true;
			for ( int s = 0; s < steps; ++s )
			{
				glueAdvance( full, hits, estimates, 1.0f / 24.0f, brokenFull );
				glueAdvance( bonds, hits, estimates, 1.0f / 24.0f, brokenFrom, &graph );
				same = same && brokenFull == brokenFrom;
				for ( size_t k = 0; k < bonds.size(); ++k )
				{
					uint32_t bitsFull = 0, bitsFrom = 0;
					std::memcpy( &bitsFull, &full[k].impact, sizeof( float ) );
					std::memcpy( &bitsFrom, &bonds[k].impact, sizeof( float ) );
					same = same && bitsFull == bitsFrom;
				}
			}
			return same && graph.built;
		};
		std::vector<float> base( nodes, 0.0f ), every( nodes, 0.0f ), none;
		for ( int x = 0; x < w; x += 3 )
			base[static_cast<size_t>( x )] = 3.0f + static_cast<float>( x );
		base[1] = -0.0f; // the full pass makes it +0
		for ( size_t i = 0; i < nodes; ++i )
			every[i] = 1.0f + static_cast<float>( i % 5 );
		CHECK( sameBits( wall, base, none, 3 ) );
		CHECK( sameBits( wall, base, every, 2 ) );
		CHECK( sameBits( wall, every, base, 2 ) );
		std::vector<GlueBond> twice = wall;
		for ( GlueBond& g : twice )
			g.params.iterations = 2;
		CHECK( sameBits( twice, base, none, 2 ) );
		std::vector<GlueBond> mixed = wall;
		mixed[3].params.iterations = 3;
		CHECK( sameBits( mixed, base, none, 2 ) );
		std::vector<GlueBond> gap = wall;
		gap[1].a = gap[1].b = -1;
		gap[5].b = 1000;
		CHECK( sameBits( gap, base, base, 2 ) );
		// the few hit nodes do take the short way, every round; all of them, or
		// a graph that does not fit, do not
		{
			GlueGraph graph;
			glueBuildGraph( twice, nodes, graph );
			std::vector<float> spread = base;
			CHECK( graph.uniform && glueSpreadFrom( twice, graph, spread ) == 2 );
			spread = every;
			CHECK( glueSpreadFrom( twice, graph, spread ) == 0 );
			spread.push_back( 1.0f );
			CHECK( glueSpreadFrom( twice, graph, spread ) == -1 );
			glueBuildGraph( mixed, nodes, graph );
			spread = base;
			CHECK( !graph.uniform && glueSpreadFrom( mixed, graph, spread ) == -1 && spread == base );
		}
		// the help's example through a graph
		std::vector<GlueBond> bonds = { bond( 0, 1, 1.0f ), bond( 0, 2, 0.5f ) };
		GlueGraph graph;
		std::vector<int> broken;
		glueAdvance( bonds, { 1000.0f, 0.0f, 0.0f }, {}, 0.0f, broken, &graph );
		CHECK( graph.uniform && near( bonds[0].impact, 800.0, 1e-3 ) && near( bonds[1].impact, 600.0, 1e-3 ) );
	}

	if ( fails )
	{
		std::printf( "%d check(s) failed\n", fails );
		return 1;
	}
	std::printf( "OK\n" );
	return 0;
}
